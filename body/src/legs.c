#include "brody/legs.h"

#include <math.h>
#include <string.h>

#include "brody/kin.h"
#include "brody/sts.h"

#define NEVER UINT64_MAX

enum { PH_IDLE, PH_READ, PH_WRITE };
enum { TODO_GOALS = 1, TODO_TORQUE = 2 };

static uint64_t period_us(void)
{
    return (uint64_t)(BRODY_CONTROL_PERIOD_MS * 1000.0f + 0.5f);
}

static uint64_t us_from_ms(float ms)
{
    return (uint64_t)(ms * 1000.0f + 0.5f);
}

static void raise_event(brody_legs_loop *l, brody_event_kind kind)
{
    brody_event ev;
    memset(&ev, 0, sizeof ev);
    ev.kind = kind;
    (void)brody_core_event(&l->core, &ev);
}

void brody_legs_init(brody_legs_loop *l, const brody_machine *m)
{
    int b, i, j;
    brody_bus_config cfg;
    memset(l, 0, sizeof *l);
    l->m = m;
    brody_core_init(&l->core);
    cfg.baud = BRODY_BUS_BAUD;
    cfg.answer_delay_us = BRODY_SERVO_ANSWER_DELAY_US;
    cfg.margin_us = BRODY_BODYCTL_BUS_MARGIN_US;
    cfg.recover_us = BRODY_BODYCTL_BUS_RECOVER_US;
    cfg.echo = 0;
    for (b = 0; b < BRODY_BUS_COUNT; b++) {
        (void)brody_bus_init(&l->bus[b], &cfg);
    }
    for (i = 0; i < BRODY_LEG_COUNT; i++) {
        b = brody_legs[i].bus;
        for (j = 0; j < BRODY_JOINTS_PER_LEG; j++) {
            l->ids[b][l->n[b]] = (uint8_t)brody_legs[i].servo[j];
            l->index[b][l->n[b]] = (uint8_t)(BRODY_JOINTS_PER_LEG * i + j);
            l->n[b]++;
        }
    }
    l->st.state = l->core.state;
    l->st.air_mask = (1u << BRODY_LEG_COUNT) - 1u;   /* before the first step the body is on its belly */
    l->st.report_bus = -1;
    l->next_tick_us = NEVER;
}

void brody_legs_command(brody_legs_loop *l, const brody_event *ev)
{
    if (ev == NULL) {
        return;
    }
    if (ev->kind == BRODY_EV_STAND && l->core.state == BRODY_STATE_REST) {
        /* The servos cannot be read, and the core refuses to start without their angles, while they
         * have no power: switch it on, and give the stand to the core when they answer. */
        if (!l->power_on) {
            l->power_on = 1;
            l->power_ready_us = l->m->now_us(l->m->user) + us_from_ms(BRODY_BODYCTL_POWER_WAKE_MS);
            l->m->power(l->m->user, 1);
        }
        l->pending_stand = 1;
        return;
    }
    if (ev->kind == BRODY_EV_SIT) {
        l->pending_stand = 0;
    }
    (void)brody_core_event(&l->core, ev);
}

const brody_legs_status *brody_legs_status_get(const brody_legs_loop *l)
{
    return &l->st;
}

/* Move the bytes between the drivers and the machine. */
static void pump(brody_legs_loop *l, uint64_t now)
{
    uint8_t buf[BRODY_BUS_TX_CAP];
    int b;
    for (b = 0; b < BRODY_BUS_COUNT; b++) {
        size_t n;
        while ((n = brody_bus_tx_take(&l->bus[b], buf, sizeof buf, now)) > 0) {
            l->m->bus_send(l->m->user, b, buf, n);
        }
        while ((n = l->m->bus_recv(l->m->user, b, buf, sizeof buf)) > 0) {
            brody_bus_rx(&l->bus[b], buf, n, now);
        }
    }
}

static void start_cycle(brody_legs_loop *l, uint64_t now)
{
    int b;
    l->cycle_start_us = now;
    l->overrun_counted = 0;
    l->bus_active = l->power_on && now >= l->power_ready_us;
    l->phase = PH_READ;
    if (!l->bus_active) {
        return;
    }
    for (b = 0; b < BRODY_BUS_COUNT; b++) {
        l->busy[b] = (brody_bus_read_states(&l->bus[b], l->ids[b], l->n[b], now) == BRODY_BUS_OK);
    }
}

static int any_busy(const brody_legs_loop *l)
{
    int b;
    for (b = 0; b < BRODY_BUS_COUNT; b++) {
        if (l->busy[b]) {
            return 1;
        }
    }
    return 0;
}

static void poll_buses(brody_legs_loop *l, uint64_t now)
{
    int b;
    for (b = 0; b < BRODY_BUS_COUNT; b++) {
        if (l->busy[b] && brody_bus_poll(&l->bus[b], now) != BRODY_BUS_BUSY) {
            l->busy[b] = 0;
            l->end_us[b] = now;
        }
    }
}

/* The readings of this cycle: angles, which joints were read (`read_mask`: the core is told, it does not guess),
 * health, the numbers of the telemetry. Returns 1 if all 24 servos answered. */
static int read_servos(brody_legs_loop *l, brody_core_in *in)
{
    brody_legs_status *st = &l->st;
    int b, i, all = 1, hot_idx = -1, miss_idx = -1, hot_bus = 0, miss_bus = 0, any = 0, healthy = 1;
    float vmin = 0.0f, tmax = 0.0f;
    int hot_servo = 0;

    st->voltage_v = 0.0f;
    st->hottest_c = 0.0f;
    st->hottest_servo = 0;
    memset(st->load, 0, sizeof st->load);
    memset(st->contact, 0, sizeof st->contact);

    for (b = 0; b < BRODY_BUS_COUNT; b++) {
        for (i = 0; i < l->n[b]; i++) {
            int idx = l->index[b][i], leg = idx / BRODY_JOINTS_PER_LEG, joint = idx % BRODY_JOINTS_PER_LEG;
            brody_servo_state s;
            brody_bus_err e = brody_bus_get_state(&l->bus[b], (size_t)i, &s);
            if (e == BRODY_BUS_OK || e == BRODY_BUS_ERR_SERVO) {
                uint8_t err = (e == BRODY_BUS_ERR_SERVO) ? brody_bus_result_servo_error(&l->bus[b], (size_t)i) : 0;
                float volts = (float)s.voltage / 10.0f, temp = (float)s.temperature;
                int load = s.load < 0 ? -s.load : s.load;
                l->miss[idx] = 0;
                l->angle[idx] = brody_servo_angle_from_step(leg, joint, s.position);
                in->read_mask |= 1u << idx;
                if (!any || volts < vmin) {
                    vmin = volts;
                }
                if (!any || temp > tmax) {
                    tmax = temp;
                    hot_servo = l->ids[b][i];
                }
                any = 1;
                if (load > st->load[leg]) {
                    st->load[leg] = (int16_t)load;
                }
                if ((err & (BRODY_STS_ERR_OVERHEAT | BRODY_STS_ERR_OVERLOAD | BRODY_STS_ERR_CURRENT)) != 0 ||
                    temp >= BRODY_SERVO_HOT_C) {
                    healthy = 0;
                    if (hot_idx < 0) {
                        hot_idx = idx;
                        hot_bus = b;
                    }
                }
            } else {
                all = 0;
                healthy = 0;
                if (l->miss[idx] < 255) {
                    l->miss[idx]++;
                }
                st->failed_packets[b]++;
                if (l->miss[idx] >= BRODY_BODYCTL_BUS_FAULT_CYCLES && miss_idx < 0) {
                    miss_idx = idx;
                    miss_bus = b;
                }
            }
            in->angle_rad[idx] = l->angle[idx];   /* a joint that did not answer keeps the last angle read */
        }
    }
    for (i = 0; i < BRODY_LEG_COUNT; i++) {
        st->contact[i] = (uint8_t)((float)st->load[i] >= BRODY_BODYCTL_CONTACT_LOAD_PERMILLE);
    }
    if (any) {
        st->voltage_v = vmin;
        st->hottest_c = tmax;
        st->hottest_servo = hot_servo;
    }

    /* faults: an event when a cause begins, and one when every servo has been well for a while */
    if (hot_idx >= 0 && !l->servo_cause) {
        l->servo_cause = 1;
        l->cause_servo = brody_legs[hot_idx / 3].servo[hot_idx % 3];
        l->cause_bus = hot_bus;
        st->fault = BRODY_REPORT_SERVO_FAULT;
        raise_event(l, BRODY_EV_SERVO_FAULT);
    }
    if (miss_idx >= 0 && !l->bus_cause) {
        l->bus_cause = 1;
        l->cause_servo = brody_legs[miss_idx / 3].servo[miss_idx % 3];
        l->cause_bus = miss_bus;
        st->fault = BRODY_REPORT_BUS_FAULT;
        raise_event(l, BRODY_EV_BUS_FAULT);
    }
    l->healthy_cycles = healthy ? l->healthy_cycles + 1 : 0;
    if ((l->servo_cause || l->bus_cause) && l->healthy_cycles >= BRODY_BODYCTL_FAULT_CLEAR_CYCLES) {
        l->servo_cause = l->bus_cause = 0;
        raise_event(l, BRODY_EV_FAULT_CLEARED);
    }

    /* battery: the lowest voltage, a few cycles in a row (a servo that pulls the supply down for a moment does not count) */
    if (any && vmin < BRODY_BODYCTL_BATTERY_LOW_V) {
        if (++l->low_cycles >= BRODY_BODYCTL_BATTERY_LOW_CYCLES && !l->battery_low_raised) {
            l->battery_low_raised = 1;
            raise_event(l, BRODY_EV_BATTERY_LOW);
        }
    } else {
        l->low_cycles = 0;
        if (any && vmin >= BRODY_BODYCTL_BATTERY_LOW_V + 0.3f) {
            l->battery_low_raised = 0;
        }
    }
    return all;
}

static void issue(brody_legs_loop *l, int b, uint64_t now)
{
    if (l->busy[b]) {
        return;
    }
    if (l->todo[b] & TODO_GOALS) {
        l->todo[b] &= (uint8_t)~TODO_GOALS;
        l->busy[b] = (brody_bus_write_goals(&l->bus[b], l->ids[b], l->goals[b], l->n[b], now) == BRODY_BUS_OK);
    } else if (l->todo[b] & TODO_TORQUE) {
        uint8_t rows[BRODY_LEGS_PER_BUS];
        memset(rows, l->torque_value, sizeof rows);
        l->todo[b] &= (uint8_t)~TODO_TORQUE;
        l->busy[b] = (brody_bus_sync_write(&l->bus[b], BRODY_STS_TORQUE_ENABLE, 1, l->ids[b], rows, l->n[b], now) ==
                      BRODY_BUS_OK);
    }
}

static float age_s(uint32_t age_us, uint64_t since_us)
{
    if (age_us == 0xFFFFFFFFu) {
        return 1.0e9f;   /* no sample yet */
    }
    return ((float)age_us + (float)since_us) / 1.0e6f;
}

/* What the core is given of the senses: the last look of the body, its ages grown to now. */
static void fill_senses(const brody_legs_loop *l, brody_core_senses *o, uint64_t now)
{
    const brody_senses_status *s = &l->senses;
    uint64_t since = now > l->senses_us ? now - l->senses_us : 0u;
    int i;
    if (l->senses_us == 0 || !s->have) {
        return;
    }
    if (s->have & 1u) {
        o->have |= BRODY_CORE_SENSE_FEET;
        o->feet_age_s = age_s(s->feet_age_us, since);
        for (i = 0; i < BRODY_LEG_COUNT; i++) {
            o->touch[i] = s->touch[i];
            o->trusted[i] = s->trusted[i];
        }
    }
    if (s->have & 2u) {
        o->have |= BRODY_CORE_SENSE_IMU;
        o->roll_rad = s->roll_rad;
        o->pitch_rad = s->pitch_rad;
        o->imu_age_s = age_s(s->imu_age_us, since);
    }
}

/* All the readings are in: step the core, and plan the writes. */
static void process(brody_legs_loop *l, uint64_t now)
{
    brody_core_in in;
    brody_core_out out;
    brody_legs_status *st = &l->st;
    float dt;
    int b, i, valid = 0;

    memset(&in, 0, sizeof in);
    if (l->bus_active) {
        valid = read_servos(l, &in);
    } else {
        st->voltage_v = 0.0f;
        st->hottest_c = 0.0f;
        st->hottest_servo = 0;
        memset(st->load, 0, sizeof st->load);
        memset(st->contact, 0, sizeof st->contact);
    }
    in.valid = valid;
    fill_senses(l, &in.senses, now);

    if (l->pending_stand &&
        ((l->bus_active && valid) || now >= l->power_ready_us + us_from_ms(BRODY_BODYCTL_STAND_WAIT_MAX_MS))) {
        brody_event ev;
        memset(&ev, 0, sizeof ev);
        ev.kind = BRODY_EV_STAND;
        l->pending_stand = 0;
        (void)brody_core_event(&l->core, &ev);
    }

    dt = (l->last_step_us == 0) ? BRODY_CONTROL_PERIOD_MS / 1000.0f : (float)(now - l->last_step_us) / 1000000.0f;
    l->last_step_us = now;
    brody_core_step(&l->core, dt, &in, &out);

    if (out.report != BRODY_REPORT_NONE) {
        st->report_seq++;
        st->report = out.report;
        st->report_servo = 0;
        st->report_bus = -1;
        if (out.report == BRODY_REPORT_SERVO_FAULT || out.report == BRODY_REPORT_BUS_FAULT) {
            st->report_servo = l->cause_servo;
            st->report_bus = l->cause_bus;
        }
        if (out.report == BRODY_REPORT_TIPPED) {
            st->fault = BRODY_REPORT_TIPPED;   /* a fault of its own kind: it stays until the body is at rest */
        }
        if (out.report == BRODY_REPORT_FOOT_NO_FLOOR && out.report_leg >= 0 && out.report_leg < BRODY_LEG_COUNT) {
            st->report_servo = brody_legs[out.report_leg].servo[0];   /* the leg, named by its first servo */
            st->report_bus = brody_legs[out.report_leg].bus;
        }
    }
    st->state = out.state;
    st->moving = out.moving;
    st->air_mask = out.air_mask;
    if (out.state == BRODY_STATE_REST) {
        st->fault = 0;
    }

    /* the power: on before the torque, off after it, at rest */
    if (out.torque && !l->power_on) {
        l->power_on = 1;
        l->power_ready_us = now + us_from_ms(BRODY_BODYCTL_POWER_WAKE_MS);
        l->m->power(l->m->user, 1);
    }

    memset(l->todo, 0, sizeof l->todo);
    if (l->bus_active) {
        if (out.torque) {
            for (b = 0; b < BRODY_BUS_COUNT; b++) {
                for (i = 0; i < l->n[b]; i++) {
                    int idx = l->index[b][i];
                    brody_goal *g = &l->goals[b][i];
                    g->acceleration = 0;
                    g->position = (int16_t)brody_servo_step_from_angle(idx / BRODY_JOINTS_PER_LEG, idx % BRODY_JOINTS_PER_LEG,
                                                                         out.goal_rad[idx]);
                    g->time = 0;
                    g->speed = 0;
                }
                l->todo[b] |= TODO_GOALS;   /* goals first, so that the servo does not jump when its torque comes on */
            }
        }
        if (out.torque != l->torque_written) {
            l->torque_value = (uint8_t)(out.torque ? 1 : 0);
            l->torque_written = out.torque ? 1 : 0;
            for (b = 0; b < BRODY_BUS_COUNT; b++) {
                l->todo[b] |= TODO_TORQUE;
            }
        }
    }
    st->torque = l->torque_written;
    l->phase = PH_WRITE;
}

static void end_cycle(brody_legs_loop *l, uint64_t now)
{
    brody_legs_status *st = &l->st;
    int b;
    for (b = 0; b < BRODY_BUS_COUNT; b++) {
        st->cycle_us[b] = l->bus_active ? (uint32_t)(l->end_us[b] - l->cycle_start_us) : 0u;
    }
    st->cycles++;
    l->phase = PH_IDLE;
    l->next_tick_us = l->overrun_counted ? now : l->cycle_start_us + period_us();

    /* at rest, with the torque off and written, the power goes off */
    if (l->power_on && !l->torque_written && !l->pending_stand && l->core.state == BRODY_STATE_REST && l->bus_active) {
        l->power_on = 0;
        l->m->power(l->m->user, 0);
        memset(l->miss, 0, sizeof l->miss);
        l->healthy_cycles = 0;
        l->bus_cause = l->servo_cause = 0;
    }
    st->power = l->power_on;
}

void brody_legs_set_senses(brody_legs_loop *l, const brody_senses_status *s, uint64_t now_us)
{
    l->senses = *s;
    l->senses_us = now_us ? now_us : 1u;
}

uint64_t brody_legs_run(brody_legs_loop *l, uint64_t now)
{
    int progressed;
    int b;
    uint64_t next;

    if (!l->started) {
        l->started = 1;
        l->next_tick_us = now;
    }
    do {
        progressed = 0;
        pump(l, now);
        if (l->phase == PH_IDLE && now >= l->next_tick_us) {
            start_cycle(l, now);
            progressed = 1;
        }
        if (l->phase == PH_READ) {
            poll_buses(l, now);
            if (!any_busy(l)) {
                process(l, now);
                for (b = 0; b < BRODY_BUS_COUNT; b++) {
                    l->end_us[b] = now;
                }
                progressed = 1;
            }
        }
        if (l->phase == PH_WRITE) {
            poll_buses(l, now);
            for (b = 0; b < BRODY_BUS_COUNT; b++) {
                if (!l->busy[b] && l->todo[b]) {
                    issue(l, b, now);
                    progressed = 1;
                }
            }
            if (!any_busy(l) && !l->todo[0] && !l->todo[1]) {
                end_cycle(l, now);
                progressed = 1;
            }
        }
    } while (progressed);

    if (l->phase != PH_IDLE && !l->overrun_counted && now >= l->cycle_start_us + period_us()) {
        l->overrun_counted = 1;
        l->st.overruns++;
    }

    if (l->phase == PH_IDLE) {
        return l->next_tick_us > now ? l->next_tick_us : now;
    }
    next = l->cycle_start_us + period_us();   /* a cycle that does not fit is counted, at its end */
    for (b = 0; b < BRODY_BUS_COUNT; b++) {
        if (l->busy[b]) {
            uint64_t t = brody_bus_next_poll(&l->bus[b]);
            if (t < next) {
                next = t;
            }
        }
    }
    return next > now ? next : now + 1;
}
