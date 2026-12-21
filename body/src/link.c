#include "brody/link.h"

#include <string.h>

#define NEVER UINT64_MAX

static uint64_t us_from_s(float s)
{
    return (uint64_t)(s * 1000000.0f + 0.5f);
}

static void command(brody_link *k, brody_event_kind kind)
{
    brody_event ev;
    memset(&ev, 0, sizeof ev);
    ev.kind = kind;
    k->command(k->command_user, &ev);
}

static void send_state(brody_link *k)
{
    brody_msg_out o;
    memset(&o, 0, sizeof o);
    o.kind = BRODY_MSG_STATE;
    o.time_us = k->m->now_us(k->m->user);
    o.state = (int)k->st.state;
    o.moving = k->st.moving;
    o.fault = k->st.fault;
    o.bus = -1;
    k->sent_state = o.state;
    k->sent_moving = o.moving;
    k->sent_fault = o.fault;
    k->m->send(k->m->user, &o);
}

static void send_telemetry(brody_link *k, uint64_t now)
{
    brody_msg_out o;
    memset(&o, 0, sizeof o);
    o.kind = BRODY_MSG_TELEMETRY;
    o.time_us = now;
    o.state = (int)k->st.state;
    o.moving = k->st.moving;
    o.fault = k->st.fault;
    o.voltage_v = k->st.voltage_v;
    o.hottest_c = k->st.hottest_c;
    o.hottest_servo = k->st.hottest_servo;
    memcpy(o.contact, k->st.contact, sizeof o.contact);
    memcpy(o.load, k->st.load, sizeof o.load);
    memcpy(o.cycle_us, k->st.cycle_us, sizeof o.cycle_us);
    memcpy(o.failed_packets, k->st.failed_packets, sizeof o.failed_packets);
    o.overruns = k->st.overruns;
    o.sensors = k->senses.have;
    memcpy(o.pressure_kpa, k->senses.pressure_kpa, sizeof o.pressure_kpa);
    memcpy(o.foot_touch, k->senses.touch, sizeof o.foot_touch);
    memcpy(o.foot_trusted, k->senses.trusted, sizeof o.foot_trusted);
    memcpy(o.foot_saturated, k->senses.saturated, sizeof o.foot_saturated);
    o.cop_x_mm = k->senses.cop_x_mm;
    o.cop_y_mm = k->senses.cop_y_mm;
    o.cop_valid = k->senses.cop_valid;
    o.roll_sensed_rad = k->senses.roll_rad;
    o.pitch_sensed_rad = k->senses.pitch_rad;
    o.feet_age_us = k->senses.have ? k->senses.feet_age_us : 0;
    o.imu_age_us = k->senses.have ? k->senses.imu_age_us : 0;
    o.bus = -1;
    k->m->send(k->m->user, &o);
}

void brody_link_init(brody_link *k, const brody_machine *m, void (*cmd)(void *user, const brody_event *ev), void *user)
{
    memset(k, 0, sizeof *k);
    k->m = m;
    k->command = cmd;
    k->command_user = user;
    k->sent_state = -1;
    k->telemetry_next_us = NEVER;
}

int brody_link_push(brody_link *k, const brody_msg_in *msg)
{
    uint64_t now = k->m->now_us(k->m->user);
    int i;
    if (msg == NULL) {
        return BRODY_LINK_BAD_MESSAGE;
    }
    if (msg->kind == BRODY_MSG_STOP) {
        /* Never behind the others: the queued twists would only undo it. */
        int w = 0;
        for (i = 0; i < k->count; i++) {
            brody_msg_in *q = &k->queue[(k->head + i) % BRODY_LINK_QUEUE];
            if (q->kind != BRODY_MSG_TWIST) {
                brody_msg_in keep = *q;
                uint64_t when = k->arrived_us[(k->head + i) % BRODY_LINK_QUEUE];
                k->queue[(k->head + w) % BRODY_LINK_QUEUE] = keep;
                k->arrived_us[(k->head + w) % BRODY_LINK_QUEUE] = when;
                w++;
            }
        }
        k->count = w;
        k->twist_active = 0;
        if (k->session) {
            k->last_rx_us = now;
        }
        command(k, BRODY_EV_STOP);
        return BRODY_LINK_OK;
    }
    if (msg->kind == BRODY_MSG_HELLO) {
        /* a hello in an open session only shows that the server is there */
        int fresh = !k->session;
        k->session = 1;
        k->last_rx_us = now;
        if (fresh) {
            k->telemetry_next_us = now + us_from_s(BRODY_BODYCTL_TELEMETRY_PERIOD_S);
            if (k->have_status) {
                send_state(k);
            }
        }
        return BRODY_LINK_OK;
    }
    if (msg->kind < BRODY_MSG_STAND || msg->kind > BRODY_MSG_POSE) {
        k->dropped++;
        return BRODY_LINK_BAD_MESSAGE;
    }
    if (!k->session) {
        k->dropped++;
        return BRODY_LINK_NO_SESSION;
    }
    if (k->count >= BRODY_LINK_QUEUE) {
        k->dropped++;
        return BRODY_LINK_QUEUE_FULL;
    }
    i = (k->head + k->count) % BRODY_LINK_QUEUE;
    k->queue[i] = *msg;
    k->arrived_us[i] = now;
    k->count++;
    k->last_rx_us = now;
    return BRODY_LINK_OK;
}

void brody_link_senses(brody_link *k, const brody_senses_status *st)
{
    k->senses = *st;
}

void brody_link_status(brody_link *k, const brody_legs_status *st)
{
    k->st = *st;
    if (!k->have_status || (int)st->state != k->sent_state || st->moving != k->sent_moving || st->fault != k->sent_fault) {
        k->have_status = 1;
        send_state(k);
    }
    if (st->report_seq != k->seen_report_seq) {
        k->seen_report_seq = st->report_seq;
        if (st->report != BRODY_REPORT_NONE) {
            brody_msg_out o;
            memset(&o, 0, sizeof o);
            o.kind = BRODY_MSG_EVENT;
            o.time_us = k->m->now_us(k->m->user);
            o.event = (int)st->report;
            o.servo = st->report_servo;
            o.bus = st->report_bus;
            o.state = (int)st->state;
            k->m->send(k->m->user, &o);
        }
    }
}

static void deliver(brody_link *k, const brody_msg_in *msg, uint64_t arrived)
{
    brody_event ev;
    memset(&ev, 0, sizeof ev);
    switch (msg->kind) {
    case BRODY_MSG_STAND:
        ev.kind = BRODY_EV_STAND;
        break;
    case BRODY_MSG_SIT:
        ev.kind = BRODY_EV_SIT;
        k->twist_active = 0;
        break;
    case BRODY_MSG_TWIST:
        ev.kind = BRODY_EV_TWIST;
        ev.twist.vx_mm_s = msg->vx_m_s * 1000.0f;
        ev.twist.vy_mm_s = msg->vy_m_s * 1000.0f;
        ev.twist.wz_rad_s = msg->wz_rad_s;
        k->twist_active = (msg->vx_m_s != 0.0f || msg->vy_m_s != 0.0f || msg->wz_rad_s != 0.0f);
        k->twist_deadline_us = arrived + us_from_s(BRODY_BODYCTL_TWIST_TIMEOUT_S);
        break;
    case BRODY_MSG_POSE:
        ev.kind = BRODY_EV_POSE;
        ev.pose.z_mm = msg->z_m * 1000.0f;
        ev.pose.roll_rad = msg->roll_rad;
        ev.pose.pitch_rad = msg->pitch_rad;
        ev.pose.yaw_rad = msg->yaw_rad;
        break;
    default:
        return;
    }
    k->command(k->command_user, &ev);
}

uint64_t brody_link_run(brody_link *k, uint64_t now)
{
    uint64_t next = NEVER, t;

    while (k->count > 0) {
        brody_msg_in msg = k->queue[k->head];
        uint64_t when = k->arrived_us[k->head];
        k->head = (k->head + 1) % BRODY_LINK_QUEUE;
        k->count--;
        deliver(k, &msg, when);
    }
    if (k->twist_active && now >= k->twist_deadline_us) {
        k->twist_active = 0;
        command(k, BRODY_EV_TWIST_TIMEOUT);
    }
    if (k->session && now - k->last_rx_us >= us_from_s(BRODY_BODYCTL_LINK_TIMEOUT_S)) {
        k->session = 0;
        k->twist_active = 0;
        command(k, BRODY_EV_LINK_LOST);
    }
    if (k->session && now >= k->telemetry_next_us) {
        uint64_t period = us_from_s(BRODY_BODYCTL_TELEMETRY_PERIOD_S);
        send_telemetry(k, now);
        k->telemetry_next_us += period;
        if (k->telemetry_next_us <= now) {
            k->telemetry_next_us = now + period;
        }
    }

    if (k->twist_active) {
        next = k->twist_deadline_us;
    }
    if (k->session) {
        t = k->last_rx_us + us_from_s(BRODY_BODYCTL_LINK_TIMEOUT_S);
        if (t < next) {
            next = t;
        }
        if (k->telemetry_next_us < next) {
            next = k->telemetry_next_us;
        }
    }
    return next;
}
