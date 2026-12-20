/* The legs half on a small scripted machine: it answers the reads of the states with canned packets
 * (the same at every cycle) and writes down what was sent. Time is moved by the test, and no real
 * servo is involved (the emulator tests do that). */
#include "harness.h"

#include "brody/sts.h"

typedef struct {
    sim_base base;
    uint8_t rx[BRODY_BUS_COUNT][1024];
    size_t rx_len[BRODY_BUS_COUNT];
    int silent_id;                     /* a servo that does not answer, 0 for none */
    int hot_id;                        /* a servo that answers with the overheat bit, 0 for none */
    int pos_id, pos_value;             /* a servo that answers with this position instead of 2048, 0 for none */
    int reads[BRODY_BUS_COUNT];
    int goal_writes[BRODY_BUS_COUNT];
    int torque_on_writes, torque_off_writes;
    uint64_t read_at[BRODY_BUS_COUNT][512];
    int order[4096];                     /* what happened, in order: 1 goals, 2 torque on, 3 torque off (bus A), 4 power on, 5 power off */
    int n_order;
} sim;

static void note(sim *s, int what)
{
    if (s->n_order < 4096) {
        s->order[s->n_order++] = what;
    }
}

static void answer(sim *s, int bus, uint8_t id, uint8_t err)
{
    uint8_t p[16];
    unsigned sum;
    int i;
    /* position 2048, speed 0, load 0, 12.0 V, 30 degrees */
    static const uint8_t data[8] = { 0x00, 0x08, 0, 0, 0, 0, 120, 30 };
    p[0] = p[1] = 0xFF;
    p[2] = id;
    p[3] = 10;
    p[4] = err;
    memcpy(p + 5, data, 8);
    if (id == s->pos_id) {
        p[5] = (uint8_t)(s->pos_value & 0xFF);
        p[6] = (uint8_t)(s->pos_value >> 8);
    }
    sum = 0;
    for (i = 2; i < 13; i++) {
        sum += p[i];
    }
    p[13] = (uint8_t)~sum;
    memcpy(s->rx[bus] + s->rx_len[bus], p, 14);
    s->rx_len[bus] += 14;
}

static void bus_send(void *u, int bus, const uint8_t *d, size_t n)
{
    sim *s = u;
    uint8_t inst = n > 4 ? d[4] : 0;
    if (inst == BRODY_INST_SYNC_READ) {
        int k, count = d[3] - 4;   /* FF FF FE len 82 addr n ids...: len = 4 + number of ids */
        if (s->reads[bus] < 512) {
            s->read_at[bus][s->reads[bus]] = s->base.now;
        }
        s->reads[bus]++;
        for (k = 0; k < count; k++) {
            uint8_t id = d[7 + k];
            if (id != s->silent_id) {
                answer(s, bus, id, id == s->hot_id ? BRODY_STS_ERR_OVERHEAT : 0);
            }
        }
    } else if (inst == BRODY_INST_SYNC_WRITE && d[5] == BRODY_STS_GOAL_POSITION - 1) {
        s->goal_writes[bus]++;
        if (bus == 0) {
            note(s, 1);
        }
    } else if (inst == BRODY_INST_SYNC_WRITE && d[5] == BRODY_STS_TORQUE_ENABLE) {
        if (d[8] == 1) {
            s->torque_on_writes++;
            if (bus == 0) {
                note(s, 2);
            }
        } else {
            s->torque_off_writes++;
            if (bus == 0) {
                note(s, 3);
            }
        }
    }
}

static size_t bus_recv(void *u, int bus, uint8_t *out, size_t max)
{
    sim *s = u;
    size_t n = s->rx_len[bus] < max ? s->rx_len[bus] : max;
    memcpy(out, s->rx[bus], n);
    memmove(s->rx[bus], s->rx[bus] + n, s->rx_len[bus] - n);
    s->rx_len[bus] -= n;
    return n;
}

static void power(void *u, int on)
{
    sim *s = u;
    sim_power(u, on);
    note(s, on ? 4 : 5);
}

static brody_machine machine(sim *s)
{
    brody_machine m;
    memset(&m, 0, sizeof m);
    m.user = s;
    m.bus_send = bus_send;
    m.bus_recv = bus_recv;
    m.now_us = sim_now;
    m.power = power;
    m.send = sim_send;
    return m;
}

/* Run the body, moving the clock to the time it asks for, until `until_us`. */
static void run_to(brody_body *b, sim *s, uint64_t until_us)
{
    int guard = 0;
    while (s->base.now < until_us && guard++ < 1000000) {
        uint64_t next = brody_body_run(b);
        s->base.now = next < until_us ? next : until_us;
    }
}

static void say(brody_body *b, int kind)
{
    brody_msg_in m = msg(kind);
    m.version = 1;
    (void)brody_body_push(b, &m);
}

static void test_stand_and_sit(void)
{
    static sim s;
    static brody_body b;
    brody_machine m = machine(&s);
    const brody_legs_status *st;
    int i, first_torque = -1, first_power = -1;
    memset(&s, 0, sizeof s);
    s.silent_id = 0;
    brody_body_init(&b, &m);
    run_to(&b, &s, 200000);
    st = brody_body_status(&b);
    EQ(st->state, BRODY_STATE_REST);
    EQ(s.reads[0], 0);                       /* at rest the power is off and nothing is read */
    EQ(s.base.n_power, 0);

    say(&b, BRODY_MSG_HELLO);
    say(&b, BRODY_MSG_STAND);
    run_to(&b, &s, 300000);
    EQ(s.base.n_power, 1);
    EQ(s.base.power_log[0], 1);
    run_to(&b, &s, 1000000);
    EQ(st->state, BRODY_STATE_STANDING_UP);
    EQ(st->torque, 1);
    for (i = 0; i < s.n_order; i++) {
        if (s.order[i] == 4 && first_power < 0) {
            first_power = i;
        }
        if (s.order[i] == 2 && first_torque < 0) {
            first_torque = i;
        }
    }
    CHECK(first_power == 0);
    CHECK(first_torque > 1);
    EQ(s.order[first_torque - 1], 1);        /* the goals before the torque, so that nothing jumps */
    EQ(st->overruns, 0);
    CHECK(s.base.power_at[0] + 100000 <= 1000000);

    /* every cycle starts 20 ms after the one before */
    {
        int k, bad = 0;
        for (k = 2; k < s.reads[0] && k < 512; k++) {
            bad += (s.read_at[0][k] - s.read_at[0][k - 1]) != 20000;
        }
        EQ(bad, 0);
        CHECK(s.reads[0] > 30);
    }

    say(&b, BRODY_MSG_SIT);
    run_to(&b, &s, 8000000);
    EQ(st->state, BRODY_STATE_REST);
    EQ(st->torque, 0);
    EQ(st->power, 0);
    EQ(s.torque_off_writes > 0, 1);
    EQ(s.base.power_log[s.base.n_power - 1], 0);
    EQ(s.order[s.n_order - 2], 3);           /* the torque off, then the power off */
    EQ(s.order[s.n_order - 1], 5);
    EQ(st->overruns, 0);
}

static void stand_up(brody_body *b, sim *s)
{
    say(b, BRODY_MSG_HELLO);
    say(b, BRODY_MSG_STAND);
    run_to(b, s, 1000000);
}

static void test_silent_servo(void)
{
    static sim s;
    static brody_body b;
    brody_machine m = machine(&s);
    const brody_legs_status *st;
    uint64_t t0;
    int i, found = 0;
    memset(&s, 0, sizeof s);
    brody_body_init(&b, &m);
    stand_up(&b, &s);
    st = brody_body_status(&b);
    s.silent_id = 33;
    t0 = s.base.now;
    run_to(&b, &s, t0 + 40000);              /* two cycles: not yet a fault */
    EQ(count_out(&s.base, BRODY_MSG_EVENT), 0);
    CHECK(st->failed_packets[1] + st->failed_packets[0] >= 2);
    run_to(&b, &s, t0 + 100000);
    for (i = 0; i < s.base.n_out; i++) {
        if (s.base.out[i].kind == BRODY_MSG_EVENT && s.base.out[i].event == BRODY_REPORT_BUS_FAULT) {
            found = 1;
            EQ(s.base.out[i].servo, 33);
            CHECK(s.base.out[i].time_us - t0 <= 100000);
        }
    }
    EQ(found, 1);
    EQ(st->fault, BRODY_REPORT_BUS_FAULT);
    run_to(&b, &s, t0 + 8000000);
    EQ(st->state, BRODY_STATE_FAULT);
    EQ(st->power, 1);                        /* in a fault the power stays on */
}

/* The core is told which joints were read in every period, and a joint that does not answer keeps the last angle. */
static void test_read_mask(void)
{
    static sim s;
    static brody_body b;
    brody_machine m = machine(&s);
    const brody_legs_status *st;
    const int idx = 8;                       /* servo 33: leg 3, its tibia */
    float angle;
    memset(&s, 0, sizeof s);
    brody_body_init(&b, &m);
    say(&b, BRODY_MSG_HELLO);
    say(&b, BRODY_MSG_STAND);
    s.pos_id = 33;
    s.pos_value = 2048 + 200;
    for (int k = 1; k <= 12; k++) {          /* the body stands (the canned angles are not the standing ones: the core does not look) */
        run_to(&b, &s, (uint64_t)k * 1000000);
        say(&b, BRODY_MSG_STOP);             /* a message every second: the link stays up */
    }
    st = brody_body_status(&b);
    EQ(st->state, BRODY_STATE_STANDING);
    EQ(b.legs.core.silent, 0);               /* every joint read: no silent joint */
    angle = brody_servo_angle_from_step(2, 2, 2048 + 200);
    CHECK(angle != 0.0f && b.legs.angle[idx] == angle);
    s.silent_id = 33;
    s.pos_value = 2048 - 300;                /* what it would say, if it answered */
    run_to(&b, &s, s.base.now + 200000);
    EQ(b.legs.core.silent, 1u << idx);       /* the core was told that joint, and that one only, did not answer */
    CHECK(b.legs.angle[idx] == angle);       /* it keeps the last angle read */
    EQ(b.legs.core.leg_mode[2], 2);          /* the tibia of a leg is silent (its femur answers): the femur raises that foot (core.c) */
    s.silent_id = 0;                         /* it answers again: the mask is full and the angle is the new one */
    run_to(&b, &s, s.base.now + 100000);
    CHECK(b.legs.angle[idx] == brody_servo_angle_from_step(2, 2, 2048 - 300));
}

static void test_hot_servo(void)
{
    static sim s;
    static brody_body b;
    brody_machine m = machine(&s);
    const brody_legs_status *st;
    int i, found = 0;
    memset(&s, 0, sizeof s);
    brody_body_init(&b, &m);
    stand_up(&b, &s);
    st = brody_body_status(&b);
    s.hot_id = 52;
    run_to(&b, &s, s.base.now + 100000);
    for (i = 0; i < s.base.n_out; i++) {
        if (s.base.out[i].kind == BRODY_MSG_EVENT && s.base.out[i].event == BRODY_REPORT_SERVO_FAULT) {
            found = 1;
            EQ(s.base.out[i].servo, 52);
        }
    }
    EQ(found, 1);
    EQ(st->fault, BRODY_REPORT_SERVO_FAULT);
}

int main(void)
{
    test_stand_and_sit();
    test_silent_servo();
    test_read_mask();
    test_hot_servo();
    printf("body_legs: %s\n", failures ? "FAIL" : "PASS");
    return failures ? 1 : 0;
}
