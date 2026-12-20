/* A body whose machine has no sensors (`sense` null) does what it did before the senses: the bytes it puts on the
 * buses and every old field of what it sends to the server have the hash that the body had before task 2.18
 * (taken from that body, with this same script). The new fields are all zero. */
#include <math.h>

#include "harness.h"

#include "brody/sts.h"

#define GOLDEN_HASH 15974345389894114669ull

typedef struct {
    sim_base base;
    int with_sense;
    uint8_t rx[BRODY_BUS_COUNT][1024];
    size_t rx_len[BRODY_BUS_COUNT];
    uint64_t hash;
} sim;

static void mix(sim *s, uint64_t v)
{
    int i;
    for (i = 0; i < 8; i++) {
        s->hash = (s->hash ^ ((v >> (8 * i)) & 0xFF)) * 1099511628211ull;
    }
}

static void answer(sim *s, int bus, uint8_t id)
{
    uint8_t p[16];
    unsigned sum;
    int i;
    /* position 2048, speed 0, load 0 (but 120 thousandths on the servos of leg 2 and 6), 12.0 V, 30 degrees */
    static const uint8_t data[8] = { 0x00, 0x08, 0, 0, 0, 0, 120, 30 };
    p[0] = p[1] = 0xFF;
    p[2] = id;
    p[3] = 10;
    p[4] = 0;
    memcpy(p + 5, data, 8);
    if (id / 10 == 2 || id / 10 == 6) {
        p[9] = 123;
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
    size_t i;
    mix(s, (uint64_t)bus);
    mix(s, s->base.now);
    for (i = 0; i < n; i++) {
        mix(s, d[i]);
    }
    if (n > 4 && d[4] == BRODY_INST_SYNC_READ) {
        int k, count = d[3] - 4;
        for (k = 0; k < count; k++) {
            answer(s, bus, d[7 + k]);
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

/* Canned senses: 1 kPa on every foot, a new sample every 25 ms, the inertial sensor tilted a little. */
static void sense(void *u, brody_sense *out)
{
    sim *s = u;
    int i;
    out->foot_seq = (uint32_t)(s->base.now / 25000u);
    out->foot_time_us = (s->base.now / 25000u) * 25000u;
    for (i = 0; i < BRODY_LEG_COUNT; i++) {
        out->foot_counts[i] = (int32_t)BRODY_FEET_COUNTS_PER_KPA;
    }
    out->imu_seq = (uint32_t)(s->base.now / 10000u);
    out->imu_time_us = (s->base.now / 10000u) * 10000u;
    out->roll_rad = 0.01f;
    out->pitch_rad = -0.02f;
}

static void run_to(brody_body *b, sim *s, uint64_t until_us)
{
    int guard = 0;
    while (s->base.now < until_us && guard++ < 1000000) {
        uint64_t next = brody_body_run(b);
        s->base.now = next < until_us ? next : until_us;
    }
}

static void say(brody_body *b, int kind, float vx)
{
    brody_msg_in m = msg(kind);
    m.version = 1;
    m.vx_m_s = vx;
    (void)brody_body_push(b, &m);
}

static void hash_out(sim *s)
{
    int i, j;
    uint32_t f;
    for (i = 0; i < s->base.n_out; i++) {
        const brody_msg_out *o = &s->base.out[i];
        mix(s, (uint64_t)o->kind);
        mix(s, o->time_us);
        mix(s, (uint64_t)o->state);
        mix(s, (uint64_t)o->moving);
        mix(s, (uint64_t)o->fault);
        memcpy(&f, &o->voltage_v, 4);
        mix(s, f);
        memcpy(&f, &o->hottest_c, 4);
        mix(s, f);
        mix(s, (uint64_t)o->hottest_servo);
        for (j = 0; j < BRODY_LEG_COUNT; j++) {
            mix(s, o->contact[j]);
            mix(s, (uint64_t)(int64_t)o->load[j]);
        }
        for (j = 0; j < BRODY_BUS_COUNT; j++) {
            mix(s, o->cycle_us[j]);
            mix(s, o->failed_packets[j]);
        }
        mix(s, o->overruns);
        mix(s, (uint64_t)o->event);
        mix(s, (uint64_t)o->servo);
        mix(s, (uint64_t)(int64_t)o->bus);
    }
}

static void run(int with_sense)
{
    static sim s;
    static brody_body b;
    brody_machine m;
    int i;
    memset(&s, 0, sizeof s);
    s.with_sense = with_sense;
    s.hash = 14695981039346656037ull;
    memset(&m, 0, sizeof m);
    m.user = &s;
    m.bus_send = bus_send;
    m.bus_recv = bus_recv;
    m.now_us = sim_now;
    m.power = sim_power;
    m.send = sim_send;
    m.sense = with_sense ? sense : NULL;
    brody_body_init(&b, &m);
    say(&b, BRODY_MSG_HELLO, 0.0f);
    say(&b, BRODY_MSG_STAND, 0.0f);
    run_to(&b, &s, 6000000);
    for (i = 0; i < 40; i++) {   /* a walk, a twist at a time, as the server sends it */
        say(&b, BRODY_MSG_HELLO, 0.0f);
        say(&b, BRODY_MSG_TWIST, 0.05f);
        run_to(&b, &s, s.base.now + 200000);
    }
    say(&b, BRODY_MSG_STOP, 0.0f);
    run_to(&b, &s, s.base.now + 3000000);
    say(&b, BRODY_MSG_SIT, 0.0f);
    run_to(&b, &s, s.base.now + 8000000);
    hash_out(&s);
    CHECK(s.base.n_out > 100);
    CHECK(s.hash == GOLDEN_HASH);   /* the senses change nothing of what is put on the buses or of the old fields */
    CHECK(count_out(&s.base, BRODY_MSG_TELEMETRY) > 50);
    for (i = 0; i < s.base.n_out; i++) {
        const brody_msg_out *o = &s.base.out[i];
        int j, zero = o->sensors == 0 && o->cop_valid == 0 && o->feet_age_us == 0 && o->imu_age_us == 0 &&
                      o->cop_x_mm == 0.0f && o->cop_y_mm == 0.0f && o->roll_sensed_rad == 0.0f && o->pitch_sensed_rad == 0.0f;
        for (j = 0; j < BRODY_LEG_COUNT; j++) {
            zero = zero && o->pressure_kpa[j] == 0.0f && o->foot_touch[j] == 0 && o->foot_trusted[j] == 0 && o->foot_saturated[j] == 0;
        }
        if (!with_sense && o->kind == BRODY_MSG_TELEMETRY) {
            CHECK(zero);   /* no sensors: the new fields are all zero */
        }
    }
    if (with_sense) {
        const brody_msg_out *last = NULL;
        for (i = 0; i < s.base.n_out; i++) {
            if (s.base.out[i].kind == BRODY_MSG_TELEMETRY) {
                last = &s.base.out[i];
            }
        }
        CHECK(last != NULL);
        if (last) {
            EQ(last->sensors, 3);
            CHECK(last->feet_age_us < 25000u && last->imu_age_us < 10000u);
            CHECK(fabsf(last->roll_sensed_rad - 0.01f) < 1e-6f && fabsf(last->pitch_sensed_rad + 0.02f) < 1e-6f);
            EQ(last->foot_trusted[0], 1);
            CHECK(fabsf(last->pressure_kpa[0]) < 0.01f);   /* every foot reads the same: the zero is that reading */
        }
    }
}

int main(void)
{
    run(0);
    run(1);
    printf("body_nosense: %s\n", failures ? "FAIL" : "PASS");
    return failures ? 1 : 0;
}
