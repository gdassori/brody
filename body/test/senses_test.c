/* What the body makes of the senses, on made-up readings (no machine, no servos): the zero of each foot, the
 * touch with its two thresholds, the drift, the centre of pressure, the end of the scale, the trust in a sensor
 * and the ages. Time is moved by the test, one sample of the feet every 25 ms. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "brody/senses.h"

static int failures;

#define CHECK(cond)                                                                                  \
    do {                                                                                             \
        if (!(cond)) {                                                                               \
            printf("%s:%d: check failed: %s\n", __FILE__, __LINE__, #cond);                          \
            failures++;                                                                              \
        }                                                                                            \
    } while (0)

#define EQ(a, b) CHECK((long long)(a) == (long long)(b))

#define DT_US 25000u
#define ALL 0xFFu

typedef struct {
    brody_senses s;
    brody_sense r;
    brody_senses_in in;
    uint64_t now;
} rig;

static void rig_init(rig *g)
{
    memset(g, 0, sizeof *g);
    brody_senses_init(&g->s);
    g->in.stance_expected = 1;
}

static void set_symmetric(rig *g)
{
    static const float x[4] = { 120.0f, 45.0f, -45.0f, -120.0f };
    int i;
    for (i = 0; i < BRODY_LEG_COUNT; i++) {
        g->in.foot_xy_mm[i][0] = x[i / 2];
        g->in.foot_xy_mm[i][1] = (i % 2 == 0) ? 140.0f : -140.0f;
    }
}

/* One sample of all the feet: counts from kPa, one new sample counter, the time. */
static void sample(rig *g, const float kpa[BRODY_LEG_COUNT])
{
    int i;
    g->now += DT_US;
    for (i = 0; i < BRODY_LEG_COUNT; i++) {
        float c = kpa[i] * BRODY_FEET_COUNTS_PER_KPA;
        float full = BRODY_FEET_RANGE_KPA * BRODY_FEET_COUNTS_PER_KPA;
        g->r.foot_counts[i] = (int32_t)(c > full ? full : (c < 0.0f ? 0.0f : c));
    }
    g->r.foot_seq++;
    g->r.foot_time_us = g->now;
    brody_senses_run(&g->s, &g->r, g->now, &g->in);
}

static void all_kpa(float out[BRODY_LEG_COUNT], float v)
{
    int i;
    for (i = 0; i < BRODY_LEG_COUNT; i++) {
        out[i] = v;
    }
}

/* The feet in the air for `n` samples at the reading `v`. */
static void hold_air(rig *g, int n, float v)
{
    float k[BRODY_LEG_COUNT];
    all_kpa(k, v);
    g->in.air_mask = ALL;
    while (n-- > 0) {
        sample(g, k);
    }
}

static void test_touch_hysteresis(void)
{
    static rig g;
    const brody_senses_status *st = &g.s.st;
    float k[BRODY_LEG_COUNT];
    int i;
    float steps[] = { 0.5f, 1.0f, 1.4f, 1.6f, 1.0f, 0.9f, 0.7f, 1.0f, 1.4f };
    int want[] = { 0, 0, 0, 1, 1, 1, 0, 0, 0 };
    rig_init(&g);
    hold_air(&g, 20, 2.0f);                    /* the zero is 2.0 kPa (a sensor with an offset) */
    EQ(st->zeroed[0], 1);
    CHECK(fabsf(st->pressure_kpa[0]) < 0.01f);
    g.in.air_mask = 0;                         /* stance: the zero stays */
    for (i = 0; i < 9; i++) {
        all_kpa(k, 2.0f + steps[i]);
        sample(&g, k);
        EQ(st->touch[0], want[i]);
        EQ(st->touch[7], want[i]);
        CHECK(fabsf(st->pressure_kpa[3] - steps[i]) < 0.01f);
    }
}

/* A drift of 2 kPa over 10 s of walking: the zero is taken at each swing, so no foot touches in the air. */
static void test_drift_no_false_touch(void)
{
    static rig g;
    const brody_senses_status *st = &g.s.st;
    float k[BRODY_LEG_COUNT];
    int n, i, false_touch = 0, missed = 0, checked = 0;
    const float cycle_s = 1.36f, swing_s = 0.67f;
    rig_init(&g);
    hold_air(&g, 40, 0.5f);                    /* at rest: all zeroed */
    for (n = 0; n < 400; n++) {                /* 10 s of samples */
        float t = (float)n * 0.025f;
        float drift = 2.0f * t / 10.0f;
        float ph = fmodf(t, cycle_s);
        unsigned air = 0;
        /* tetrapod: the legs of the even numbers swing in the first half, the odd ones in the second */
        if (ph < swing_s) {
            air = 0x55u;
        } else if (ph >= cycle_s / 2.0f && ph < cycle_s / 2.0f + swing_s) {
            air = 0xAAu;
        }
        g.in.air_mask = air;
        for (i = 0; i < BRODY_LEG_COUNT; i++) {
            k[i] = 0.5f + drift + (((air >> i) & 1u) ? 0.0f : 9.0f);
        }
        sample(&g, k);
        for (i = 0; i < BRODY_LEG_COUNT; i++) {
            if ((air >> i) & 1u) {
                false_touch += st->touch[i];
            } else {
                missed += !st->touch[i];
            }
            checked++;
        }
    }
    EQ(false_touch, 0);
    EQ(missed, 0);
    CHECK(checked == 3200);
}

static void test_zero_never_while_carrying(void)
{
    static rig g;
    const brody_senses_status *st = &g.s.st;
    float k[BRODY_LEG_COUNT];
    int i;
    rig_init(&g);
    hold_air(&g, 20, 1.0f);
    g.in.air_mask = 0;
    all_kpa(k, 11.0f);
    for (i = 0; i < 80; i++) {                 /* two seconds on the floor: the zero does not move */
        sample(&g, k);
    }
    EQ(st->touch[2], 1);
    CHECK(fabsf(st->pressure_kpa[2] - 10.0f) < 0.01f);
    /* the core says "in the air", but the foot still carries for a moment (the servos lag): not taken as zero */
    g.in.air_mask = ALL;
    for (i = 0; i < 6; i++) {                  /* 150 ms: the delay */
        sample(&g, k);
    }
    CHECK(fabsf(st->pressure_kpa[2] - 10.0f) < 0.01f);
    all_kpa(k, 1.0f);
    for (i = 0; i < 40; i++) {
        sample(&g, k);
    }
    CHECK(fabsf(st->pressure_kpa[2]) < 0.01f);
}

static void test_centre_of_pressure(void)
{
    static rig g;
    const brody_senses_status *st = &g.s.st;
    float k[BRODY_LEG_COUNT];
    int i;
    rig_init(&g);
    set_symmetric(&g);
    hold_air(&g, 20, 1.0f);
    g.in.air_mask = 0;
    all_kpa(k, 9.0f);
    sample(&g, k);
    EQ(st->cop_valid, 1);
    CHECK(fabsf(st->cop_x_mm) < 0.5f);
    CHECK(fabsf(st->cop_y_mm) < 0.5f);
    /* all the weight on two feet: the middle of them */
    for (i = 0; i < BRODY_LEG_COUNT; i++) {
        k[i] = 1.0f;
    }
    k[0] = 11.0f;    /* x 120, y +140 */
    k[7] = 11.0f;    /* x -120, y -140 */
    sample(&g, k);
    EQ(st->cop_valid, 1);
    CHECK(fabsf(st->cop_x_mm) < 0.5f);
    CHECK(fabsf(st->cop_y_mm) < 0.5f);
    k[7] = 1.0f;     /* one foot only */
    sample(&g, k);
    CHECK(fabsf(st->cop_x_mm - 120.0f) < 0.5f);
    CHECK(fabsf(st->cop_y_mm - 140.0f) < 0.5f);
    /* a foot that carries 3 and one that carries 1, at x = 120 and x = -120 */
    k[0] = 31.0f;
    k[6] = 11.0f;    /* x -120, y +140 */
    sample(&g, k);
    CHECK(fabsf(st->cop_x_mm - 60.0f) < 0.5f);
    /* too little load: not valid */
    all_kpa(k, 1.0f);
    k[0] = 3.0f;     /* 2 kPa over the zero, below the minimum of the sum */
    sample(&g, k);
    EQ(st->cop_valid, 0);
}

static void test_end_of_scale(void)
{
    static rig g;
    const brody_senses_status *st = &g.s.st;
    float k[BRODY_LEG_COUNT];
    rig_init(&g);
    hold_air(&g, 20, 1.0f);
    g.in.air_mask = 0;
    all_kpa(k, 30.0f);
    k[4] = BRODY_FEET_RANGE_KPA;               /* the converter cannot read more */
    sample(&g, k);
    EQ(st->saturated[4], 1);
    EQ(st->touch[4], 1);
    EQ(st->saturated[3], 0);
    k[4] = BRODY_FEET_RANGE_KPA - 0.5f;
    sample(&g, k);
    EQ(st->saturated[4], 0);
    CHECK(fabsf(st->pressure_kpa[4] - 38.5f) < 0.01f);
}

static void test_trust(void)
{
    static rig g;
    const brody_senses_status *st = &g.s.st;
    float k[BRODY_LEG_COUNT];
    int i, lost_at = -1;
    rig_init(&g);
    hold_air(&g, 20, 1.0f);
    EQ(st->trusted[1], 1);
    g.in.air_mask = 0;
    g.in.contact[1] = 1;                       /* the servos of leg 1 say that it carries */
    all_kpa(k, 10.0f);
    k[1] = 1.0f;                               /* but its hose leaks: no pressure */
    for (i = 0; i < 60; i++) {
        sample(&g, k);
        if (!st->trusted[1] && lost_at < 0) {
            lost_at = i;
        }
        if (i < 36) {
            EQ(st->trusted[1], 1);             /* under a second in all: still trusted */
        }
    }
    CHECK(lost_at >= 38 && lost_at <= 42);     /* 1 s = 40 samples */
    EQ(st->trusted[1], 0);
    EQ(st->touch[1], 1);                       /* from the load of its servos */
    EQ(st->trusted[0], 1);
    g.in.contact[1] = 0;
    sample(&g, k);
    EQ(st->touch[1], 0);
    g.in.contact[1] = 1;
    /* a swing in which the pressure behaves (zero), then a stance in which it touches: trusted again */
    g.in.air_mask = 1u << 1;
    for (i = 0; i < 30; i++) {
        sample(&g, k);
    }
    EQ(st->trusted[1], 0);                     /* a swing alone is not enough */
    g.in.air_mask = 0;
    k[1] = 11.0f;
    sample(&g, k);
    EQ(st->trusted[1], 0);
    for (i = 0; i < 6; i++) {
        sample(&g, k);
    }
    EQ(st->trusted[1], 1);
    EQ(st->touch[1], 1);
    /* a sensor that does not behave in the next swing and stance stays out */
    g.in.air_mask = 0;
    k[1] = 1.0f;
    for (i = 0; i < 100; i++) {
        sample(&g, k);
    }
    EQ(st->trusted[1], 0);
    /* a foot that is in the air never falls under suspicion, whatever its servos say */
    g.in.air_mask = ALL;
    g.in.contact[5] = 1;
    for (i = 0; i < 80; i++) {
        sample(&g, k);
    }
    EQ(st->trusted[5], 1);
}

/* F11: a hose that leaks (time constant 0.5 s, from 17 kPa over the zero) is not trusted within a second, in 0.3 s in
 * fact, because its pressure falls steadily while the servos carry; a weight that shifts is a step and is not doubted. */
static void test_leak_found_by_the_fall(void)
{
    static rig g;
    const brody_senses_status *st = &g.s.st;
    float k[BRODY_LEG_COUNT];
    int i, lost_at = -1;
    rig_init(&g);
    hold_air(&g, 20, 1.0f);
    g.in.air_mask = 0;
    memset(g.in.contact, 1, sizeof g.in.contact);
    all_kpa(k, 18.0f);
    for (i = 0; i < 40; i++) {
        sample(&g, k);
    }
    for (i = 0; i < 80; i++) {                 /* the hose of foot 3 leaks: 17 kPa over the zero, tau 0.5 s */
        k[3] = 1.0f + 17.0f * expf(-(float)(i + 1) * 0.025f / 0.5f);
        sample(&g, k);
        if (!st->trusted[3] && lost_at < 0) {
            lost_at = i;
        }
    }
    CHECK(lost_at >= 0 && lost_at < 40);       /* within 1 s of the start of the leak */
    CHECK(lost_at <= 14);                      /* and in fact within 0.35 s */
    EQ(st->trusted[3], 0);
    EQ(st->touch[3], 1);                       /* the load of its servos */
    EQ(st->trusted[2], 1);
    /* the same from a foot that carries 8.5 kPa, as with eight feet down */
    rig_init(&g);
    hold_air(&g, 20, 1.0f);
    g.in.air_mask = 0;
    memset(g.in.contact, 1, sizeof g.in.contact);
    all_kpa(k, 9.5f);
    for (i = 0; i < 40; i++) {
        sample(&g, k);
    }
    lost_at = -1;
    for (i = 0; i < 80; i++) {
        k[5] = 1.0f + 8.5f * expf(-(float)(i + 1) * 0.025f / 0.5f);
        sample(&g, k);
        if (!st->trusted[5] && lost_at < 0) {
            lost_at = i;
        }
    }
    CHECK(lost_at >= 0 && lost_at < 40);
}

static void test_a_shift_of_the_weight_is_not_a_leak(void)
{
    static rig g;
    const brody_senses_status *st = &g.s.st;
    float k[BRODY_LEG_COUNT];
    int i, j, doubted = 0;
    static const float level[] = { 18.0f, 9.5f, 15.0f, 5.0f, 18.0f, 4.5f, 12.0f, 3.0f, 18.0f };
    rig_init(&g);
    hold_air(&g, 20, 1.0f);
    g.in.air_mask = 0;
    memset(g.in.contact, 1, sizeof g.in.contact);
    /* steps down by a half or a third, each held for 0.2 to 0.6 s, a slow ramp down of 20% in a second */
    for (j = 0; j < 9; j++) {
        for (i = 0; i < 12 + 4 * (j % 3); i++) {
            all_kpa(k, level[j]);
            sample(&g, k);
            doubted += !st->trusted[0] + !st->trusted[7];
        }
    }
    for (i = 0; i < 40; i++) {
        all_kpa(k, 18.0f - 3.6f * (float)i / 40.0f);
        sample(&g, k);
        doubted += !st->trusted[0] + !st->trusted[7];
    }
    EQ(doubted, 0);
}

static void test_age_and_imu(void)
{
    static rig g;
    const brody_senses_status *st = &g.s.st;
    float k[BRODY_LEG_COUNT];
    rig_init(&g);
    EQ(st->have, 0);
    all_kpa(k, 1.0f);
    sample(&g, k);
    EQ(st->have, 1);
    EQ(st->feet_age_us, 0);
    EQ(st->imu_age_us, UINT32_MAX);
    g.now += 12000;
    brody_senses_run(&g.s, &g.r, g.now, &g.in);
    EQ(st->feet_age_us, 12000);
    g.r.imu_seq = 1;
    g.r.imu_time_us = g.now - 3000;
    g.r.roll_rad = 0.02f;
    g.r.pitch_rad = -0.03f;
    brody_senses_run(&g.s, &g.r, g.now, &g.in);
    EQ(st->have, 3);
    EQ(st->imu_age_us, 3000);
    CHECK(fabsf(st->roll_rad - 0.02f) < 1e-6f);
    CHECK(fabsf(st->pitch_rad + 0.03f) < 1e-6f);
    /* no machine sensors: nothing changes and nothing is made up */
    {
        static brody_senses z;
        brody_senses_init(&z);
        brody_senses_run(&z, NULL, 1000000, &g.in);
        EQ(z.st.have, 0);
        EQ(z.st.cop_valid, 0);
    }
}

int main(void)
{
    test_touch_hysteresis();
    test_drift_no_false_touch();
    test_zero_never_while_carrying();
    test_centre_of_pressure();
    test_end_of_scale();
    test_trust();
    test_leak_found_by_the_fall();
    test_a_shift_of_the_weight_is_not_a_leak();
    test_age_and_imu();
    printf("body_senses: %s\n", failures ? "FAIL" : "PASS");
    return failures ? 1 : 0;
}
