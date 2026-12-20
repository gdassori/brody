/* The trust in the sensors of the feet over a long walk (finding F11): the real core (the tetrapod and the wave,
 * standing up, walking, sitting down) with a perfect servo under it, a load on each foot that follows the feet that
 * the core says carry (with the lag of servo and bulb), and fake pressure sensors with an offset, a drift and noise.
 * No sensor is ever doubted in a healthy run, in five seeds and both gaits; and a hose that begins to leak while
 * its foot carries is found within a second. The loads are those of a body that stands on a floor with no dynamics:
 * the full loop with the emulated floor is in emu/tests/test_senses.py. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "brody/core.h"
#include "brody/senses.h"

#define WEIGHT_N 33.9f
#define LAG_S 0.04f
#define CONTACT_N 1.0f
#define LEAK_TAU_S 0.5f

static int failures;

#define CHECK(cond, ...)                                   \
    do {                                                   \
        if (!(cond)) {                                     \
            printf("%s:%d: check failed: ", __FILE__, __LINE__); \
            printf(__VA_ARGS__);                           \
            printf("\n");                                  \
            failures++;                                    \
        }                                                  \
    } while (0)

typedef struct {
    unsigned long long s;
} rng;

static float uni(rng *r)   /* 0 to 1 */
{
    r->s = r->s * 6364136223846793005ULL + 1442695040888963407ULL;
    return (float)((r->s >> 40) & 0xFFFFFFu) / 16777216.0f;
}

static float gauss(rng *r)   /* sum of twelve uniforms */
{
    float a = 0.0f;
    int i;
    for (i = 0; i < 12; i++) {
        a += uni(r);
    }
    return a - 6.0f;
}

typedef struct {
    int leak_leg;            /* -1: none */
    int leak_step;           /* control step at which the hose leaks */
    int lost_step;           /* control step at which that sensor stopped being trusted, -1 if never */
    int doubted;             /* control steps in which some sensor that does not leak was not trusted */
    int doubted_any;         /* the same, any sensor, before the leak begins */
    int walked, sat, stood_again;   /* the script went through walking, sitting down, and standing up again */
    unsigned char *air;      /* per control step, the air mask (written if not null) */
    int max_steps;
} outcome;

/* One run: rest, stand up, stand 2 s, walk `walk_s`, stand 1 s, sit down, stand up again, stand 2 s. */
static void run(brody_gait_kind kind, unsigned seed, float walk_s, outcome *o)
{
    static brody_core c;
    static brody_senses sn;
    brody_core_in in;
    brody_core_out out;
    brody_senses_in si;
    brody_sense r;
    rng g = { 12345ULL + 977ULL * seed };
    float dt = BRODY_CONTROL_PERIOD_MS / 1000.0f, t = 0.0f, next_sample = 0.025f;
    float force[BRODY_LEG_COUNT] = { 0 }, offset[BRODY_LEG_COUNT], walk[BRODY_LEG_COUNT] = { 0 };
    int step = 0, i;
    int t_walk_start, t_walk_end, t_sit, t_stand2, t_end;
    brody_event ev;

    memset(&in, 0, sizeof in);
    memset(&r, 0, sizeof r);
    memset(&si, 0, sizeof si);
    brody_core_init(&c);
    brody_senses_init(&sn);
    memcpy(in.angle_rad, c.goal, sizeof in.angle_rad);
    in.valid = 1;
    in.read_mask = BRODY_READ_ALL;
    if (!brody_core_set_gait(&c, kind)) {
        CHECK(0, "gait not taken");
        return;
    }
    for (i = 0; i < BRODY_LEG_COUNT; i++) {
        offset[i] = 1.0f + 2.0f * uni(&g);
    }
    memset(&ev, 0, sizeof ev);
    ev.kind = BRODY_EV_STAND;
    brody_core_event(&c, &ev);
    o->lost_step = -1;
    o->doubted = o->doubted_any = 0;
    t_walk_start = t_walk_end = t_sit = t_stand2 = t_end = -1;

    for (;; step++) {
        unsigned air;
        int state_walk;
        t += dt;
        /* the script */
        if (t_walk_start < 0 && c.state == BRODY_STATE_STANDING) {
            t_walk_start = step + 100;                    /* 2 s of standing */
        }
        if (t_walk_start >= 0 && step >= t_walk_start && t_walk_end < 0) {
            if (step == t_walk_start) {
                t_walk_end = step + (int)(walk_s / dt);
            }
        }
        if (t_walk_start >= 0 && step >= t_walk_start && (t_walk_end < 0 || step < t_walk_end) && step % 10 == 0) {
            memset(&ev, 0, sizeof ev);
            ev.kind = BRODY_EV_TWIST;
            ev.twist.vx_mm_s = 50.0f;
            brody_core_event(&c, &ev);
        }
        if (t_walk_end >= 0 && step == t_walk_end) {
            memset(&ev, 0, sizeof ev);
            ev.kind = BRODY_EV_TWIST;
            brody_core_event(&c, &ev);
            t_sit = step + 100;
        }
        if (t_sit >= 0 && step == t_sit) {
            memset(&ev, 0, sizeof ev);
            ev.kind = BRODY_EV_SIT;
            brody_core_event(&c, &ev);
            t_stand2 = step + 50;
        }
        if (t_stand2 >= 0 && step == t_stand2 && c.state == BRODY_STATE_REST) {
            memset(&ev, 0, sizeof ev);
            ev.kind = BRODY_EV_STAND;
            brody_core_event(&c, &ev);
            t_end = step + 600;
            t_stand2 = -2;
        }
        if (t_stand2 == step) {
            t_stand2 = step + 5;                          /* not at rest yet: ask again soon */
        }
        if (t_end >= 0 && step >= t_end) {
            break;
        }
        if (step > 40000) {
            CHECK(0, "the script did not end");
            break;
        }
        brody_core_step(&c, dt, &in, &out);
        memcpy(in.angle_rad, out.goal_rad, sizeof in.angle_rad);
        air = out.air_mask;
        if (o->air != NULL && step < o->max_steps) {
            o->air[step] = (unsigned char)air;
        }
        o->walked |= out.state == BRODY_STATE_WALKING;
        o->sat |= out.state == BRODY_STATE_SITTING_DOWN;
        o->stood_again |= o->sat && out.state == BRODY_STATE_STANDING;
        state_walk = out.state == BRODY_STATE_STANDING || out.state == BRODY_STATE_WALKING;

        /* the loads: the feet that the core says carry share the weight (all of it once the body is up), with a lag */
        {
            int n = 0;
            float target;
            int up = out.state == BRODY_STATE_STANDING || out.state == BRODY_STATE_WALKING;
            for (i = 0; i < BRODY_LEG_COUNT; i++) {
                n += !((air >> i) & 1u);
            }
            for (i = 0; i < BRODY_LEG_COUNT; i++) {
                target = (up && n > 0 && !((air >> i) & 1u)) ? WEIGHT_N / (float)n : 0.0f;
                force[i] += (target - force[i]) * (1.0f - expf(-dt / LAG_S));
            }
        }
        /* the sensors, 40 samples a second */
        if (t >= next_sample) {
            next_sample += 0.025f;
            r.foot_seq++;
            r.foot_time_us = (uint64_t)(t * 1.0e6f);
            for (i = 0; i < BRODY_LEG_COUNT; i++) {
                float kpa;
                walk[i] += 0.1f * sqrtf(0.025f) * gauss(&g);
                kpa = 0.8f * force[i] / 0.4f;
                if (o->leak_leg == i && step >= o->leak_step) {
                    kpa *= expf(-(float)(step - o->leak_step) * dt / LEAK_TAU_S);
                }
                kpa += offset[i] + walk[i] + 0.05f * gauss(&g);
                kpa = kpa < 0.0f ? 0.0f : (kpa > BRODY_FEET_RANGE_KPA ? BRODY_FEET_RANGE_KPA : kpa);
                r.foot_counts[i] = (int32_t)(kpa * BRODY_FEET_COUNTS_PER_KPA);
            }
        }
        si.air_mask = air;
        si.stance_expected = state_walk;
        for (i = 0; i < BRODY_LEG_COUNT; i++) {
            si.contact[i] = (uint8_t)(force[i] > CONTACT_N);
        }
        brody_senses_run(&sn, &r, (uint64_t)(t * 1.0e6f), &si);
        if (sn.st.have & 1u) {
            for (i = 0; i < BRODY_LEG_COUNT; i++) {
                if (!sn.st.trusted[i]) {
                    if (i == o->leak_leg && step >= o->leak_step) {
                        if (o->lost_step < 0) {
                            o->lost_step = step;
                        }
                    } else {
                        o->doubted++;
                    }
                }
            }
        }
    }
}

static void test_no_false_distrust(void)
{
    static const brody_gait_kind kinds[2] = { BRODY_GAIT_TETRAPOD, BRODY_GAIT_WAVE };
    unsigned seed;
    int k;
    for (k = 0; k < 2; k++) {
        for (seed = 1; seed <= 5; seed++) {
            outcome o;
            memset(&o, 0, sizeof o);
            o.leak_leg = -1;
            o.leak_step = 1 << 30;
            run(kinds[k], seed, 60.0f, &o);
            CHECK(o.walked && o.sat && o.stood_again, "gait %d seed %u: the script did not walk, sit and stand again", k, seed);
            CHECK(o.doubted == 0, "gait %d seed %u: %d control steps with a sensor not trusted", k, seed, o.doubted);
        }
    }
}

/* A leak that begins while the foot carries and goes on carrying for at least `need` control steps after: found in time. */
static void test_leak_found_within_a_second(void)
{
    static const brody_gait_kind kinds[2] = { BRODY_GAIT_TETRAPOD, BRODY_GAIT_WAVE };
    static unsigned char air[8000];
    int k, tested = 0, worst = 0;
    for (k = 0; k < 2; k++) {
        outcome o;
        int leg, s0, walk_from = 400, walk_to = 1800;
        memset(&o, 0, sizeof o);
        o.leak_leg = -1;
        o.leak_step = 1 << 30;
        o.air = air;
        o.max_steps = 8000;
        run(kinds[k], 1, 30.0f, &o);
        for (leg = 1; leg < BRODY_LEG_COUNT; leg += 3) {
            for (s0 = walk_from; s0 < walk_to; s0 += 7) {
                int j, ok = 1;
                outcome l;
                for (j = 0; j < 15 && ok; j++) {   /* it carries for the next 0.3 s at least, and has carried for 0.1 s */
                    ok = !((air[s0 + j] >> leg) & 1u);
                }
                ok = ok && !((air[s0 - 5] >> leg) & 1u);
                if (!ok) {
                    continue;
                }
                memset(&l, 0, sizeof l);
                l.leak_leg = leg;
                l.leak_step = s0;
                run(kinds[k], 1, 30.0f, &l);
                tested++;
                CHECK(l.lost_step >= 0 && (l.lost_step - s0) * BRODY_CONTROL_PERIOD_MS <= 1000.0f,
                      "gait %d leg %d leak at step %d: lost at %d", k, leg, s0, l.lost_step);
                CHECK(l.doubted == 0, "gait %d leg %d leak at %d: another sensor was doubted", k, leg, s0);
                if (l.lost_step - s0 > worst) {
                    worst = l.lost_step - s0;
                }
            }
        }
    }
    CHECK(tested >= 20, "only %d leaks tested", tested);
    printf("body_senses_gait: %d leaks, the sensor is not trusted at most %.2f s after it begins\n", tested,
           (double)worst * (double)BRODY_CONTROL_PERIOD_MS / 1000.0);
}

int main(void)
{
    test_no_false_distrust();
    test_leak_found_within_a_second();
    printf("body_senses_gait: %s\n", failures ? "FAIL" : "PASS");
    return failures ? 1 : 0;
}
