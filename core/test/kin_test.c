#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "brody/kin.h"
#include "brody/params.h"

#define PI_F 3.14159265358979f

#define CHECK(cond, ...)                                  \
    do {                                                  \
        if (!(cond)) {                                    \
            printf("kin_test: FAIL (line %d): ", __LINE__); \
            printf(__VA_ARGS__);                          \
            printf("\n");                                 \
            return 1;                                     \
        }                                                 \
    } while (0)

static float dist3(brody_vec3 a, brody_vec3 b)
{
    return sqrtf((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
}

/* A point at horizontal distance h from the coxa axis of `leg`, in the direction
 * mount angle + coxa, at height z (written here independently of kin.c from the stated frame). */
static brody_vec3 point_at(int leg, float coxa, float h, float z)
{
    const brody_leg_params *lp = &brody_legs[leg];
    float a = lp->mount_angle_rad + coxa;
    float side = lp->mount_y_mm > 0.0f ? 1.0f : -1.0f;
    brody_vec3 p = { lp->mount_x_mm + h * sinf(a), lp->mount_y_mm + side * h * cosf(a), z };
    return p;
}

static uint32_t rng_state = 12345u;
static float rnd(float lo, float hi)
{
    rng_state = rng_state * 1664525u + 1013904223u;
    return lo + (hi - lo) * ((float)(rng_state >> 8) / 16777216.0f);
}

static int test_grid(long *count, float *worst)
{
    enum { NC = 15, NF = 21, NT = 18 };
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++)
        for (int i = 0; i < NC; i++)
            for (int j = 0; j < NF; j++)
                for (int k = 0; k < NT; k++) {
                    float q[3], back[3] = { 9.0f, 9.0f, 9.0f };
                    int idx[3] = { i, j, k }, n[3] = { NC, NF, NT };
                    for (int a = 0; a < 3; a++) {
                        float lo = brody_joint_limit_rad[a][0], hi = brody_joint_limit_rad[a][1];
                        q[a] = lo + (hi - lo) * (float)idx[a] / (float)(n[a] - 1);
                    }
                    brody_leg_points p;
                    CHECK(brody_leg_fk(leg, q, &p) == BRODY_KIN_OK, "fk leg %d", leg);
                    brody_kin_status st = brody_leg_ik(leg, &p.foot, back);
                    CHECK(st == BRODY_KIN_OK, "ik status %d leg %d q %g %g %g", (int)st, leg, (double)q[0],
                          (double)q[1], (double)q[2]);
                    CHECK(brody_leg_within_limits(back), "angles outside the limits, leg %d", leg);
                    brody_leg_points p2;
                    CHECK(brody_leg_fk(leg, back, &p2) == BRODY_KIN_OK, "fk of the solution");
                    float e = dist3(p.foot, p2.foot);
                    if (e > *worst)
                        *worst = e;
                    CHECK(e < 0.05f, "roundtrip error %g mm, leg %d", (double)e, leg);
                    (*count)++;
                }
    return 0;
}

static int test_unreachable(void)
{
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        float sentinel[3] = { 7.0f, 7.0f, 7.0f }, q[3] = { 7.0f, 7.0f, 7.0f };
        brody_vec3 p;

        p = point_at(leg, 0.0f, 300.0f, 0.0f);
        CHECK(brody_leg_ik(leg, &p, q) == BRODY_KIN_TOO_FAR, "too far, leg %d", leg);
        CHECK(q[0] == sentinel[0] && q[1] == sentinel[1] && q[2] == sentinel[2], "q touched on too far");

        p = point_at(leg, 0.0f, BRODY_LEG_COXA_MM, -10.0f); /* 10 mm from the femur axis */
        CHECK(brody_leg_ik(leg, &p, q) == BRODY_KIN_TOO_NEAR, "too near, leg %d", leg);
        CHECK(q[0] == sentinel[0] && q[1] == sentinel[1] && q[2] == sentinel[2], "q touched on too near");

        p = point_at(leg, 1.05f, BRODY_FOOT_REACH_MM, -BRODY_FEMUR_AXIS_HEIGHT_MM); /* coxa 60 deg */
        CHECK(brody_leg_ik(leg, &p, q) == BRODY_KIN_COXA_LIMIT, "coxa limit, leg %d", leg);
        CHECK(isfinite(q[0]) && isfinite(q[1]) && isfinite(q[2]), "NaN on a limit status");
        q[0] = q[1] = q[2] = 7.0f;

        p = point_at(leg, 0.0f, BRODY_LEG_COXA_MM + 20.0f, 150.0f);
        CHECK(brody_leg_ik(leg, &p, q) == BRODY_KIN_FEMUR_LIMIT, "femur limit, leg %d", leg);
        CHECK(q[1] > brody_joint_limit_rad[1][1], "femur angle not above its limit");
        q[0] = q[1] = q[2] = 7.0f;

        p = point_at(leg, 0.0f, BRODY_LEG_COXA_MM + 189.5f, 0.0f);
        CHECK(brody_leg_ik(leg, &p, q) == BRODY_KIN_TIBIA_LIMIT, "tibia limit, leg %d", leg);
        CHECK(q[2] > brody_joint_limit_rad[2][1], "tibia angle not above its limit");
    }
    return 0;
}

static int test_bad_input(void)
{
    const float bad[3] = { NAN, INFINITY, -INFINITY };
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++)
        for (int a = 0; a < 3; a++)
            for (int b = 0; b < 3; b++) {
                brody_vec3 p = { 100.0f, 100.0f, -80.0f };
                float q[3] = { 7.0f, 7.0f, 7.0f };
                (&p.x)[a] = bad[b];
                CHECK(brody_leg_ik(leg, &p, q) == BRODY_KIN_BAD_INPUT, "bad input leg %d", leg);
                CHECK(q[0] == 7.0f && q[1] == 7.0f && q[2] == 7.0f, "q touched on bad input");
                float qa[3] = { 0.0f, 0.0f, -1.0f };
                brody_leg_points pts;
                qa[a] = bad[b];
                CHECK(brody_leg_fk(leg, qa, &pts) == BRODY_KIN_BAD_INPUT, "fk bad input");
            }
    brody_vec3 ok = { 100.0f, 100.0f, -80.0f };
    float q[3] = { 7.0f, 7.0f, 7.0f };
    CHECK(brody_leg_ik(-1, &ok, q) == BRODY_KIN_BAD_INPUT, "leg -1");
    CHECK(brody_leg_ik(BRODY_LEG_COUNT, &ok, q) == BRODY_KIN_BAD_INPUT, "leg 8");
    CHECK(brody_leg_ik(0, NULL, q) == BRODY_KIN_BAD_INPUT, "null foot");
    CHECK(q[0] == 7.0f, "q touched");
    return 0;
}

static int test_sweep(void)
{
    long ok = 0;
    for (int n = 0; n < 6000; n++) {
        int leg = n % BRODY_LEG_COUNT;
        brody_vec3 p = { rnd(-400.0f, 400.0f), rnd(-400.0f, 400.0f), rnd(-300.0f, 300.0f) };
        if (n % 500 == 499) { /* the extremes of a float */
            p.x = (n % 2) ? 3.0e38f : -3.0e38f;
            p.y = -3.0e38f;
        }
        float q[3] = { 7.0f, 7.0f, 7.0f };
        brody_kin_status st = brody_leg_ik(leg, &p, q);
        CHECK(!isnan(q[0]) && !isnan(q[1]) && !isnan(q[2]), "NaN out for (%g %g %g)", (double)p.x,
              (double)p.y, (double)p.z);
        CHECK(st >= BRODY_KIN_OK && st <= BRODY_KIN_TIBIA_LIMIT, "unknown status");
        if (st == BRODY_KIN_OK) {
            brody_leg_points pts;
            CHECK(brody_leg_within_limits(q), "OK outside the limits");
            CHECK(brody_leg_fk(leg, q, &pts) == BRODY_KIN_OK, "fk");
            CHECK(dist3(pts.foot, p) < 0.05f, "OK but the foot is %g mm off", (double)dist3(pts.foot, p));
            ok++;
        } else if (st == BRODY_KIN_TOO_FAR || st == BRODY_KIN_TOO_NEAR) {
            CHECK(q[0] == 7.0f && q[1] == 7.0f && q[2] == 7.0f, "q touched on an error");
        }
    }
    CHECK(ok > 0, "no point of the sweep was reachable");
    return 0;
}

static int test_poses(void)
{
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        float q[3];
        brody_vec3 p = point_at(leg, 0.0f, BRODY_FOOT_REACH_MM, -BRODY_FEMUR_AXIS_HEIGHT_MM);
        CHECK(brody_leg_ik(leg, &p, q) == BRODY_KIN_OK, "standing pose, leg %d", leg);
        CHECK(fabsf(q[0]) < 1e-4f, "standing coxa angle %g", (double)q[0]);
        p = point_at(leg, 0.0f, BRODY_REST_FOOT_REACH_MM, -BRODY_REST_FEMUR_AXIS_HEIGHT_MM);
        CHECK(brody_leg_ik(leg, &p, q) == BRODY_KIN_OK, "rest pose, leg %d", leg);
    }
    return 0;
}

static int test_helpers(void)
{
    float q[3] = { 5.0f, -5.0f, NAN };
    CHECK(!brody_leg_within_limits(q), "outside accepted");
    brody_leg_clamp(q);
    CHECK(brody_leg_within_limits(q), "clamp does not give an inside value");
    CHECK(q[0] == brody_joint_limit_rad[0][1] && q[1] == brody_joint_limit_rad[1][0], "clamp");
    CHECK(q[2] == brody_joint_limit_rad[2][1], "NaN not taken as 0");

    CHECK(brody_servo_step_from_angle(0, 0, 0.0f) == BRODY_SERVO_ZERO_STEP, "zero step");
    CHECK(brody_servo_step_from_angle(0, 1, PI_F / 2.0f) == 3072, "quarter turn");
    CHECK(brody_servo_step_from_angle(0, 1, 100.0f) == BRODY_SERVO_STEPS_PER_TURN - 1, "upper limit");
    CHECK(brody_servo_step_from_angle(0, 1, -100.0f) == 0, "lower limit");
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++)
        for (int j = 0; j < 3; j++)
            for (int s = 0; s < BRODY_SERVO_STEPS_PER_TURN; s += 7) {
                float a = brody_servo_angle_from_step(leg, j, s);
                CHECK(brody_servo_step_from_angle(leg, j, a) == s, "step %d does not come back", s);
            }
    return 0;
}

int main(void)
{
    long count = 0;
    float worst = 0.0f;
    if (test_grid(&count, &worst) || test_unreachable() || test_bad_input() || test_sweep() ||
        test_poses() || test_helpers())
        return 1;
    if (count < 10000) {
        printf("kin_test: FAIL: only %ld points\n", count);
        return 1;
    }
    printf("ik_roundtrip: PASS (%ld points, largest error %.5f mm)\n", count, (double)worst);
    return 0;
}
