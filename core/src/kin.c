#include "brody/kin.h"

#include <math.h>

#include "brody/params.h"

#define PI_F 3.14159265358979f
#define LIMIT_TOL 2e-5f /* rad: float noise at a limit is not a violation */

static int leg_ok(int leg)
{
    return leg >= 0 && leg < BRODY_LEG_COUNT;
}

static int finite3(const float v[3])
{
    return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

/* An angle in (-pi, pi] */
static float wrap(float a)
{
    while (a > PI_F)
        a -= 2.0f * PI_F;
    while (a <= -PI_F)
        a += 2.0f * PI_F;
    return a;
}

/* Horizontal unit vector of the leg for a direction angle a (mount + coxa) */
static void direction(int leg, float a, float *dx, float *dy)
{
    float side = brody_legs[leg].mount_y_mm >= 0.0f ? 1.0f : -1.0f;
    *dx = sinf(a);
    *dy = side * cosf(a);
}

brody_kin_status brody_leg_fk(int leg, const float q[3], brody_leg_points *out)
{
    if (!leg_ok(leg) || !q || !out || !finite3(q))
        return BRODY_KIN_BAD_INPUT;
    const brody_leg_params *lp = &brody_legs[leg];
    float dx, dy;
    direction(leg, lp->mount_angle_rad + q[0], &dx, &dy);

    float kr = BRODY_LEG_COXA_MM + BRODY_LEG_FEMUR_MM * cosf(q[1]);
    float kz = BRODY_LEG_FEMUR_MM * sinf(q[1]);
    float fr = kr + BRODY_LEG_TIBIA_MM * cosf(q[1] + q[2]);
    float fz = kz + BRODY_LEG_TIBIA_MM * sinf(q[1] + q[2]);

    brody_leg_points p;
    p.mount = (brody_vec3){ lp->mount_x_mm, lp->mount_y_mm, 0.0f };
    p.femur_axis = (brody_vec3){ lp->mount_x_mm + BRODY_LEG_COXA_MM * dx,
                                 lp->mount_y_mm + BRODY_LEG_COXA_MM * dy, 0.0f };
    p.tibia_axis = (brody_vec3){ lp->mount_x_mm + kr * dx, lp->mount_y_mm + kr * dy, kz };
    p.foot = (brody_vec3){ lp->mount_x_mm + fr * dx, lp->mount_y_mm + fr * dy, fz };
    *out = p;
    return BRODY_KIN_OK;
}

brody_kin_status brody_leg_ik(int leg, const brody_vec3 *foot, float q[3])
{
    if (!leg_ok(leg) || !foot || !q || !isfinite(foot->x) || !isfinite(foot->y) || !isfinite(foot->z))
        return BRODY_KIN_BAD_INPUT;
    const brody_leg_params *lp = &brody_legs[leg];
    float dx = foot->x - lp->mount_x_mm;
    float dy = foot->y - lp->mount_y_mm;
    float dz = foot->z;
    float h = hypotf(dx, dy);
    if (!isfinite(h) || !isfinite(dz))
        return BRODY_KIN_TOO_FAR;

    /* Direction in the horizontal plane: left a = pi/2 - psi, right a = psi + pi/2. A foot behind
     * the coxa axis (a negative reach) lies in the opposite direction, pi away: that solution is
     * taken when the first one is outside the coxa limits and this one is inside. */
    float psi = atan2f(dy, dx);
    float a = (lp->mount_y_mm >= 0.0f) ? PI_F * 0.5f - psi : psi + PI_F * 0.5f;
    float q0 = wrap(a - lp->mount_angle_rad);
    float reach = h;
    if (q0 < brody_joint_limit_rad[0][0] - LIMIT_TOL || q0 > brody_joint_limit_rad[0][1] + LIMIT_TOL) {
        float q0b = wrap(q0 + PI_F);
        if (q0b >= brody_joint_limit_rad[0][0] - LIMIT_TOL && q0b <= brody_joint_limit_rad[0][1] + LIMIT_TOL) {
            q0 = q0b;
            reach = -h;
        }
    }

    /* Plane of the leg: r from the femur axis, dz above it. */
    float r = reach - BRODY_LEG_COXA_MM;
    float d2 = r * r + dz * dz;
    float f = BRODY_LEG_FEMUR_MM, t = BRODY_LEG_TIBIA_MM;
    float reach_max = f + t, reach_min = fabsf(f - t);
    if (!isfinite(d2) || d2 > reach_max * reach_max)
        return BRODY_KIN_TOO_FAR;
    if (d2 < reach_min * reach_min)
        return BRODY_KIN_TOO_NEAR;

    float c2 = (d2 - f * f - t * t) / (2.0f * f * t);
    c2 = fminf(1.0f, fmaxf(-1.0f, c2));
    float q2 = -acosf(c2); /* knee up */
    float q1 = atan2f(dz, r) - atan2f(t * sinf(q2), f + t * cosf(q2));

    float res[3] = { q0, q1, q2 };
    brody_kin_status st = BRODY_KIN_OK;
    for (int j = 2; j >= 0; j--) {
        if (res[j] < brody_joint_limit_rad[j][0] - LIMIT_TOL || res[j] > brody_joint_limit_rad[j][1] + LIMIT_TOL)
            st = (brody_kin_status)(BRODY_KIN_COXA_LIMIT + j);
    }
    if (st == BRODY_KIN_OK)
        brody_leg_clamp(res);
    for (int j = 0; j < 3; j++)
        q[j] = res[j];
    return st;
}

int brody_leg_within_limits(const float q[3])
{
    if (!q || !finite3(q))
        return 0;
    for (int j = 0; j < 3; j++)
        if (q[j] < brody_joint_limit_rad[j][0] || q[j] > brody_joint_limit_rad[j][1])
            return 0;
    return 1;
}

void brody_leg_clamp(float q[3])
{
    if (!q)
        return;
    for (int j = 0; j < 3; j++) {
        float v = isnan(q[j]) ? 0.0f : q[j];
        q[j] = fminf(brody_joint_limit_rad[j][1], fmaxf(brody_joint_limit_rad[j][0], v));
    }
}

int brody_servo_step_from_angle(int leg, int joint, float rad)
{
    if (!leg_ok(leg) || joint < 0 || joint > 2 || isnan(rad))
        return BRODY_SERVO_ZERO_STEP;
    float steps = (float)brody_servo_sign[leg][joint] * rad * ((float)BRODY_SERVO_STEPS_PER_TURN / (2.0f * PI_F));
    steps = fminf((float)BRODY_SERVO_STEPS_PER_TURN, fmaxf(-(float)BRODY_SERVO_STEPS_PER_TURN, steps));
    int s = BRODY_SERVO_ZERO_STEP + (int)lroundf(steps);
    if (s < 0)
        s = 0;
    if (s > BRODY_SERVO_STEPS_PER_TURN - 1)
        s = BRODY_SERVO_STEPS_PER_TURN - 1;
    return s;
}

float brody_servo_angle_from_step(int leg, int joint, int step)
{
    if (!leg_ok(leg) || joint < 0 || joint > 2)
        return 0.0f;
    return (float)brody_servo_sign[leg][joint] * (float)(step - BRODY_SERVO_ZERO_STEP)
           * (2.0f * PI_F / (float)BRODY_SERVO_STEPS_PER_TURN);
}
