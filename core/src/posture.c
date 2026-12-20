#include <math.h>
#include <string.h>

#include "brody/posture.h"

float brody_smoothstep(float p)
{
    if (!(p > 0.0f))
        return 0.0f;
    if (p >= 1.0f)
        return 1.0f;
    return p * p * p * (p * (6.0f * p - 15.0f) + 10.0f);
}

brody_pose brody_pose_standing(void)
{
    brody_pose p = { BRODY_FEMUR_AXIS_HEIGHT_MM, 0.0f, 0.0f, 0.0f };
    return p;
}

brody_pose brody_pose_rest(void)
{
    brody_pose p = { BRODY_REST_FEMUR_AXIS_HEIGHT_MM, 0.0f, 0.0f, 0.0f };
    return p;
}

brody_vec3 brody_foot_place(int leg, float reach_mm)
{
    brody_vec3 v = { 0.0f, 0.0f, 0.0f };
    if (leg < 0 || leg >= BRODY_LEG_COUNT)
        return v;
    const brody_leg_params *lp = &brody_legs[leg];
    float side = lp->mount_y_mm > 0.0f ? 1.0f : -1.0f;
    v.x = lp->mount_x_mm + reach_mm * sinf(lp->mount_angle_rad);
    v.y = lp->mount_y_mm + side * reach_mm * cosf(lp->mount_angle_rad);
    return v;
}

/* Rotation matrix R = Rz(yaw) Ry(pitch) Rx(roll), body to world. */
static void rotation(const brody_pose *p, float r[3][3])
{
    float cr = cosf(p->roll_rad), sr = sinf(p->roll_rad);
    float cp = cosf(p->pitch_rad), sp = sinf(p->pitch_rad);
    float cy = cosf(p->yaw_rad), sy = sinf(p->yaw_rad);
    r[0][0] = cy * cp; r[0][1] = cy * sp * sr - sy * cr; r[0][2] = cy * sp * cr + sy * sr;
    r[1][0] = sy * cp; r[1][1] = sy * sp * sr + cy * cr; r[1][2] = sy * sp * cr - cy * sr;
    r[2][0] = -sp;     r[2][1] = cp * sr;                r[2][2] = cp * cr;
}

brody_vec3 brody_world_to_body(const brody_pose *pose, brody_vec3 w)
{
    float r[3][3];
    rotation(pose, r);
    float x = w.x, y = w.y, z = w.z - pose->z_mm;
    brody_vec3 b = {
        r[0][0] * x + r[1][0] * y + r[2][0] * z,
        r[0][1] * x + r[1][1] * y + r[2][1] * z,
        r[0][2] * x + r[1][2] * y + r[2][2] * z,
    };
    return b;
}

static int pose_finite(const brody_pose *p)
{
    return p && isfinite(p->z_mm) && isfinite(p->roll_rad) && isfinite(p->pitch_rad) && isfinite(p->yaw_rad);
}

brody_posture_status brody_posture_angles(const brody_pose *pose, const brody_vec3 foot_world[BRODY_LEG_COUNT],
                                          float q[BRODY_SERVO_COUNT])
{
    if (!pose_finite(pose) || !foot_world || !q)
        return BRODY_POSTURE_BAD_INPUT;
    float out[BRODY_SERVO_COUNT];
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        brody_vec3 fb = brody_world_to_body(pose, foot_world[leg]);
        brody_kin_status st = brody_leg_ik(leg, &fb, &out[3 * leg]);
        switch (st) {
        case BRODY_KIN_OK: break;
        case BRODY_KIN_BAD_INPUT: return BRODY_POSTURE_BAD_INPUT;
        case BRODY_KIN_TOO_FAR:
        case BRODY_KIN_TOO_NEAR: return BRODY_POSTURE_OUT_OF_REACH;
        default: return BRODY_POSTURE_JOINT_LIMIT;
        }
    }
    memcpy(q, out, sizeof out);
    return BRODY_POSTURE_OK;
}

brody_posture_status brody_posture_belly(const brody_pose *pose)
{
    if (!pose_finite(pose))
        return BRODY_POSTURE_BAD_INPUT;
    float r[3][3];
    rotation(pose, r);
    /* the underside is a plane BRODY_FEMUR_AXIS_HEIGHT_MM - BRODY_UNDERSIDE_STANDING_MM below the femur axes */
    float zb = -(BRODY_FEMUR_AXIS_HEIGHT_MM - BRODY_UNDERSIDE_STANDING_MM);
    for (int i = 0; i < 4; i++) {
        float x = (i & 1) ? 0.5f * BRODY_BODY_LENGTH_MM : -0.5f * BRODY_BODY_LENGTH_MM;
        float y = (i & 2) ? 0.5f * BRODY_BODY_WIDTH_MM : -0.5f * BRODY_BODY_WIDTH_MM;
        float zw = pose->z_mm + r[2][0] * x + r[2][1] * y + r[2][2] * zb;
        if (zw < BRODY_POSTURE_BELLY_CLEARANCE_MIN_MM)
            return BRODY_POSTURE_BELLY;
    }
    return BRODY_POSTURE_OK;
}

brody_posture_status brody_posture_check(const brody_pose *pose, float q[BRODY_SERVO_COUNT])
{
    if (!pose_finite(pose))
        return BRODY_POSTURE_BAD_INPUT;
    brody_posture_status st = brody_posture_belly(pose);
    if (st != BRODY_POSTURE_OK)
        return st;
    brody_vec3 feet[BRODY_LEG_COUNT];
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++)
        feet[leg] = brody_foot_place(leg, BRODY_FOOT_REACH_MM);
    return brody_posture_angles(pose, feet, q);
}

/* ---- the sequence ----------------------------------------------------------------------- */

/* One group of feet takes lift + move + lower; the two groups follow each other. */
#define GROUP_TIME (2.0f * BRODY_POSTURE_LIFT_TIME_S + BRODY_POSTURE_MOVE_TIME_S)

float brody_sequence_duration(void)
{
    return 2.0f * GROUP_TIME + BRODY_POSTURE_RISE_TIME_S;
}

/* Reach and height above the floor of a foot of the group that starts at `t0`, at time u. */
static void foot_at(float u, float t0, float *reach, float *z)
{
    const float lift = BRODY_POSTURE_LIFT_HEIGHT_MM;
    const float tl = BRODY_POSTURE_LIFT_TIME_S, tm = BRODY_POSTURE_MOVE_TIME_S;
    float l = u - t0;
    *reach = BRODY_REST_FOOT_REACH_MM;
    *z = 0.0f;
    if (l <= 0.0f)
        return;
    if (l < tl) {
        *z = lift * brody_smoothstep(l / tl);
    } else if (l < tl + tm) {
        *z = lift;
        *reach = BRODY_REST_FOOT_REACH_MM +
                 (BRODY_FOOT_REACH_MM - BRODY_REST_FOOT_REACH_MM) * brody_smoothstep((l - tl) / tm);
    } else if (l < 2.0f * tl + tm) {
        *z = lift * (1.0f - brody_smoothstep((l - tl - tm) / tl));
        *reach = BRODY_FOOT_REACH_MM;
    } else {
        *reach = BRODY_FOOT_REACH_MM;
    }
}

float brody_sequence_height(float u)
{
    float rise_start = 2.0f * GROUP_TIME;
    if (u <= rise_start)
        return BRODY_REST_FEMUR_AXIS_HEIGHT_MM;
    return BRODY_REST_FEMUR_AXIS_HEIGHT_MM +
           (BRODY_FEMUR_AXIS_HEIGHT_MM - BRODY_REST_FEMUR_AXIS_HEIGHT_MM) *
               brody_smoothstep((u - rise_start) / BRODY_POSTURE_RISE_TIME_S);
}

brody_posture_status brody_sequence_goals(float u, float q[BRODY_SERVO_COUNT], float *height_mm)
{
    float total = brody_sequence_duration();
    if (!(u > 0.0f))
        u = 0.0f;
    if (u > total)
        u = total;
    float h = brody_sequence_height(u);
    brody_pose pose = { h, 0.0f, 0.0f, 0.0f };
    brody_vec3 feet[BRODY_LEG_COUNT];
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        float reach, z;
        /* bus A first, then bus B: the two groups of four that will alternate in the gait */
        foot_at(u, brody_legs[leg].bus == BRODY_BUS_A ? 0.0f : GROUP_TIME, &reach, &z);
        feet[leg] = brody_foot_place(leg, reach);
        feet[leg].z = z;
    }
    brody_posture_status st = brody_posture_angles(&pose, feet, q);
    if (st == BRODY_POSTURE_OK && height_mm)
        *height_mm = h;
    return st;
}
