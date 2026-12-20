#ifndef BRODY_KIN_H
#define BRODY_KIN_H

/* Kinematics of one leg: coxa, femur, tibia. Lengths in millimetres, angles in radians.
 *
 * Body frame: x forward, y left, z up. The origin is the centre of the body in the horizontal
 * plane, AT THE HEIGHT OF THE FEMUR AXES: a foot that stands on the floor is at
 * z = -BRODY_FEMUR_AXIS_HEIGHT_MM, and nothing here depends on the posture.
 *
 * A leg: the coxa turns about a vertical axis at the mount point; the femur and the tibia move
 * in the vertical plane that contains the leg.
 *  - Direction of the leg in the horizontal plane = mount angle + coxa angle, measured from the
 *    sideways axis (+y for a left leg, -y for a right leg) towards the front. A positive coxa
 *    angle turns the foot towards the front.
 *  - Femur angle: 0 horizontal, positive up.
 *  - Tibia angle: from the line of the femur; negative = folded down. The knee is always up.
 *  - Horizontal reach from the coxa axis: coxa + femur cos(f) + tibia cos(f + t);
 *    height above the femur axis: femur sin(f) + tibia sin(f + t).
 *
 * Legs are indexed 0..BRODY_LEG_COUNT-1 as in brody_legs[] (params.h). Angles of a leg are
 * q[0] = coxa, q[1] = femur, q[2] = tibia. Single-precision float only.
 */

typedef struct {
    float x, y, z;
} brody_vec3;

/* Points of a leg in the body frame. */
typedef struct {
    brody_vec3 mount;       /* coxa axis, at the height of the femur axis */
    brody_vec3 femur_axis;  /* femur axis (the coxa length from the mount) */
    brody_vec3 tibia_axis;  /* tibia axis, the knee */
    brody_vec3 foot;
} brody_leg_points;

typedef enum {
    BRODY_KIN_OK = 0,
    BRODY_KIN_BAD_INPUT,    /* NaN or infinity in the input, or a leg index out of range */
    BRODY_KIN_TOO_FAR,      /* farther from the femur axis than femur + tibia */
    BRODY_KIN_TOO_NEAR,     /* nearer to the femur axis than |femur - tibia| */
    BRODY_KIN_COXA_LIMIT,   /* reachable, but the coxa would leave its limits */
    BRODY_KIN_FEMUR_LIMIT,
    BRODY_KIN_TIBIA_LIMIT
} brody_kin_status;

/* Forward kinematics of leg `leg`. On BRODY_KIN_OK `out` is filled; on any other status it is
 * left untouched. Angles outside the limits are accepted (use brody_leg_within_limits). */
brody_kin_status brody_leg_fk(int leg, const float q[3], brody_leg_points *out);

/* Inverse kinematics, knee up: the angles that put the foot of leg `leg` at `foot`.
 * A foot behind the coxa axis (negative reach) is solved with the leg pointing away from it,
 * when the coxa limits allow that and not the direct solution.
 * Checks, in this order: bad input; too far; too near; coxa, femur, tibia limit.
 * On BRODY_KIN_OK `q` holds the angles, inside the limits (to a tolerance of 2e-5 rad, then
 * clamped). On a limit status `q` holds the finite angles that were found, outside the limit
 * (the caller may clamp them). On any other status `q` is left untouched. Never a NaN. */
brody_kin_status brody_leg_ik(int leg, const brody_vec3 *foot, float q[3]);

/* 1 if all three angles are finite and inside the limits of params.h (inclusive), else 0. */
int brody_leg_within_limits(const float q[3]);

/* Clamp the angles into the limits, in place. A NaN is taken as 0 first. */
void brody_leg_clamp(float q[3]);

/* Joint angle <-> servo position (steps, 0..BRODY_SERVO_STEPS_PER_TURN-1, zero at
 * BRODY_SERVO_ZERO_STEP). The direction comes from brody_servo_sign[leg][joint]. The step is
 * rounded and limited to the range; a NaN or a bad index gives the zero step / 0 rad. */
int brody_servo_step_from_angle(int leg, int joint, float rad);
float brody_servo_angle_from_step(int leg, int joint, int step);

#endif
