#ifndef BRODY_POSTURE_H
#define BRODY_POSTURE_H

#include "brody/kin.h"
#include "brody/params.h"

/* Posture: the pose of the body over feet that stay where they are on the floor, and the two
 * sequences that take the body from its belly to the standing pose and back.
 *
 * Two frames. The BODY frame is the one of kin.h (origin at the centre of the body, at the height
 * of the femur axes). The WORLD frame has the same x and y axes when the pose is flat, its origin
 * on the floor under the centre of the body, z up: a foot on the floor has z = 0.
 *
 * A pose is the height of the femur axes above the floor, and roll, pitch and yaw as rotations of
 * the body about its own x (forward), y (left) and z (up) axes, applied in the order yaw, pitch,
 * roll (R = Rz Ry Rx, right-hand rule: a positive roll lifts the left side, a positive pitch puts
 * the nose down, a positive yaw turns the nose to the left). The pose pivots about the centre of the
 * body; there is no horizontal shift. Millimetres and radians. Joint index of a leg j,
 * joint k (BRODY_JOINT_*) in an array of 24 angles: 3 * j + k.
 */

typedef struct {
    float z_mm;      /* height of the femur axes above the floor */
    float roll_rad;
    float pitch_rad;
    float yaw_rad;
} brody_pose;

typedef enum {
    BRODY_POSTURE_OK = 0,
    BRODY_POSTURE_BAD_INPUT,      /* NaN or infinity */
    BRODY_POSTURE_OUT_OF_REACH,   /* a foot is farther or nearer to its femur axis than the leg can */
    BRODY_POSTURE_JOINT_LIMIT,    /* reachable, but a joint would leave its travel */
    BRODY_POSTURE_BELLY           /* the underside of the body would come nearer to the floor than allowed */
} brody_posture_status;

/* The standing pose (femur axes at BRODY_FEMUR_AXIS_HEIGHT_MM, flat) and the rest pose (belly on the
 * floor: femur axes at BRODY_REST_FEMUR_AXIS_HEIGHT_MM, flat). */
brody_pose brody_pose_standing(void);
brody_pose brody_pose_rest(void);

/* World place of the foot of leg `leg` on the floor: from its coxa axis, `reach_mm` out along the
 * mount direction (coxa angle 0). The neutral places are reach BRODY_FOOT_REACH_MM (standing) and
 * BRODY_REST_FOOT_REACH_MM (rest). A leg index out of range gives the origin. */
brody_vec3 brody_foot_place(int leg, float reach_mm);

/* A point of the world frame in the body frame of `pose`. */
brody_vec3 brody_world_to_body(const brody_pose *pose, brody_vec3 world);

/* The 24 joint angles that put the feet at `foot_world[8]` with the body in `pose`. On
 * BRODY_POSTURE_OK `q` is filled, inside the limits; on any other status `q` is untouched. */
brody_posture_status brody_posture_angles(const brody_pose *pose, const brody_vec3 foot_world[BRODY_LEG_COUNT],
                                          float q[BRODY_SERVO_COUNT]);

/* The lowest point of the underside of the body (its four corners) is at least
 * BRODY_POSTURE_BELLY_CLEARANCE_MIN_MM above the floor. BRODY_POSTURE_BELLY if not. */
brody_posture_status brody_posture_belly(const brody_pose *pose);

/* The check of a pose asked for while standing: finite, the belly clear, the feet at their standing
 * places (BRODY_FOOT_REACH_MM) reachable inside the limits. On OK `q` holds the angles. */
brody_posture_status brody_posture_check(const brody_pose *pose, float q[BRODY_SERVO_COUNT]);

/* Standing up, as a function of the time u of the sequence, 0 <= u <= brody_sequence_duration():
 * u = 0 the body on its belly (rest pose, feet at the rest reach); then the legs of bus A, then
 * those of bus B, each foot is lifted, moved to the standing reach and set down, while the body lies
 * on its belly; then all the feet push down together and the body rises to the standing pose. At
 * u = duration the angles are those of the standing pose. Sitting down is the same function run
 * backwards. Every segment starts and ends at zero speed (a polynomial profile). `height_mm`, if not
 * null, gets the height of the femur axes above the floor. Out of range u is clamped. */
float brody_sequence_duration(void);
float brody_sequence_height(float u);   /* the height of the femur axes at time u */
brody_posture_status brody_sequence_goals(float u, float q[BRODY_SERVO_COUNT], float *height_mm);

/* Smooth step 0..1: 10p^3 - 15p^4 + 6p^5 on 0 <= p <= 1 (zero speed and acceleration at both ends). */
float brody_smoothstep(float p);

#endif
