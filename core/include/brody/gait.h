#ifndef BRODY_GAIT_H
#define BRODY_GAIT_H

#include "brody/kin.h"
#include "brody/params.h"

/* The gaits: from a velocity command to the places of the eight feet, every control period.
 *
 * Frame. The feet are given in the horizontal frame of the body: the world frame of posture.h of a
 * body that stands flat (x forward, y left, origin on the floor under the centre of the body, z up;
 * a foot on the floor has z = 0). The body moves, so a foot on the floor moves in this frame exactly
 * as a point fixed to the floor does when the body moves with the applied twist: translated by the
 * opposite of the displacement of the body and turned by the opposite of its turn, the exact motion
 * of a constant twist over the period (an arc), not an approximation.
 *
 * Two gaits. TETRAPOD: the legs of bus A (L1, R2, L3, R4) swing together in the first half of the
 * cycle and the legs of bus B in the second, so that at least four feet are on the floor at every
 * instant. WAVE: the legs of each side swing one after the other, from the rear to the front, the
 * two sides half a cycle apart, so that at least six feet are on the floor at every instant.
 *
 * A swing goes from the place where the foot stood to a place ahead, chosen so that the stance that
 * follows is centred on the neutral place for the commanded twist (the place is followed until 70 % of
 * the swing, then it is kept). In the frame of the floor the foot starts and ends at rest: its speed
 * rises on a cosine ramp, stays level, and falls on a ramp. Its height is the bell sin^2 of the swing,
 * BRODY_FOOT_LIFT_MM at the top. So it lands with zero speed relative to the floor.
 *
 * The twist is limited (brody_gait_limit) and its change is limited (a ramp): the legs plan their steps
 * for where the ramp is going.
 *
 * Units: millimetres, radians, seconds. No heap, no input or output. */

typedef enum {
    BRODY_GAIT_TETRAPOD = 0,
    BRODY_GAIT_WAVE
} brody_gait_kind;

/* Velocity of the body: millimetres per second forward and to the left, radians per second turning
 * to the left. (The protocol of body/ converts from m/s.) */
typedef struct {
    float vx_mm_s, vy_mm_s, wz_rad_s;
} brody_twist;

typedef struct {
    brody_gait_kind kind;
    brody_twist applied;               /* the twist the body moves with now (limited, ramped) */
    brody_twist ahead;                 /* where the applied twist is going, as the feet in the air plan for it */
    float p[BRODY_LEG_COUNT][3];       /* foot places, horizontal frame of the body, z above the floor */
    float tscale;                      /* the steps of a return are slowed by this (1 or more) when the feet are far from home */
    int phase_fresh;                   /* the cycle clock starts at the next step */
    float phase;                       /* cycle clock, 0 to 1 */
    int walking;                       /* a cycle of steps is running */
    int returning;                     /* a cycle of steps back to the neutral places is running */
    int leg_state[BRODY_LEG_COUNT];    /* 0 stance, 1 swing, 2 straight down (quick stop) */
    float leg_t[BRODY_LEG_COUNT];      /* seconds since the swing started */
    float leg_z0[BRODY_LEG_COUNT];     /* height at the start of a quick landing */
    float tgt[BRODY_LEG_COUNT][2];     /* where a foot in the air will land (moves with the body frame) */
    int tgt_set[BRODY_LEG_COUNT];
} brody_gait;

/* Feet at the neutral places, all on the floor, at rest; the default gait is the tetrapod. */
void brody_gait_init(brody_gait *g);

/* The command limited to what the gait can do: each component to its maximum (BRODY_GAIT_MAX_*), then
 * all three scaled together so that no foot, at its neutral place, moves faster than a step length per
 * stance. A NaN or infinity gives zero. */
brody_twist brody_gait_limit(brody_gait_kind kind, const brody_twist *cmd);

/* One control period of `dt` seconds for the command `cmd` (limited here, and ramped at the
 * BRODY_GAIT_ACCEL_* limits). Writes the 8 foot places. A command that is not zero starts the steps
 * from the neutral places (if the feet are not there, they are first brought back, a step at a time,
 * on the spot, with the body not advancing); a zero command lets the legs finish their steps and
 * come back to the neutral places. Returns 1 when every foot is on the floor at its neutral place
 * and the body does not move (and nothing is started), else 0. */
int brody_gait_step(brody_gait *g, float dt, const brody_twist *cmd, brody_vec3 feet[BRODY_LEG_COUNT]);

/* The quick stop: the body stops advancing at once, every foot in the air goes straight down where it
 * is, in BRODY_GAIT_QUICK_STOP_TIME_S, and the feet stay where they are. */
void brody_gait_quick_stop(brody_gait *g);

/* Continue a quick landing while the body stands (call it every period; it writes the feet).
 * Returns 1 while a foot is still coming down. */
int brody_gait_land(brody_gait *g, float dt, brody_vec3 feet[BRODY_LEG_COUNT]);

/* The feet that are on the floor now: bit `leg` set (bit 0 is L1, as in brody_legs[]). A foot is on
 * the floor from the end of its swing (or landing) to the start of the next. */
unsigned brody_gait_feet_down(const brody_gait *g);

/* 1 if every foot is on the floor at its neutral place. */
int brody_gait_at_neutral(const brody_gait *g);

/* 1 if a foot is in the air or the body is moving or a cycle is running. */
int brody_gait_busy(const brody_gait *g);

/* The cycle time and the swing time of a gait, seconds. */
float brody_gait_cycle_s(brody_gait_kind kind);
float brody_gait_swing_s(brody_gait_kind kind);

#endif
