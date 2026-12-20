#ifndef BRODY_SENSES_H
#define BRODY_SENSES_H

/* What the body makes of the senses (task 2.18, design D13): the pressure of the eight feet and the attitude
 * of the body. It knows nothing of the machine: it is given the latest readings (brody_sense), the time, and
 * what the control loop knows (the feet that the core says are in the air, the load of the servos, where the
 * feet are), and it keeps:
 *   - a zero for each foot, taken again whenever the core says that the foot is in the air, never while it
 *     carries (a foot is taken as free of load only after `zero_delay`, because the servos lag the core, and
 *     a reading far above the zero is not taken into it);
 *   - the touch of each foot, with two thresholds (on and off) over the zero;
 *   - the centre of pressure in the body frame, valid only when the pressures are enough;
 *   - the trust in each sensor: a foot that should carry (the core says stance), whose servos say that it
 *     does, is not trusted if its pressure stays below the touch threshold for `distrust_time` in all, or if
 *     its pressure falls steadily (a leak: each reading under 0.9 of the one 0.1 s before, for
 *     0.2 s, with the servos carrying all the while: a weight that shifts is a step, not a steady fall);
 *     its touch is then taken from the load of its servos, until a swing after which its pressure behaves;
 *   - the roll and pitch of the inertial sensor, passed on, and the age of both senses.
 * Portable C11: no input or output, no heap, `float` only. */

#include "brody/msg.h"

#define BRODY_SENSES_HIST 16   /* samples of pressure kept for each foot: more than the window of the fall rule */

typedef struct {
    brody_senses_status st;

    int started;
    uint64_t last_now_us;
    uint32_t feet_seq;
    uint64_t feet_time_us;
    int have_zero_time;

    uint8_t zero_ok[BRODY_LEG_COUNT];
    float zero_kpa[BRODY_LEG_COUNT];
    float raw_kpa[BRODY_LEG_COUNT];
    float air_s[BRODY_LEG_COUNT];         /* how long the core has said that the foot is in the air, in one piece */
    float refused_s[BRODY_LEG_COUNT];     /* how long a reading far above the zero has been kept out of it */
    uint8_t touch_p[BRODY_LEG_COUNT];     /* the touch of the pressure alone */
    float suspect_s[BRODY_LEG_COUNT];
    float p_hist[BRODY_LEG_COUNT][BRODY_SENSES_HIST];   /* the last pressures over the zero, one for each sample of the feet */
    uint8_t hist_pos, hist_n;
    float fall_s[BRODY_LEG_COUNT];        /* how long the pressure has fallen steadily while the servos carry */
    uint8_t seen_swing[BRODY_LEG_COUNT];  /* not trusted: a swing has passed since */
    float retrust_s[BRODY_LEG_COUNT];
} brody_senses;

typedef struct {
    unsigned air_mask;                    /* bit `leg`: the core says the foot is in the air (or carries nothing) */
    int stance_expected;                  /* the core stands or walks: the feet that are not in the air should carry */
    uint8_t contact[BRODY_LEG_COUNT];     /* the servos of the leg say that it carries load */
    float foot_xy_mm[BRODY_LEG_COUNT][2]; /* places of the feet in the body frame */
} brody_senses_in;

void brody_senses_init(brody_senses *s);
/* One look at the senses. `reading` is the answer of the machine's `sense`, or null if it has none. Call it
 * whenever the body runs: a sample is taken into account once (by its counter), time is the `now_us` given. */
void brody_senses_run(brody_senses *s, const brody_sense *reading, uint64_t now_us, const brody_senses_in *in);
const brody_senses_status *brody_senses_status_get(const brody_senses *s);

#endif
