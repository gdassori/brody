#include "brody/senses.h"

#include <math.h>
#include <string.h>

#define MAX_DT_S 0.1f
#define NO_AGE UINT32_MAX

/* The fall rule (finding F11): a foot that carries (core and servos) whose pressure, at every sample for FALL_TIME_S,
 * is under FALL_RATIO of what it was FALL_WINDOW_S before (and that was at least FALL_MIN_KPA) has a leak. A hose
 * that leaks falls to 0.82 of itself in 0.1 s (time constant 0.5 s) and goes on falling; a shift of the weight
 * between feet is a step that is over in 0.05 s, so it is under the ratio for the window only, less than
 * FALL_TIME_S; a slow change of the load stays near 1. Choices of this task, not of the parameter file. */
#define FALL_WINDOW_S 0.1f
#define FALL_RATIO 0.9f
#define FALL_TIME_S 0.2f
#define FALL_MIN_KPA 3.0f

void brody_senses_init(brody_senses *s)
{
    memset(s, 0, sizeof *s);
    s->st.feet_age_us = NO_AGE;
    s->st.imu_age_us = NO_AGE;
}

const brody_senses_status *brody_senses_status_get(const brody_senses *s)
{
    return &s->st;
}

static uint32_t age_us(uint64_t now, uint64_t then)
{
    uint64_t a = now > then ? now - then : 0;
    return a >= NO_AGE ? NO_AGE - 1u : (uint32_t)a;
}

/* A new sample of the feet: the zeros, the touch of the pressure alone, the end of the scale. */
static void take_sample(brody_senses *s, const brody_sense *r, float sample_dt, const brody_senses_in *in)
{
    const float full = BRODY_FEET_RANGE_KPA * BRODY_FEET_COUNTS_PER_KPA - 0.5f;
    int i;
    for (i = 0; i < BRODY_LEG_COUNT; i++) {
        float raw = (float)r->foot_counts[i] / BRODY_FEET_COUNTS_PER_KPA;
        int air = (int)((in->air_mask >> i) & 1u) && s->air_s[i] >= BRODY_FEET_ZERO_DELAY_S;
        s->raw_kpa[i] = raw;
        s->st.saturated[i] = (uint8_t)((float)r->foot_counts[i] >= full);
        if (air) {
            if (!s->zero_ok[i]) {
                s->zero_kpa[i] = raw;
                s->zero_ok[i] = 1;
            } else if (raw - s->zero_kpa[i] < BRODY_FEET_TOUCH_ON_KPA) {
                float a = 1.0f - expf(-sample_dt / BRODY_FEET_ZERO_TAU_S);
                s->zero_kpa[i] += a * (raw - s->zero_kpa[i]);
                s->refused_s[i] = 0.0f;
            } else {
                s->refused_s[i] += sample_dt;
                if (s->refused_s[i] >= BRODY_FEET_ZERO_REFUSE_S) {   /* far above the zero for too long: the zero was wrong */
                    s->zero_kpa[i] = raw;
                    s->refused_s[i] = 0.0f;
                }
            }
        } else {
            s->refused_s[i] = 0.0f;
        }
        if (s->zero_ok[i]) {
            float p = raw - s->zero_kpa[i];
            s->st.pressure_kpa[i] = p;
            if (p >= BRODY_FEET_TOUCH_ON_KPA) {
                s->touch_p[i] = 1;
            } else if (p < BRODY_FEET_TOUCH_OFF_KPA) {
                s->touch_p[i] = 0;
            }
            if (s->st.saturated[i]) {
                s->touch_p[i] = 1;
            }
        } else {
            s->st.pressure_kpa[i] = 0.0f;
            s->touch_p[i] = 0;
        }
        s->p_hist[i][s->hist_pos] = s->st.pressure_kpa[i];
    }
    /* the pressure falls steadily while the foot carries: the sign of a leak */
    {
        int back = (int)(FALL_WINDOW_S * BRODY_FEET_SAMPLE_HZ + 0.5f);
        int old_pos = ((int)s->hist_pos + BRODY_SENSES_HIST - back) % BRODY_SENSES_HIST;
        for (i = 0; i < BRODY_LEG_COUNT; i++) {
            int carry = in->stance_expected && !((in->air_mask >> i) & 1u) && in->contact[i] && s->st.trusted[i] && s->zero_ok[i];
            float old = s->p_hist[i][old_pos];
            if (carry && (int)s->hist_n > back && old >= FALL_MIN_KPA && s->st.pressure_kpa[i] < FALL_RATIO * old) {
                s->fall_s[i] += sample_dt;
            } else {
                s->fall_s[i] = 0.0f;
            }
        }
    }
    s->hist_pos = (uint8_t)((s->hist_pos + 1u) % BRODY_SENSES_HIST);
    if (s->hist_n < BRODY_SENSES_HIST) {
        s->hist_n++;
    }
}

/* Trust: dt is the time since the last look. */
static void trust(brody_senses *s, float dt, const brody_senses_in *in)
{
    int i;
    for (i = 0; i < BRODY_LEG_COUNT; i++) {
        int air = (int)((in->air_mask >> i) & 1u);
        int carry = in->stance_expected && !air;
        if (!s->zero_ok[i]) {
            continue;
        }
        if (s->st.trusted[i]) {
            if (carry && in->contact[i] && s->fall_s[i] >= FALL_TIME_S) {   /* the pressure falls steadily: a leak */
                s->st.trusted[i] = 0;
                s->seen_swing[i] = 0;
                s->retrust_s[i] = 0.0f;
                s->fall_s[i] = 0.0f;
            } else if (carry && in->contact[i] && !s->touch_p[i]) {
                s->suspect_s[i] += dt;
                if (s->suspect_s[i] >= BRODY_FEET_DISTRUST_TIME_S) {
                    s->st.trusted[i] = 0;
                    s->seen_swing[i] = 0;
                    s->retrust_s[i] = 0.0f;
                }
            } else if (carry && s->touch_p[i]) {
                s->suspect_s[i] = 0.0f;   /* the pressure behaves */
            }
        } else {
            if (air && s->air_s[i] >= BRODY_FEET_ZERO_DELAY_S) {
                s->seen_swing[i] = 1;
                s->retrust_s[i] = 0.0f;
            } else if (s->seen_swing[i] && carry && s->touch_p[i]) {
                s->retrust_s[i] += dt;
                if (s->retrust_s[i] >= BRODY_FEET_RETRUST_TIME_S) {
                    s->st.trusted[i] = 1;
                    s->suspect_s[i] = 0.0f;
                }
            } else {
                s->retrust_s[i] = 0.0f;
            }
        }
    }
}

static void centre_of_pressure(brody_senses *s, const brody_senses_in *in)
{
    float w[BRODY_LEG_COUNT], sum = 0.0f, ref = 0.0f, sx = 0.0f, sy = 0.0f;
    int i, n_ref = 0;
    brody_senses_status *st = &s->st;
    /* a sensor that is not trusted counts as the mean of the feet that are felt to touch, when its servos say it carries */
    for (i = 0; i < BRODY_LEG_COUNT; i++) {
        if (s->zero_ok[i] && st->trusted[i] && s->touch_p[i] && st->pressure_kpa[i] > 0.0f) {
            ref += st->pressure_kpa[i];
            n_ref++;
        }
    }
    for (i = 0; i < BRODY_LEG_COUNT; i++) {
        w[i] = 0.0f;
        if (!s->zero_ok[i]) {
            continue;
        }
        if (st->trusted[i]) {
            w[i] = st->pressure_kpa[i] > 0.0f ? st->pressure_kpa[i] : 0.0f;
        } else if (in->contact[i] && n_ref > 0) {
            w[i] = ref / (float)n_ref;
        }
        sum += w[i];
        sx += w[i] * in->foot_xy_mm[i][0];
        sy += w[i] * in->foot_xy_mm[i][1];
    }
    if (sum > BRODY_FEET_COP_MIN_SUM_KPA) {
        st->cop_x_mm = sx / sum;
        st->cop_y_mm = sy / sum;
        st->cop_valid = 1;
    } else {
        st->cop_valid = 0;
    }
}

void brody_senses_run(brody_senses *s, const brody_sense *r, uint64_t now_us, const brody_senses_in *in)
{
    brody_senses_status *st = &s->st;
    float dt = s->started ? (float)(now_us - s->last_now_us) / 1.0e6f : 0.0f;
    int i;

    if (dt > MAX_DT_S) {
        dt = MAX_DT_S;
    }
    s->started = 1;
    s->last_now_us = now_us;
    if (r == NULL) {
        return;   /* no sensors: the status stays as it was made, all zero */
    }

    for (i = 0; i < BRODY_LEG_COUNT; i++) {
        s->air_s[i] = ((in->air_mask >> i) & 1u) ? s->air_s[i] + dt : 0.0f;
    }
    if (r->foot_seq != 0) {
        if (!(st->have & 1u)) {
            st->have |= 1u;
            for (i = 0; i < BRODY_LEG_COUNT; i++) {
                st->trusted[i] = 1;
            }
        }
        if (r->foot_seq != s->feet_seq) {
            float sdt = s->have_zero_time ? (float)(r->foot_time_us - s->feet_time_us) / 1.0e6f : 1.0f / BRODY_FEET_SAMPLE_HZ;
            if (sdt > MAX_DT_S) {
                sdt = MAX_DT_S;
            }
            take_sample(s, r, sdt, in);
            s->feet_seq = r->foot_seq;
            s->feet_time_us = r->foot_time_us;
            s->have_zero_time = 1;
        }
        st->feet_age_us = age_us(now_us, r->foot_time_us);
        trust(s, dt, in);
        for (i = 0; i < BRODY_LEG_COUNT; i++) {
            st->zeroed[i] = s->zero_ok[i];
            st->touch[i] = (uint8_t)((st->trusted[i] && s->zero_ok[i]) ? s->touch_p[i] : in->contact[i]);
        }
        centre_of_pressure(s, in);
    }
    if (r->imu_seq != 0) {
        st->have |= 2u;
        st->roll_rad = r->roll_rad;
        st->pitch_rad = r->pitch_rad;
        st->imu_age_us = age_us(now_us, r->imu_time_us);
    }
}
