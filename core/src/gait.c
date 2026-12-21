#include <math.h>
#include <string.h>

#include "brody/gait.h"
#include "brody/posture.h"

#define PI_F 3.14159265f
#define AHEAD_GAIN 3.0f        /* the planned twist follows the command this much faster than the body does */
#define RAMP 0.10f             /* of a swing, the speed of the foot rises (and falls) on a cosine ramp this long */
#define RAMP_Z 0.1f            /* the same for the quick landing */
#define FREEZE_U 0.7f          /* from this progress of a swing on, the place of landing no longer changes */
#define NEUTRAL_TOL_MM 0.05f   /* a foot this near its neutral place is there (and is put there exactly) */

#define TOUCH_MASK_S BRODY_FEET_ZERO_DELAY_S   /* the touch of a foot that has just left the floor is not the floor's: it is used after the zero of the sensor is taken again */
#define BACK_TIME_FACTOR 1.2f  /* the way back of a foot that found nothing takes this many swings' time */
#define BACK_UP 0.35f          /* of it the foot rises, then (to 0.75) it goes over, then it comes down */
#define BACK_DOWN 0.75f

enum { ST_STANCE = 0, ST_SWING = 1, ST_LANDING = 2, ST_FEEL = 3, ST_BACK = 4 };

float brody_gait_cycle_s(brody_gait_kind kind)
{
    return kind == BRODY_GAIT_WAVE ? BRODY_GAIT_WAVE_CYCLE_S : BRODY_GAIT_TETRAPOD_CYCLE_S;
}

float brody_gait_swing_s(brody_gait_kind kind)
{
    return brody_gait_cycle_s(kind) *
           (kind == BRODY_GAIT_WAVE ? BRODY_GAIT_WAVE_SWING_FRACTION : BRODY_GAIT_TETRAPOD_SWING_FRACTION);
}

/* Time a foot stays on the floor between two swings. */
static float stance_s(brody_gait_kind kind)
{
    return brody_gait_cycle_s(kind) - brody_gait_swing_s(kind);
}

/* Cycle phase at which leg `leg` lifts. Tetrapod: bus A at 0, bus B at one half. Wave, by leg index
 * (L1 R1 L2 R2 L3 R3 L4 R4): each side from the rear to the front a quarter of the cycle apart, the right
 * side half a cycle after the left, so that at every instant one leg of each side swings or none does. */
static float slot(brody_gait_kind kind, int leg)
{
    static const float wave[BRODY_LEG_COUNT] = { 0.75f, 0.25f, 0.5f, 0.0f, 0.25f, 0.75f, 0.0f, 0.5f };
    if (kind == BRODY_GAIT_WAVE)
        return wave[leg];
    return brody_legs[leg].bus == BRODY_BUS_A ? 0.0f : 0.5f;
}

static void neutral(int leg, float *x, float *y)
{
    brody_vec3 n = brody_foot_place(leg, BRODY_FOOT_REACH_MM);
    *x = n.x;
    *y = n.y;
}

static int twist_is_zero(const brody_twist *t)
{
    return t->vx_mm_s == 0.0f && t->vy_mm_s == 0.0f && t->wz_rad_s == 0.0f;
}

/* The limits on how fast the twist may change: the parameters, and no faster than the fastest foot goes
 * from rest to its top speed in one cycle (so that the legs that wait for their turn do not fall far
 * behind their neutral places while the body speeds up). */
static void accel_limits(brody_gait_kind kind, float *lin, float *ang)
{
    float vf = BRODY_STEP_LENGTH_MM / stance_s(kind), rmax = 0.0f;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        float nx, ny;
        neutral(leg, &nx, &ny);
        rmax = fmaxf(rmax, hypotf(nx, ny));
    }
    *lin = fminf(BRODY_GAIT_ACCEL_LIN_MM_S2, vf / brody_gait_cycle_s(kind));
    *ang = fminf(BRODY_GAIT_ACCEL_ANG_RAD_S2, vf / rmax / brody_gait_cycle_s(kind));
}

brody_twist brody_gait_limit(brody_gait_kind kind, const brody_twist *cmd)
{
    brody_twist t = { 0.0f, 0.0f, 0.0f };
    if (!cmd || !isfinite(cmd->vx_mm_s) || !isfinite(cmd->vy_mm_s) || !isfinite(cmd->wz_rad_s))
        return t;
    t.vx_mm_s = fmaxf(-BRODY_GAIT_MAX_VX_MM_S, fminf(BRODY_GAIT_MAX_VX_MM_S, cmd->vx_mm_s));
    t.vy_mm_s = fmaxf(-BRODY_GAIT_MAX_VY_MM_S, fminf(BRODY_GAIT_MAX_VY_MM_S, cmd->vy_mm_s));
    t.wz_rad_s = fmaxf(-BRODY_GAIT_MAX_WZ_RAD_S, fminf(BRODY_GAIT_MAX_WZ_RAD_S, cmd->wz_rad_s));
    /* the fastest foot, at its neutral place, may move one step length in a stance */
    float vmax = BRODY_STEP_LENGTH_MM / stance_s(kind), vf = 0.0f;
    float vr = 0.0f;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        float nx, ny;
        neutral(leg, &nx, &ny);
        float fx = t.vx_mm_s - t.wz_rad_s * ny, fy = t.vy_mm_s + t.wz_rad_s * nx;
        vf = fmaxf(vf, hypotf(fx, fy));
        /* the part along the leg (the part that the femur and the tibia have to follow) */
        float side = brody_legs[leg].mount_y_mm > 0.0f ? 1.0f : -1.0f;
        vr = fmaxf(vr, fabsf(fx * sinf(brody_legs[leg].mount_angle_rad) + fy * side * cosf(brody_legs[leg].mount_angle_rad)));
    }
    float k = 1.0f;
    if (vf > vmax)
        k = vmax / vf;
    if (vr * k > BRODY_GAIT_MAX_RADIAL_MM_S)
        k = BRODY_GAIT_MAX_RADIAL_MM_S / vr;
    if (k < 1.0f) {
        t.vx_mm_s *= k;
        t.vy_mm_s *= k;
        t.wz_rad_s *= k;
    }
    return t;
}

/* The motion of a body with the constant twist `t` over `tau` seconds: the displacement of its origin
 * and the cosine and sine of its turn, in the frame it had at the start. Exact (an arc). */
static void motion(const brody_twist *t, float tau, float *dx, float *dy, float *c, float *s)
{
    float th = t->wz_rad_s * tau;
    *c = cosf(th);
    *s = sinf(th);
    if (fabsf(t->wz_rad_s) < 1e-6f) {
        *dx = t->vx_mm_s * tau;
        *dy = t->vy_mm_s * tau;
        return;
    }
    float sh = sinf(0.5f * th);
    float a = *s / t->wz_rad_s;               /* integral of cos */
    float b = 2.0f * sh * sh / t->wz_rad_s;   /* integral of sin: (1 - cos) / w */
    *dx = t->vx_mm_s * a - t->vy_mm_s * b;
    *dy = t->vx_mm_s * b + t->vy_mm_s * a;
}

void brody_gait_init(brody_gait *g)
{
    brody_gait_kind kind = g->kind == BRODY_GAIT_WAVE ? BRODY_GAIT_WAVE : BRODY_GAIT_TETRAPOD;
    memset(g, 0, sizeof *g);
    g->kind = kind;
    g->tscale = 1.0f;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        neutral(leg, &g->p[leg][0], &g->p[leg][1]);
        g->p[leg][2] = 0.0f;
    }
}

static int off_neutral(const brody_gait *g, int leg)
{
    float nx, ny;
    neutral(leg, &nx, &ny);
    return hypotf(g->p[leg][0] - nx, g->p[leg][1] - ny) > NEUTRAL_TOL_MM;   /* the depth of the stance is what the foot found */
}

int brody_gait_at_neutral(const brody_gait *g)
{
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++)
        if (g->leg_state[leg] != ST_STANCE || off_neutral(g, leg))
            return 0;
    return 1;
}

int brody_gait_busy(const brody_gait *g)
{
    if (g->walking || g->returning || !twist_is_zero(&g->applied))
        return 1;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++)
        if (g->leg_state[leg] != ST_STANCE)
            return 1;
    return 0;
}

unsigned brody_gait_feet_down(const brody_gait *g)
{
    unsigned m = 0;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++)
        if (g->leg_state[leg] == ST_STANCE)
            m |= 1u << leg;
    return m;
}

static void write_feet(const brody_gait *g, brody_vec3 feet[BRODY_LEG_COUNT])
{
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        feet[leg].x = g->p[leg][0];
        feet[leg].y = g->p[leg][1];
        feet[leg].z = g->p[leg][2] - g->hoff;
    }
}

/* A rise from 0 to 1 over u = 0 to 1 that starts and ends at rest: the speed climbs on a cosine ramp over
 * the first `ramp` of the time, stays level, and falls on a ramp at the end, so its peak is only
 * 1 / (1 - ramp) times the mean (ramp = 0.5 is a plain cosine ease). */
static float ease(float u, float ramp)
{
    if (u <= 0.0f)
        return 0.0f;
    if (u >= 1.0f)
        return 1.0f;
    if (u > 0.5f)
        return 1.0f - ease(1.0f - u, ramp);
    const float k = 1.0f / (1.0f - ramp);
    if (u < ramp)
        return k * (0.5f * u - ramp * sinf(PI_F * u / ramp) / (2.0f * PI_F));
    return k * (0.5f * ramp + (u - ramp));
}

static int feel_active(const brody_gait *g)
{
    return BRODY_REFLEX_TOUCHDOWN && g->feel_on;
}

static int touched(const brody_gait *g, int leg)
{
    return g->touch[leg] && g->air_t[leg] >= TOUCH_MASK_S;
}

/* How fast a foot goes down while it feels: slower when its touch is the load of its servos. */
static float feel_speed(const brody_gait *g, int leg)
{
    return BRODY_REFLEX_FEEL_SPEED_MM_S * (g->trusted[leg] ? 1.0f : BRODY_REFLEX_UNTRUSTED_SPEED);
}

static void raise_alarm(brody_gait *g, int kind, int leg)
{
    if (g->alarm == BRODY_GAIT_ALARM_NONE) {
        g->alarm = kind;
        g->alarm_leg = leg;
    }
}

/* The foot is on something and its command is at the height z: the stance begins there, the touch gap lower (the foot is about
 * that far above the floor when its touch turns on); or at the mean depth of the feet that carry, if it is that near. */
static void found(brody_gait *g, int leg, float z)
{
    float zf = z - BRODY_REFLEX_TOUCH_GAP_MM, sum = 0.0f;
    int n = 0;
    for (int k = 0; k < BRODY_LEG_COUNT; k++) {
        if (k != leg && g->leg_state[k] == ST_STANCE) {
            sum += g->p[k][2];
            n++;
        }
    }
    if (n >= 2 && fabsf(zf - sum / (float)n) <= BRODY_REFLEX_DEPTH_DEAD_MM)
        zf = sum / (float)n;   /* no more than the noise of the touch from the others */
    g->p[leg][2] = zf;
    g->seek_t[leg] = 0.0f;
    g->seek_depth[leg] = 0.0f;
    g->leg_state[leg] = ST_STANCE;
    g->leg_t[leg] = 0.0f;
    g->retries[leg] = 0;
    g->lift_extra[leg] = 0.0f;
}

void brody_gait_feel(brody_gait *g, int on, const uint8_t touch[BRODY_LEG_COUNT], const uint8_t trusted[BRODY_LEG_COUNT])
{
    g->feel_on = on && touch && trusted;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        g->touch[leg] = g->feel_on && touch[leg] ? 1 : 0;
        g->trusted[leg] = g->feel_on && trusted[leg] ? 1 : 0;
    }
}

int brody_gait_alarm(brody_gait *g, int *leg)
{
    int kind = g->alarm;
    if (leg)
        *leg = kind ? g->alarm_leg : -1;
    g->alarm = BRODY_GAIT_ALARM_NONE;
    return kind;
}

void brody_gait_quick_stop(brody_gait *g)
{
    g->stopping = 1;
    g->applied = g->ahead = (brody_twist){ 0.0f, 0.0f, 0.0f };
    g->walking = g->returning = 0;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        if (g->leg_state[leg] == ST_SWING) {
            g->leg_state[leg] = ST_LANDING;
            g->leg_t[leg] = 0.0f;
            g->leg_z0[leg] = g->p[leg][2];
            g->retries[leg] = 0;
            g->lift_extra[leg] = 0.0f;
        }
    }
}

/* The body takes the mean depth of the feet that carry, with the time of the parameter. */
static void track_height(brody_gait *g, float dt)
{
    float sum = 0.0f;
    int n = 0;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        if (g->leg_state[leg] == ST_STANCE) {
            sum += g->p[leg][2];
            n++;
        }
    }
    if (n > 0 && dt > 0.0f)
        g->hoff += (sum / (float)n - g->hoff) * (1.0f - expf(-dt / BRODY_REFLEX_HEIGHT_TIME_S));
}

/* A foot that goes down by feel, goes back to ground it knows, or lands straight down. */
int brody_gait_land(brody_gait *g, float dt, brody_vec3 feet[BRODY_LEG_COUNT])
{
    int coming = 0, open = 0;
    const int fe = feel_active(g);
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        const int st = g->leg_state[leg];
        if (st == ST_STANCE) {
            if (fe && g->trusted[leg] && !g->touch[leg]) {
                g->seek_t[leg] += dt;
                if (g->seek_t[leg] >= BRODY_REFLEX_SEEK_AFTER_S && g->seek_depth[leg] < BRODY_REFLEX_SEEK_MAX_MM) {
                    float d = BRODY_REFLEX_SEEK_SPEED_MM_S * dt;
                    g->p[leg][2] -= d;
                    g->seek_depth[leg] += d;
                }
            } else {
                g->seek_t[leg] = 0.0f;
            }
            continue;
        }
        if (st == ST_SWING)
            continue;
        const float z0 = g->home[leg][2], v = feel_speed(g, leg);
        g->air_t[leg] += dt;
        if (st == ST_LANDING) {
            if (fe && touched(g, leg)) {
                found(g, leg, g->p[leg][2]);
                continue;
            }
            g->leg_t[leg] += dt;
            float u = g->leg_t[leg] / BRODY_GAIT_QUICK_STOP_TIME_S;
            if (u >= 1.0f) {
                g->p[leg][2] = z0;
                g->leg_state[leg] = ST_STANCE;
            } else {
                g->p[leg][2] = z0 + (g->leg_z0[leg] - z0) * (1.0f - ease(u, RAMP_Z));
                coming = 1;
            }
        } else if (st == ST_FEEL) {
            if (!fe) {   /* the feet are not felt: the foot goes to the depth where the gait expects the floor and stands */
                float d = z0 - g->p[leg][2];
                if (fabsf(d) <= v * dt) {
                    g->p[leg][2] = z0;
                    g->leg_state[leg] = ST_STANCE;
                } else {
                    g->p[leg][2] += d > 0.0f ? v * dt : -v * dt;
                }
            } else if (touched(g, leg)) {
                found(g, leg, g->p[leg][2]);
            } else {
                g->p[leg][2] -= v * dt;
                if (g->p[leg][2] < z0 - BRODY_REFLEX_FEEL_BELOW_MM) {
                    raise_alarm(g, BRODY_GAIT_ALARM_NO_FLOOR, leg);
                    g->back_from[leg][0] = g->p[leg][0];
                    g->back_from[leg][1] = g->p[leg][1];
                    g->back_from[leg][2] = g->p[leg][2];
                    g->leg_state[leg] = ST_BACK;
                    g->leg_t[leg] = 0.0f;
                }
            }
            if (g->stopping && g->leg_state[leg] == ST_FEEL)
                coming = 1;
        } else {   /* ST_BACK: up, over to where the swing began, down onto ground that is known */
            g->leg_t[leg] += dt;
            float u = g->leg_t[leg] / (BACK_TIME_FACTOR * brody_gait_swing_s(g->kind));
            const float *a = g->back_from[leg], *h = g->home[leg];
            float top = h[2] + BRODY_FOOT_LIFT_MM;
            if (u >= 1.0f) {
                g->p[leg][0] = h[0];
                g->p[leg][1] = h[1];
                g->p[leg][2] = h[2];
                g->leg_state[leg] = ST_STANCE;
                g->leg_t[leg] = 0.0f;
            } else {
                float w = u < BACK_UP ? 0.0f : (u < BACK_DOWN ? ease((u - BACK_UP) / (BACK_DOWN - BACK_UP), 0.5f) : 1.0f);
                g->p[leg][0] = a[0] + (h[0] - a[0]) * w;
                g->p[leg][1] = a[1] + (h[1] - a[1]) * w;
                if (u < BACK_UP)
                    g->p[leg][2] = a[2] + (top - a[2]) * ease(u / BACK_UP, 0.5f);
                else if (u < BACK_DOWN)
                    g->p[leg][2] = top;
                else
                    g->p[leg][2] = top + (h[2] - top) * ease((u - BACK_DOWN) / (1.0f - BACK_DOWN), 0.5f);
                coming = 1;
            }
        }
        if (g->leg_state[leg] != ST_STANCE)
            open = 1;
    }
    if (!open)
        g->stopping = 0;
    track_height(g, dt);
    write_feet(g, feet);
    return coming;
}

/* Move the applied twist towards `target`, in a straight line in the space of the three components, so
 * that none changes faster than its limit. */
static void ramp(brody_gait_kind kind, brody_twist *a, const brody_twist *target, float dt, float gain)
{
    float al, aa;
    accel_limits(kind, &al, &aa);
    al *= gain;
    aa *= gain;
    float dvx = target->vx_mm_s - a->vx_mm_s, dvy = target->vy_mm_s - a->vy_mm_s;
    float dw = target->wz_rad_s - a->wz_rad_s;
    float r = fmaxf(fmaxf(fabsf(dvx) / (al * dt), fabsf(dvy) / (al * dt)), fabsf(dw) / (aa * dt));
    if (r <= 1.0f) {
        *a = *target;
    } else {
        a->vx_mm_s += dvx / r;
        a->vy_mm_s += dvy / r;
        a->wz_rad_s += dw / r;
    }
}

/* The twist that, held for `tau` seconds, moves the body as the real one will if it goes on from `a`
 * towards `plan` at the limits of the ramp: its mean over those seconds. */
static brody_twist mean_twist(brody_gait_kind kind, const brody_twist *a, const brody_twist *plan, float tau)
{
    float al, aa;
    accel_limits(kind, &al, &aa);
    float dvx = plan->vx_mm_s - a->vx_mm_s, dvy = plan->vy_mm_s - a->vy_mm_s, dw = plan->wz_rad_s - a->wz_rad_s;
    float tr = fmaxf(fmaxf(fabsf(dvx) / al, fabsf(dvy) / al), fabsf(dw) / aa);   /* the time the ramp takes */
    brody_twist m = *plan;
    if (tr <= 0.0f || !(tau > 0.0f))
        return m;
    float k = tau <= tr ? -1.0f + 0.5f * tau / tr : -0.5f * tr / tau;   /* mean = plan + k (plan - a), see below */
    /* tau <= tr: mean = a + (plan - a) tau / (2 tr) = plan + (plan - a)(tau / (2 tr) - 1);
     * tau > tr:  mean = plan - (plan - a) tr / (2 tau) */
    m.vx_mm_s += k * dvx;
    m.vy_mm_s += k * dvy;
    m.wz_rad_s += k * dw;
    return m;
}

int brody_gait_step(brody_gait *g, float dt, const brody_twist *cmd_in, brody_vec3 feet[BRODY_LEG_COUNT])
{
    if (!(dt > 0.0f) || !isfinite(dt))
        dt = 0.0f;
    if (dt == 0.0f || brody_gait_land(g, dt, feet)) {   /* a quick landing is not finished: nothing else moves */
        write_feet(g, feet);
        return 0;
    }
    const brody_gait_kind kind = g->kind;
    brody_twist cmd = brody_gait_limit(kind, cmd_in);
    int nz = !twist_is_zero(&cmd);

    int swinging = 0;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++)
        swinging |= g->leg_state[leg] == ST_SWING || g->leg_state[leg] == ST_FEEL;

    if (!g->walking && !g->returning && !swinging && twist_is_zero(&g->applied)) {
        if (brody_gait_at_neutral(g)) {
            for (int leg = 0; leg < BRODY_LEG_COUNT; leg++)
                neutral(leg, &g->p[leg][0], &g->p[leg][1]);   /* exactly, to the tolerance */
            if (nz) {
                g->walking = 1;
                g->phase_fresh = 1;
                g->tscale = 1.0f;
            } else {
                write_feet(g, feet);
                return 1;
            }
        } else {
            g->returning = 1;   /* the feet are not at their places: step them back on the spot first */
            g->phase_fresh = 1;
            /* a foot that is farther than half a step length from home takes a longer time to go back, so that
             * its joints go no faster than in a walk */
            const float ref = 0.5f * BRODY_STEP_LENGTH_MM;
            float far = ref;
            for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
                float nx, ny;
                neutral(leg, &nx, &ny);
                far = fmaxf(far, hypotf(g->p[leg][0] - nx, g->p[leg][1] - ny));
            }
            g->tscale = far / ref;
        }
    }
    if (g->walking && !nz)
        g->walking = 0;   /* wind down: the steps that are begun finish, the body slows, then the return */
    const brody_twist plan = g->walking ? cmd : (brody_twist){ 0.0f, 0.0f, 0.0f };
    ramp(kind, &g->applied, &plan, dt, 1.0f);
    ramp(kind, &g->ahead, &plan, dt, AHEAD_GAIN);   /* the feet in the air plan for this, not for the raw command */

    /* the cycle clock, and the legs that lift in this period */
    const float T = brody_gait_swing_s(kind) * g->tscale, cycle = brody_gait_cycle_s(kind) * g->tscale;
    int wrapped = 0;
    if (g->walking || g->returning) {
        float old = g->phase_fresh ? -1.0f : g->phase;
        float nw = (g->phase_fresh ? 0.0f : g->phase) + dt / cycle;
        g->phase_fresh = 0;
        if (nw >= 1.0f) {
            nw -= 1.0f;
            wrapped = 1;
        }
        for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
            float s = slot(kind, leg);
            int crossed = wrapped ? (s > old || s <= nw) : (s > old && s <= nw);
            if (g->returning && wrapped && s <= nw)
                crossed = 0;   /* the cycle of the return ends at the clock's turn */
            if (g->leg_state[leg] == ST_STANCE && crossed && (g->walking || off_neutral(g, leg))) {
                g->leg_state[leg] = ST_SWING;
                g->leg_t[leg] = 0.0f;
                g->tgt_set[leg] = 0;
                g->air_t[leg] = 0.0f;
                g->seek_t[leg] = g->seek_depth[leg] = 0.0f;
                g->retries[leg] = 0;
                g->lift_extra[leg] = 0.0f;
                g->stopping = 0;
                g->home[leg][0] = g->p[leg][0];
                g->home[leg][1] = g->p[leg][1];
                g->home[leg][2] = g->p[leg][2];
            }
        }
        g->phase = nw;
        if (g->returning && wrapped)
            g->returning = 0;
    }

    /* the body moves: every foot moves in the frame of the body as a point of the floor does */
    {
        float dx, dy, c, s;
        motion(&g->applied, dt, &dx, &dy, &c, &s);
        for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
            float x = g->p[leg][0] - dx, y = g->p[leg][1] - dy;
            g->p[leg][0] = c * x + s * y;
            g->p[leg][1] = -s * x + c * y;
            x = g->tgt[leg][0] - dx;
            y = g->tgt[leg][1] - dy;
            g->tgt[leg][0] = c * x + s * y;
            g->tgt[leg][1] = -s * x + c * y;
            x = g->home[leg][0] - dx;
            y = g->home[leg][1] - dy;
            g->home[leg][0] = c * x + s * y;
            g->home[leg][1] = -s * x + c * y;
        }
    }

    /* the feet in the air: a step of the profile, towards the place where the stance will be centred */
    const int fe = feel_active(g);
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        if (g->leg_state[leg] != ST_SWING)
            continue;
        float t0 = g->leg_t[leg], t1 = t0 + dt;
        const float z0 = g->home[leg][2], zc = g->p[leg][2], v = feel_speed(g, leg);
        g->air_t[leg] += dt;
        if (fe && touched(g, leg)) {
            float up = zc - z0;
            if (t0 > 0.5f * T && up <= BRODY_REFLEX_FEEL_ABOVE_MM) {   /* going down, within reach: the floor */
                found(g, leg, zc);
                continue;
            }
            if (g->trusted[leg]) {   /* rising, or higher than the floor can be: something is in the way */
                if (g->retries[leg] >= BRODY_REFLEX_RETRY_MAX) {
                    raise_alarm(g, BRODY_GAIT_ALARM_OBSTACLE, leg);
                } else {
                    g->retries[leg]++;
                    g->lift_extra[leg] += BRODY_REFLEX_RETRY_LIFT_MM;
                    g->air_t[leg] = 0.0f;
                }
            }
        }
        const float lift = BRODY_FOOT_LIFT_MM + g->lift_extra[leg];
        if (g->lift_extra[leg] > 0.0f && t0 < 0.5f * T) {   /* a try: straight up to the higher step, then on */
            float sn = sinf(PI_F * t0 / T);
            float zt = z0 + lift * sn * sn;
            if (zc < zt - 0.5f) {
                g->p[leg][2] = fminf(zt, zc + lift * PI_F / T * dt);
                continue;
            }
        }
        int last = t1 >= T - 1e-6f;
        float rem = last ? 0.0f : T - t1;
        float tau = rem + 0.5f * stance_s(kind);
        if (!g->tgt_set[leg] || t1 < FREEZE_U * T) {
            float dx, dy, c, s, nx, ny;
            brody_twist mean = mean_twist(kind, &g->applied, &g->ahead, tau);
            motion(&mean, tau, &dx, &dy, &c, &s);
            neutral(leg, &nx, &ny);
            g->tgt[leg][0] = dx + c * nx - s * ny;
            g->tgt[leg][1] = dy + s * nx + c * ny;
            g->tgt_set[leg] = 1;
        }
        float lx = g->tgt[leg][0], ly = g->tgt[leg][1];
        /* with the feet felt, the movement over the floor is done earlier and the end of the swing is only down */
        const float Txy = fe ? BRODY_REFLEX_FEEL_XY_END * T : T;
        if (t1 >= Txy - 1e-6f) {
            g->p[leg][0] = lx;
            g->p[leg][1] = ly;
        } else {
            float s0 = ease(t0 / Txy, RAMP), s1 = ease(t1 / Txy, RAMP);
            float f = (s1 - s0) / (1.0f - s0);
            g->p[leg][0] += f * (lx - g->p[leg][0]);
            g->p[leg][1] += f * (ly - g->p[leg][1]);
        }
        float zb = z0, sn = sinf(PI_F * fminf(t1 / T, 1.0f));
        zb += lift * sn * sn;
        if (fe && t1 > 0.5f * T && zb - z0 <= BRODY_REFLEX_FEEL_ABOVE_MM)
            zb = fmaxf(zb, zc - v * dt);   /* the last part goes down no faster than the feel speed */
        if (last) {
            if (fe) {
                g->p[leg][2] = fmaxf(zb, zc - v * dt);
                g->leg_state[leg] = ST_FEEL;
                g->leg_t[leg] = 0.0f;
            } else {
                g->p[leg][2] = z0;
                g->leg_state[leg] = ST_STANCE;
                g->leg_t[leg] = 0.0f;
                g->retries[leg] = 0;
                g->lift_extra[leg] = 0.0f;
            }
        } else {
            g->p[leg][2] = zb;
            g->leg_t[leg] = t1;
        }
    }
    write_feet(g, feet);
    return 0;
}
