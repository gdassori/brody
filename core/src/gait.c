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

enum { ST_STANCE = 0, ST_SWING = 1, ST_LANDING = 2 };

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
    return hypotf(g->p[leg][0] - nx, g->p[leg][1] - ny) > NEUTRAL_TOL_MM || g->p[leg][2] != 0.0f;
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
        feet[leg].z = g->p[leg][2];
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

/* The height of a foot in a swing of progress u: the bell sin^2, up to the lift and down again. */
static float lift_of(float u)
{
    float sn = sinf(PI_F * u);
    return BRODY_FOOT_LIFT_MM * sn * sn;
}

void brody_gait_quick_stop(brody_gait *g)
{
    g->applied = g->ahead = (brody_twist){ 0.0f, 0.0f, 0.0f };
    g->walking = g->returning = 0;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        if (g->leg_state[leg] == ST_SWING) {
            g->leg_state[leg] = ST_LANDING;
            g->leg_t[leg] = 0.0f;
            g->leg_z0[leg] = g->p[leg][2];
        }
    }
}

int brody_gait_land(brody_gait *g, float dt, brody_vec3 feet[BRODY_LEG_COUNT])
{
    int coming = 0;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        if (g->leg_state[leg] != ST_LANDING)
            continue;
        g->leg_t[leg] += dt;
        float u = g->leg_t[leg] / BRODY_GAIT_QUICK_STOP_TIME_S;
        if (u >= 1.0f) {
            g->p[leg][2] = 0.0f;
            g->leg_state[leg] = ST_STANCE;
        } else {
            g->p[leg][2] = g->leg_z0[leg] * (1.0f - ease(u, RAMP_Z));
            coming = 1;
        }
    }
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

/* How near the fastest joint of a foot in the air came, in this period, to the planned fraction of the servo's
 * speed (1 = at it), seen on the feet before (`o`) and after (`n`) with the body at the standing height. */
static float swing_speed_ratio(const brody_gait *o, const brody_gait *n, float dt)
{
    const float limit = 0.995f * BRODY_POSTURE_JOINT_SPEED_FRACTION * BRODY_SERVO_MAX_SPEED_RAD_S * dt;
    float worst = 0.0f;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        if (o->leg_state[leg] != ST_SWING && n->leg_state[leg] != ST_SWING)
            continue;
        brody_vec3 fo = { o->p[leg][0], o->p[leg][1], o->p[leg][2] - BRODY_FEMUR_AXIS_HEIGHT_MM };
        brody_vec3 fn = { n->p[leg][0], n->p[leg][1], n->p[leg][2] - BRODY_FEMUR_AXIS_HEIGHT_MM };
        float qo[3], qn[3];
        brody_kin_status so = brody_leg_ik(leg, &fo, qo), sn = brody_leg_ik(leg, &fn, qn);
        if ((so != BRODY_KIN_OK && so < BRODY_KIN_COXA_LIMIT) || (sn != BRODY_KIN_OK && sn < BRODY_KIN_COXA_LIMIT))
            continue;   /* out of reach: the posture refuses it before the joints would move */
        for (int j = 0; j < 3; j++)
            worst = fmaxf(worst, fabsf(qn[j] - qo[j]) / limit);
    }
    return worst;
}

/* One control period of `dt` seconds with the swing clock running at `rate` (0 to 1) of the time: the twist
 * ramps and the body moves in the whole of `dt`; the cycle clock and the profiles of the feet in the air
 * (the same path, only slower) advance by rate * dt. */
static void advance(brody_gait *g, float dt, float rate, const brody_twist *planp)
{
    const brody_gait_kind kind = g->kind;
    const brody_twist plan = *planp;
    const float sdt = rate * dt;
    ramp(kind, &g->applied, &plan, dt, 1.0f);
    ramp(kind, &g->ahead, &plan, dt, AHEAD_GAIN);   /* the feet in the air plan for this, not for the raw command */

    /* the cycle clock, and the legs that lift in this period */
    const float T = brody_gait_swing_s(kind) * g->tscale, cycle = brody_gait_cycle_s(kind) * g->tscale;
    int wrapped = 0;
    if (g->walking || g->returning) {
        float old = g->phase_fresh ? -1.0f : g->phase;
        float nw = (g->phase_fresh ? 0.0f : g->phase) + sdt / cycle;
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
        }
    }

    /* the feet in the air: a step of the profile, towards the place where the stance will be centred */
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        if (g->leg_state[leg] != ST_SWING)
            continue;
        float t0 = g->leg_t[leg], t1 = t0 + sdt;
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
        if (last) {
            g->p[leg][0] = lx;
            g->p[leg][1] = ly;
            g->p[leg][2] = 0.0f;
            g->leg_state[leg] = ST_STANCE;
            g->leg_t[leg] = 0.0f;
        } else {
            float s0 = ease(t0 / T, RAMP), s1 = ease(t1 / T, RAMP);
            float f = (s1 - s0) / (1.0f - s0);
            g->p[leg][0] += f * (lx - g->p[leg][0]);
            g->p[leg][1] += f * (ly - g->p[leg][1]);
            g->p[leg][2] = lift_of(t1 / T);
            g->leg_t[leg] = t1;
        }
    }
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
        swinging |= g->leg_state[leg] == ST_SWING;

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

    /* The swings are paced so that no joint passes its planned speed: the step is tried at the full rate of the
     * swing clock and, if a joint of a foot in the air would go too fast, again at a rate low enough for it. */
    brody_gait trial;
    float rate = 1.0f;
    for (int attempt = 0;; attempt++) {
        trial = *g;
        advance(&trial, dt, rate, &plan);
        float ratio = swing_speed_ratio(g, &trial, dt);
        if (ratio <= 1.0f || rate == 0.0f)
            break;
        rate = attempt < 7 ? rate * fminf(0.95f, 0.98f / ratio) : 0.0f;
    }
    *g = trial;
    write_feet(g, feet);
    return 0;
}
