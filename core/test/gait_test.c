#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "brody/core.h"
#include "brody/gait.h"
#include "brody/kin.h"
#include "brody/params.h"
#include "brody/posture.h"

#define CHECK(cond, ...)                                  \
    do {                                                  \
        if (!(cond)) {                                    \
            printf("gait: FAIL (line %d): ", __LINE__);   \
            printf(__VA_ARGS__);                          \
            printf("\n");                                 \
            return 1;                                     \
        }                                                 \
    } while (0)

static const float DT = BRODY_CONTROL_PERIOD_MS / 1000.0f;

#define MARGIN_MIN_MM 20.0        /* gate A: the centre of mass inside the support polygon by this much */
#define SLIP_TOL_MM 0.1           /* over a stance, in the frame of the floor */
#define FOLLOW_TOL_MM 0.05        /* the angles put the feet where the gait wants them (no inverse failed) */
#define QUICK_STOP_MAX_S 0.2      /* goal G7 */
#define PI_D 3.14159265358979323846

/* ---- the core with a perfect servo under it ---------------------------------------------- */

typedef struct {
    brody_core c;
    brody_core_in in;
    brody_core_out out;
} rig;

static void rig_step(rig *r)
{
    brody_core_step(&r->c, DT, &r->in, &r->out);
    memcpy(r->in.angle_rad, r->out.goal_rad, sizeof r->in.angle_rad);
}

static brody_event_result send(rig *r, brody_event_kind k)
{
    brody_event ev;
    memset(&ev, 0, sizeof ev);
    ev.kind = k;
    return brody_core_event(&r->c, &ev);
}

static brody_event_result send_twist(rig *r, brody_twist t)
{
    brody_event ev;
    memset(&ev, 0, sizeof ev);
    ev.kind = BRODY_EV_TWIST;
    ev.twist = t;
    return brody_core_event(&r->c, &ev);
}

static brody_event_result send_pose(rig *r, float z, float roll, float pitch)
{
    brody_event ev;
    memset(&ev, 0, sizeof ev);
    ev.kind = BRODY_EV_POSE;
    ev.pose.z_mm = z;
    ev.pose.roll_rad = roll;
    ev.pose.pitch_rad = pitch;
    return brody_core_event(&r->c, &ev);
}

static int stand_up(rig *r, brody_gait_kind kind)
{
    brody_core_init(&r->c);
    memset(&r->in, 0, sizeof r->in);
    memcpy(r->in.angle_rad, r->c.goal, sizeof r->in.angle_rad);
    r->in.valid = 1;
    r->in.read_mask = BRODY_READ_ALL;
    if (!brody_core_set_gait(&r->c, kind))
        return 1;
    send(r, BRODY_EV_STAND);
    for (int i = 0; i < 600 && r->c.state != BRODY_STATE_STANDING; i++)
        rig_step(r);
    return r->c.state == BRODY_STATE_STANDING ? 0 : 1;
}

/* ---- what the test measures ---------------------------------------------------------------- */

typedef struct {
    /* the frame of the floor: the pose of the body in it, integrated from the twist the core applied */
    double X, Y, psi;
    double anchor[BRODY_LEG_COUNT][2];
    int was_down[BRODY_LEG_COUNT];
    float prev_goal[BRODY_SERVO_COUNT];
    float prev_z[BRODY_LEG_COUNT];
    double prev_floor[BRODY_LEG_COUNT][2];
    float zmax[BRODY_LEG_COUNT];
    double hspeed_max[BRODY_LEG_COUNT];
    int active;
    int check_apex;
    double t;
    /* worst cases over everything run with this object */
    int min_down;
    double min_margin;
    char margin_at[256];
    double max_slip, max_follow_err, max_joint_frac, max_joint_frac_quick;
    double min_apex_ratio, max_apex_ratio, max_land_v_ratio, max_land_h_ratio;
    double max_speed_x, max_speed_y, max_speed_w;
    int quick_until_step;     /* joint speeds are counted as quick-stop ones until this step count */
    long steps;
    char label[160];
} obs;

static void obs_reset_stats(obs *o)
{
    memset(o, 0, sizeof *o);
    o->min_down = 99;
    o->min_margin = 1e9;
    o->min_apex_ratio = 1e9;
}

/* The centre of mass of the body in the horizontal frame, from the masses of params.h: the body at the
 * centre of the body, the head BRODY_HEAD_X_MM forward, and the three parts of each leg with their
 * centre at the middle of their segment (coxa: mount to femur axis; femur; tibia: to the foot). */
static int centre_of_mass(const float q[BRODY_SERVO_COUNT], double *cx, double *cy)
{
    double m = BRODY_MASS_BODY_G + BRODY_MASS_HEAD_G;
    double sx = BRODY_MASS_HEAD_G * BRODY_HEAD_X_MM, sy = 0.0;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        brody_leg_points p;
        if (brody_leg_fk(leg, &q[3 * leg], &p) != BRODY_KIN_OK)
            return 1;
        const brody_vec3 *a[4] = { &p.mount, &p.femur_axis, &p.tibia_axis, &p.foot };
        const double mass[3] = { BRODY_MASS_COXA_G, BRODY_MASS_FEMUR_G, BRODY_MASS_TIBIA_G };
        for (int k = 0; k < 3; k++) {
            m += mass[k];
            sx += mass[k] * 0.5 * ((double)a[k]->x + (double)a[k + 1]->x);
            sy += mass[k] * 0.5 * ((double)a[k]->y + (double)a[k + 1]->y);
        }
    }
    *cx = sx / m;
    *cy = sy / m;
    return 0;
}

/* Distance from (cx, cy) to the nearest side of the convex hull of the points, positive inside,
 * negative outside; -1e9 if the points do not make a polygon. */
static double hull_margin(const double *px, const double *py, int n, double cx, double cy)
{
    int idx[BRODY_LEG_COUNT];
    for (int i = 0; i < n; i++)
        idx[i] = i;
    for (int i = 1; i < n; i++)   /* sort by x, then y */
        for (int j = i; j > 0 && (px[idx[j]] < px[idx[j - 1]] ||
                                  (px[idx[j]] == px[idx[j - 1]] && py[idx[j]] < py[idx[j - 1]])); j--) {
            int t = idx[j]; idx[j] = idx[j - 1]; idx[j - 1] = t;
        }
    int h[2 * BRODY_LEG_COUNT + 2], k = 0;
    for (int i = 0; i < n; i++) {
        while (k >= 2 && (px[h[k - 1]] - px[h[k - 2]]) * (py[idx[i]] - py[h[k - 2]]) -
                                 (py[h[k - 1]] - py[h[k - 2]]) * (px[idx[i]] - px[h[k - 2]]) <= 1e-9)
            k--;
        h[k++] = idx[i];
    }
    for (int i = n - 2, lo = k + 1; i >= 0; i--) {
        while (k >= lo && (px[h[k - 1]] - px[h[k - 2]]) * (py[idx[i]] - py[h[k - 2]]) -
                                  (py[h[k - 1]] - py[h[k - 2]]) * (px[idx[i]] - px[h[k - 2]]) <= 1e-9)
            k--;
        h[k++] = idx[i];
    }
    k--;   /* the last point is the first */
    if (k < 3)
        return -1e9;
    double best = 1e9;
    for (int i = 0; i < k; i++) {
        int a = h[i], b = h[(i + 1) % k];
        double ex = px[b] - px[a], ey = py[b] - py[a];
        double d = (ex * (cy - py[a]) - ey * (cx - px[a])) / hypot(ex, ey);   /* counter-clockwise: inside is positive */
        if (d < best)
            best = d;
    }
    return best;
}

static void floor_of(const obs *o, double x, double y, double *fx, double *fy)
{
    double c = cos(o->psi), s = sin(o->psi);
    *fx = o->X + c * x - s * y;
    *fy = o->Y + s * x + c * y;
}

static void foot_body(const float q[BRODY_SERVO_COUNT], int leg, brody_vec3 *f)
{
    brody_leg_points p;
    brody_leg_fk(leg, &q[3 * leg], &p);
    *f = p.foot;
}

/* Start measuring: the body stands, the floor frame is the body's frame now. */
static void obs_begin(obs *o, const rig *r)
{
    o->X = o->Y = o->psi = 0.0;
    o->active = 1;
    o->t = 0.0;
    memcpy(o->prev_goal, r->out.goal_rad, sizeof o->prev_goal);
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        brody_vec3 f;
        foot_body(r->out.goal_rad, leg, &f);
        floor_of(o, f.x, f.y, &o->anchor[leg][0], &o->anchor[leg][1]);
        o->prev_floor[leg][0] = o->anchor[leg][0];
        o->prev_floor[leg][1] = o->anchor[leg][1];
        o->was_down[leg] = 1;
        o->prev_z[leg] = 0.0f;
        o->zmax[leg] = 0.0f;
        o->hspeed_max[leg] = 0.0;
    }
}

/* Called after every step of the rig: all the checks of a step. Returns 0, or 1 after printing why. */
static int obs_update(obs *o, const rig *r)
{
    const brody_gait *g = &r->c.gait;
    const double dt = (double)DT;
    /* the pose of the body in the frame of the floor: the exact motion of the twist the core applied */
    {
        double vx = g->applied.vx_mm_s, vy = g->applied.vy_mm_s, w = g->applied.wz_rad_s;
        double th = w * dt, dx, dy;
        if (fabs(w) < 1e-12) {
            dx = vx * dt;
            dy = vy * dt;
        } else {
            dx = (vx * sin(th) - vy * (1.0 - cos(th))) / w;
            dy = (vx * (1.0 - cos(th)) + vy * sin(th)) / w;
        }
        o->X += cos(o->psi) * dx - sin(o->psi) * dy;
        o->Y += sin(o->psi) * dx + cos(o->psi) * dy;
        o->psi += th;
        o->t += dt;
        o->steps++;
        if (fabs(vx) > o->max_speed_x) o->max_speed_x = fabs(vx);
        if (fabs(vy) > o->max_speed_y) o->max_speed_y = fabs(vy);
        if (fabs(w) > o->max_speed_w) o->max_speed_w = fabs(w);
    }
    const float *q = r->out.goal_rad;
    unsigned down = brody_gait_feet_down(g);
    int n_down = 0;
    double fx[BRODY_LEG_COUNT], fy[BRODY_LEG_COUNT], px[BRODY_LEG_COUNT], py[BRODY_LEG_COUNT];
    int n_poly = 0;

    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        CHECK(brody_leg_within_limits(&q[3 * leg]), "%s: leg %d leaves its limits", o->label, leg);
        brody_vec3 f;
        foot_body(q, leg, &f);
        double z = (double)f.z + (double)r->out.height_mm;   /* height above the floor */
        /* the angles put the foot where the gait wants it (the inverse did not fail) */
        double ex = fabs((double)f.x - (double)g->p[leg][0]), ey = fabs((double)f.y - (double)g->p[leg][1]);
        double ez = fabs(z - (double)g->p[leg][2]);
        double err = fmax(ex, fmax(ey, ez));
        if (err > o->max_follow_err)
            o->max_follow_err = err;
        CHECK(err < FOLLOW_TOL_MM, "%s: leg %d: the angles miss the foot place by %.3f mm (t %.2f s)", o->label, leg, err, o->t);
        floor_of(o, f.x, f.y, &fx[leg], &fy[leg]);
        int is_down = (down >> leg) & 1;
        if (is_down) {
            n_down++;
            CHECK(fabs(z) < FOLLOW_TOL_MM, "%s: foot %d is said to be on the floor at %.3f mm", o->label, leg, z);
            px[n_poly] = f.x;
            py[n_poly] = f.y;
            n_poly++;
            if (o->was_down[leg]) {
                double slip = hypot(fx[leg] - o->anchor[leg][0], fy[leg] - o->anchor[leg][1]);
                if (slip > o->max_slip)
                    o->max_slip = slip;
                CHECK(slip <= SLIP_TOL_MM, "%s: foot %d slips %.3f mm on the floor (t %.2f s)", o->label, leg, slip, o->t);
            } else {
                /* touch-down: the speed it came with, against the peak speed of its swing */
                double dh = hypot(fx[leg] - o->prev_floor[leg][0], fy[leg] - o->prev_floor[leg][1]) / dt;
                double dv = (double)o->prev_z[leg] / dt;
                if (o->check_apex) {
                    double peak_v = PI_D * (double)BRODY_FOOT_LIFT_MM / (double)brody_gait_swing_s(g->kind);
                    double rv = dv / peak_v, rh = o->hspeed_max[leg] > 1.0 ? dh / o->hspeed_max[leg] : 0.0;
                    if (rv > o->max_land_v_ratio) o->max_land_v_ratio = rv;
                    if (rh > o->max_land_h_ratio) o->max_land_h_ratio = rh;
                    CHECK(rv < 0.2, "%s: foot %d lands at %.0f mm/s vertical (peak %.0f)", o->label, leg, dv, peak_v);
                    CHECK(rh < 0.2, "%s: foot %d lands at %.0f mm/s on the floor (peak %.0f)", o->label, leg, dh, o->hspeed_max[leg]);
                    double ratio = (double)o->zmax[leg] / (double)BRODY_FOOT_LIFT_MM;
                    if (ratio < o->min_apex_ratio) o->min_apex_ratio = ratio;
                    if (ratio > o->max_apex_ratio) o->max_apex_ratio = ratio;
                    CHECK(ratio > 0.9 && ratio < 1.1, "%s: foot %d reaches %.1f mm, not the lift of %.1f", o->label, leg,
                          (double)o->zmax[leg], (double)BRODY_FOOT_LIFT_MM);
                }
                o->anchor[leg][0] = fx[leg];
                o->anchor[leg][1] = fy[leg];
            }
            o->zmax[leg] = 0.0f;
            o->hspeed_max[leg] = 0.0;
        } else {
            if (z > (double)o->zmax[leg])
                o->zmax[leg] = (float)z;
            double dh = hypot(fx[leg] - o->prev_floor[leg][0], fy[leg] - o->prev_floor[leg][1]) / dt;
            if (dh > o->hspeed_max[leg])
                o->hspeed_max[leg] = dh;
        }
        o->was_down[leg] = is_down;
        o->prev_z[leg] = (float)z;
        o->prev_floor[leg][0] = fx[leg];
        o->prev_floor[leg][1] = fy[leg];
    }
    if (n_down < o->min_down)
        o->min_down = n_down;
    int need = g->kind == BRODY_GAIT_WAVE ? 6 : 4;
    CHECK(n_down >= need, "%s: only %d feet on the floor at t %.2f s (need %d)", o->label, n_down, o->t, need);

    /* the centre of mass inside the polygon of the feet on the floor, with the margin of gate A */
    double cx, cy;
    CHECK(centre_of_mass(q, &cx, &cy) == 0, "forward kinematics");
    double m = hull_margin(px, py, n_poly, cx, cy);
    if (m < o->min_margin) {
        o->min_margin = m;
        snprintf(o->margin_at, sizeof o->margin_at, "%s, t %.2f s, %d feet down", o->label, o->t, n_down);
    }
    CHECK(m >= MARGIN_MIN_MM, "%s: the centre of mass is %.1f mm inside the polygon at t %.2f s (%d feet down), %.0f needed", o->label, m, o->t, n_down, MARGIN_MIN_MM);

    /* no joint faster than the planned fraction of the servo's speed */
    double worst = 0.0;
    int worst_joint = 0;
    for (int i = 0; i < BRODY_SERVO_COUNT; i++) {
        double v = fabs((double)q[i] - (double)o->prev_goal[i]) / dt / (double)BRODY_SERVO_MAX_SPEED_RAD_S;
        if (v > worst) {
            worst = v;
            worst_joint = i;
        }
    }
    memcpy(o->prev_goal, q, sizeof o->prev_goal);
    if (o->steps <= o->quick_until_step) {
        if (worst > o->max_joint_frac_quick)
            o->max_joint_frac_quick = worst;
    } else {
        if (worst > o->max_joint_frac)
            o->max_joint_frac = worst;
        CHECK(worst <= (double)BRODY_POSTURE_JOINT_SPEED_FRACTION * 1.001, "%s: joint %d goes at %.3f of the servo speed at t %.2f s (planned %.2f)", o->label, worst_joint, worst, o->t, (double)BRODY_POSTURE_JOINT_SPEED_FRACTION);
    }
    return 0;
}

static int feet_at_neutral(const rig *r, double tol)
{
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        brody_vec3 f, n = brody_foot_place(leg, BRODY_FOOT_REACH_MM);
        foot_body(r->out.goal_rad, leg, &f);
        if (hypot((double)f.x - (double)n.x, (double)f.y - (double)n.y) > tol ||
            fabs((double)f.z + (double)r->out.height_mm) > tol)
            return 0;
    }
    return 1;
}

/* ---- the runs ------------------------------------------------------------------------------- */

static const char *kind_name(brody_gait_kind k)
{
    return k == BRODY_GAIT_WAVE ? "wave" : "tetrapod";
}

static int stepo(rig *r, obs *o, int n)
{
    for (int i = 0; i < n; i++) {
        rig_step(r);
        if (obs_update(o, r))
            return 1;
    }
    return 0;
}

/* Walk with a command for `seconds`, then a zero command, until standing: the whole life of a walk. */
static int run_walk(const rig *base, obs *o, brody_twist cmd, float seconds)
{
    rig r = *base;
    brody_gait_kind kind = r.c.gait.kind;
    snprintf(o->label, sizeof o->label, "%s vx %.0f vy %.0f wz %.3f", kind_name(kind), (double)cmd.vx_mm_s, (double)cmd.vy_mm_s, (double)cmd.wz_rad_s);
    obs_begin(o, &r);
    CHECK(send_twist(&r, cmd) == BRODY_EVR_ACCEPTED, "%s: the twist is refused", o->label);
    int n = (int)(seconds / DT);
    if (stepo(&r, o, n))
        return 1;
    CHECK(r.c.state == BRODY_STATE_WALKING, "%s: not walking", o->label);
    brody_twist zero = { 0.0f, 0.0f, 0.0f };
    CHECK(send_twist(&r, zero) == BRODY_EVR_ACCEPTED, "%s: the zero twist is refused", o->label);
    int k = 0;
    while (r.c.state == BRODY_STATE_WALKING && k < (int)(20.0f / DT)) {
        if (stepo(&r, o, 1))
            return 1;
        k++;
    }
    CHECK(r.c.state == BRODY_STATE_STANDING, "%s: still walking 20 s after the zero twist", o->label);
    CHECK(feet_at_neutral(&r, 0.1), "%s: the feet are not at their neutral places after the zero twist", o->label);
    CHECK(brody_gait_at_neutral(&r.c.gait) && brody_gait_feet_down(&r.c.gait) == 0xFFu, "%s: the gait is not settled", o->label);
    CHECK(!r.out.moving, "%s: moving after the stop", o->label);
    return 0;
}

static int test_grid(const rig *base, obs *o)
{
    static const float f[5] = { -1.0f, -0.5f, 0.0f, 0.5f, 1.0f };
    const float seconds = 8.0f * brody_gait_cycle_s(base->c.gait.kind);
    int runs = 0;
    for (int ix = 0; ix < 5; ix++)
        for (int iy = 0; iy < 5; iy++)
            for (int iw = 0; iw < 5; iw++) {
                if (ix == 2 && iy == 2 && iw == 2)
                    continue;
                /* a command beyond the limits too: the core limits it */
                for (int over = 0; over < 2; over++) {
                    if (over && !(f[ix] != 0.0f && (ix + iy + iw) % 2 == 0))
                        continue;
                    float k = over ? 2.0f : 1.0f;
                    brody_twist cmd = { k * f[ix] * BRODY_GAIT_MAX_VX_MM_S, k * f[iy] * BRODY_GAIT_MAX_VY_MM_S,
                                        k * f[iw] * BRODY_GAIT_MAX_WZ_RAD_S };
                    if (run_walk(base, o, cmd, seconds))
                        return 1;
                    runs++;
                }
            }
    printf("gait: %s: %d walks on a grid of the three components up to the limits (and beyond: limited)\n",
           kind_name(base->c.gait.kind), runs);
    return 0;
}

/* The maximum speeds that came out, and goals G2 and G3, integrating the motion the core applies. */
static int test_goals(const rig *base, obs *o)
{
    brody_gait_kind kind = base->c.gait.kind;
    struct { const char *name; brody_twist cmd; } cases[] = {
        { "forward", { 1e3f, 0.0f, 0.0f } }, { "backward", { -1e3f, 0.0f, 0.0f } },
        { "sideways", { 0.0f, 1e3f, 0.0f } }, { "turn on the spot", { 0.0f, 0.0f, 10.0f } },
    };
    for (int i = 0; i < 4; i++) {
        rig r = *base;
        snprintf(o->label, sizeof o->label, "%s %s", kind_name(kind), cases[i].name);
        obs_begin(o, &r);
        send_twist(&r, cases[i].cmd);
        double t_goal = -1.0, vmax = 0.0, drift = 0.0;
        for (int s = 0; s < (int)(120.0f / DT) && t_goal < 0.0; s++) {
            if (stepo(&r, o, 1))
                return 1;
            vmax = fmax(vmax, hypot(hypot((double)r.c.gait.applied.vx_mm_s, (double)r.c.gait.applied.vy_mm_s),
                                    (double)r.c.gait.applied.wz_rad_s));
            if (i == 0 && o->X >= 2000.0)
                t_goal = o->t, drift = fabs(o->Y);
            if (i == 1 && -o->X >= 2000.0)
                t_goal = o->t, drift = fabs(o->Y);
            if (i == 2 && o->Y >= 2000.0)
                t_goal = o->t, drift = fabs(o->X);
            if (i == 3 && fabs(o->psi) >= 2.0 * PI_D)
                t_goal = o->t, drift = hypot(o->X, o->Y);
        }
        CHECK(t_goal > 0.0, "%s: the goal is not reached in 120 s", o->label);
        printf("gait: %s %s: top speed %.1f %s, %s in %.1f s, drift %.1f mm\n", kind_name(kind), cases[i].name,
               i == 3 ? (double)r.c.gait.applied.wz_rad_s * 180.0 / PI_D : (double)hypot((double)r.c.gait.applied.vx_mm_s, (double)r.c.gait.applied.vy_mm_s),
               i == 3 ? "deg/s" : "mm/s", i == 3 ? "360 degrees" : "2 m", t_goal, drift);
        if (kind == BRODY_GAIT_TETRAPOD && (i == 0 || i == 1)) {
            CHECK(t_goal < 30.0, "G2: 2 m takes %.1f s", t_goal);
            CHECK(drift < 1.0, "G2: the line drifts by %.1f mm", drift);
        }
        if (kind == BRODY_GAIT_TETRAPOD && i == 3) {
            CHECK(t_goal < 30.0, "G3: 360 degrees take %.1f s", t_goal);
            CHECK(drift < 1.0, "G3: the centre moves %.1f mm", drift);
        }
        (void)vmax;
    }
    return 0;
}

/* A zero command from standing does not move a foot. */
static int test_zero_standing(const rig *base)
{
    rig r = *base;
    float before[BRODY_SERVO_COUNT];
    memcpy(before, r.out.goal_rad, sizeof before);
    brody_twist zero = { 0.0f, 0.0f, 0.0f };
    CHECK(send_twist(&r, zero) == BRODY_EVR_IGNORED, "a zero twist while standing is not ignored");
    for (int i = 0; i < 100; i++) {
        rig_step(&r);
        CHECK(r.out.state == BRODY_STATE_STANDING && !r.out.moving, "standing, zero command: state or moving");
        CHECK(memcmp(before, r.out.goal_rad, sizeof before) == 0, "a zero command from standing moved a goal (step %d)", i);
    }
    return 0;
}

/* The quick stop (a `stop`, or the twist timeout) at every instant of the cycle, and the next command. */
typedef enum { NEXT_NONE, NEXT_TWIST, NEXT_SIT, NEXT_POSE } next_cmd;

static int run_quick(const rig *base, obs *o, brody_twist cmd, int offset, brody_event_kind stop, next_cmd next,
                     double *t_down_max, double *stop_frac)
{
    rig r = *base;
    brody_gait_kind kind = r.c.gait.kind;
    snprintf(o->label, sizeof o->label, "%s quick stop at +%d (%s), vx %.0f vy %.0f wz %.3f, then %d", kind_name(kind), offset,
             stop == BRODY_EV_STOP ? "stop" : "timeout", (double)cmd.vx_mm_s, (double)cmd.vy_mm_s, (double)cmd.wz_rad_s, (int)next);
    obs_begin(o, &r);
    send_twist(&r, cmd);
    int walk_steps = (int)(3.0f * brody_gait_cycle_s(kind) / DT) + offset;
    if (stepo(&r, o, walk_steps))
        return 1;
    CHECK(r.c.state == BRODY_STATE_WALKING, "%s: not walking", o->label);
    const double v_before = hypot((double)r.c.gait.applied.vx_mm_s, (double)r.c.gait.applied.vy_mm_s);
    (void)v_before;
    CHECK(send(&r, stop) == BRODY_EVR_ACCEPTED, "%s: refused", o->label);
    o->quick_until_step = o->steps + (long)((float)QUICK_STOP_MAX_S / DT) + 2;
    int n = 0;
    float feet_at_down[BRODY_SERVO_COUNT];
    int all_down_at = -1;
    for (n = 1; n <= 60; n++) {
        if (stepo(&r, o, 1))
            return 1;
        CHECK(r.c.state == BRODY_STATE_STANDING, "%s: state is not standing after the stop", o->label);
        CHECK(r.c.gait.applied.vx_mm_s == 0.0f && r.c.gait.applied.vy_mm_s == 0.0f && r.c.gait.applied.wz_rad_s == 0.0f,
              "%s: the body still advances after the stop", o->label);
        if (all_down_at < 0 && brody_gait_feet_down(&r.c.gait) == 0xFFu) {
            all_down_at = n;
            memcpy(feet_at_down, r.out.goal_rad, sizeof feet_at_down);
        }
        if (all_down_at >= 0 && n > all_down_at)
            CHECK(memcmp(feet_at_down, r.out.goal_rad, sizeof feet_at_down) == 0, "%s: a goal moved after the feet were down", o->label);
    }
    CHECK(all_down_at > 0, "%s: the feet are not all down after 1.2 s", o->label);
    double t_down = all_down_at * (double)DT;
    CHECK(t_down <= QUICK_STOP_MAX_S + 1e-6, "%s: every foot on the floor only after %.2f s", o->label, t_down);
    if (t_down > *t_down_max)
        *t_down_max = t_down;
    CHECK(!r.out.moving, "%s: still moving", o->label);
    *stop_frac = o->max_joint_frac_quick;

    const double X0 = o->X, Y0 = o->Y, P0 = o->psi;
    int dragged = 0;
    switch (next) {
    case NEXT_NONE:
        return 0;
    case NEXT_TWIST: {
        send_twist(&r, cmd);
        int k = 0;
        while (!r.c.gait.walking && k++ < 1000) {   /* the return: on the spot, the body does not advance */
            if (stepo(&r, o, 1))
                return 1;
            if (!r.c.gait.walking)
                dragged |= (o->X != X0 || o->Y != Y0 || o->psi != P0);
        }
        CHECK(!dragged, "%s: the body advanced while the feet came back", o->label);
        CHECK(r.c.gait.walking && r.c.state == BRODY_STATE_WALKING, "%s: the walk did not start", o->label);
        if (stepo(&r, o, (int)(2.0f * brody_gait_cycle_s(kind) / DT)))
            return 1;
        brody_twist zero = { 0.0f, 0.0f, 0.0f };
        send_twist(&r, zero);
        for (k = 0; r.c.state == BRODY_STATE_WALKING && k < 1000; k++)
            if (stepo(&r, o, 1))
                return 1;
        CHECK(r.c.state == BRODY_STATE_STANDING && feet_at_neutral(&r, 0.1), "%s: not standing at the neutral places", o->label);
        return 0;
    }
    case NEXT_SIT: {
        CHECK(send(&r, BRODY_EV_SIT) == BRODY_EVR_ACCEPTED, "%s: sit refused", o->label);
        int k = 0;
        while (r.c.state != BRODY_STATE_SITTING_DOWN && k++ < 1000) {
            if (stepo(&r, o, 1))
                return 1;
            CHECK(r.c.state == BRODY_STATE_WALKING || r.c.state == BRODY_STATE_SITTING_DOWN, "%s: state %d on the way to sit", o->label, (int)r.c.state);
        }
        CHECK(r.c.state == BRODY_STATE_SITTING_DOWN, "%s: the body does not sit", o->label);
        CHECK(o->X == X0 && o->Y == Y0 && o->psi == P0, "%s: the body advanced before the sit", o->label);
        o->active = 0;
        for (k = 0; r.c.state != BRODY_STATE_REST && k < 600; k++)
            rig_step(&r);
        CHECK(r.c.state == BRODY_STATE_REST && !r.out.torque, "%s: not at rest after the sit", o->label);
        return 0;
    }
    case NEXT_POSE: {
        CHECK(send_pose(&r, 75.0f, 0.05f, -0.05f) == BRODY_EVR_ACCEPTED, "%s: pose refused", o->label);
        int k = 0;
        while (r.c.state == BRODY_STATE_WALKING && k++ < 1000)   /* the feet come back, observed */
            if (stepo(&r, o, 1))
                return 1;
        o->active = 0;
        for (k = 0; k < 1000; k++)
            rig_step(&r);
        CHECK(r.c.state == BRODY_STATE_STANDING && !r.out.moving, "%s: the pose did not end", o->label);
        CHECK(fabsf(r.out.pose.z_mm - 75.0f) < 1e-3f && fabsf(r.out.pose.roll_rad - 0.05f) < 1e-5f, "%s: not the pose asked for", o->label);
        CHECK(brody_gait_at_neutral(&r.c.gait), "%s: the feet are not at their places after the pose", o->label);
        return 0;
    }
    }
    return 0;
}

static int test_quick(const rig *base, obs *o)
{
    brody_gait_kind kind = base->c.gait.kind;
    const int cycle = (int)(brody_gait_cycle_s(kind) / DT + 0.5f);
    const brody_twist cmds[3] = { { 1e3f, 0.0f, 0.0f }, { 0.0f, 0.0f, 10.0f }, { 40.0f, -40.0f, 0.12f } };
    double t_down_max = 0.0, frac = 0.0, frac_max = 0.0;
    int runs = 0;
    for (int c = 0; c < 3; c++)
        for (int off = 0; off < cycle; off++) {
            brody_event_kind ev = ((off + c) & 1) ? BRODY_EV_TWIST_TIMEOUT : BRODY_EV_STOP;
            next_cmd nx = (next_cmd)((off / 3 + c) % 4);
            if (run_quick(base, o, cmds[c], off, ev, nx, &t_down_max, &frac))
                return 1;
            if (frac > frac_max)
                frac_max = frac;
            runs++;
        }
    printf("gait: %s: %d quick stops at every instant of the cycle: all feet down within %.2f s, the largest joint speed in the stop %.2f of the servo's\n",
           kind_name(kind), runs, t_down_max, frac_max);
    return 0;
}

/* A sit while walking finishes its steps first and is never dragged; a fault stops the body at once. */
static int test_sit_walking(const rig *base, obs *o)
{
    brody_gait_kind kind = base->c.gait.kind;
    for (int off = 0; off < 40; off += 7) {
        for (int fault = 0; fault < 2; fault++) {
            rig r = *base;
            snprintf(o->label, sizeof o->label, "%s %s while walking at +%d", kind_name(kind), fault ? "servo fault" : "sit", off);
            obs_begin(o, &r);
            brody_twist cmd = { 1e3f, 0.0f, 0.0f };
            send_twist(&r, cmd);
            if (stepo(&r, o, 100 + off))
                return 1;
            send(&r, fault ? BRODY_EV_SERVO_FAULT : BRODY_EV_SIT);
            if (fault)   /* a fault stops the body and sets the feet down: the quick-stop landing */
                o->quick_until_step = o->steps + (long)((float)QUICK_STOP_MAX_S / DT) + 2;
            int k = 0;
            while (r.c.state == BRODY_STATE_WALKING && k++ < 1000)
                if (stepo(&r, o, 1))
                    return 1;
            CHECK(r.c.state == BRODY_STATE_SITTING_DOWN, "%s: the body does not sit down", o->label);
            /* a sit brings the feet home first; after a fault the body goes down where the feet are (states_test) */
            CHECK(fault || brody_gait_at_neutral(&r.c.gait), "%s: the sitting begins with the feet away from their places", o->label);
            o->active = 0;
            for (k = 0; r.c.state == BRODY_STATE_SITTING_DOWN && k < 600; k++)
                rig_step(&r);
            CHECK(r.c.state == (fault ? BRODY_STATE_FAULT : BRODY_STATE_REST), "%s: wrong end state %d", o->label, (int)r.c.state);
        }
    }
    return 0;
}

/* The command changes while walking: reversals and changes of mix at every instant of the cycle. The generator
 * has a fixed width, so that the chip walks the same sequences as the PC (an `unsigned long` is 64 bits on one
 * and 32 on the other, finding F27). Three seeds, since a sequence meets the hard instants only by chance. */
static uint32_t rnd(uint32_t *state)
{
    *state = *state * 1103515245u + 12345u;
    return *state >> 16;
}

static int test_changes(const rig *base, obs *o)
{
    static const uint32_t seeds[3] = { 12345u, 2024u, 777u };
    brody_gait_kind kind = base->c.gait.kind;
    int changes = 0;
    for (int si = 0; si < 3; si++) {
        uint32_t seed = seeds[si];
        for (int run = 0; run < 8; run++) {
            rig r = *base;
            snprintf(o->label, sizeof o->label, "%s changing command, seed %d, run %d", kind_name(kind), si, run);
            obs_begin(o, &r);
            for (int k = 0; k < 24; k++) {
                float f[3];
                for (int i = 0; i < 3; i++) {
                    int v = (int)(rnd(&seed) & 7u);   /* -1, -0.5, 0, 0.5, 1, 1, ... of the limit */
                    f[i] = v < 5 ? (float)(v - 2) * 0.5f : (v == 5 ? 1.0f : -1.0f);
                }
                if (run < 4 && k % 2 == 1) {   /* a plain reversal of the last one */
                    for (int i = 0; i < 3; i++)
                        f[i] = -f[i];
                }
                brody_twist cmd = { f[0] * BRODY_GAIT_MAX_VX_MM_S, f[1] * BRODY_GAIT_MAX_VY_MM_S, f[2] * BRODY_GAIT_MAX_WZ_RAD_S };
                if (f[0] == 0.0f && f[1] == 0.0f && f[2] == 0.0f)
                    cmd.vx_mm_s = BRODY_GAIT_MAX_VX_MM_S;
                CHECK(send_twist(&r, cmd) == BRODY_EVR_ACCEPTED, "%s: refused", o->label);
                int n = 5 + (int)(rnd(&seed) % (unsigned)(brody_gait_cycle_s(kind) / DT * 1.5f));
                if (stepo(&r, o, n))
                    return 1;
                changes++;
            }
            brody_twist zero = { 0.0f, 0.0f, 0.0f };
            send_twist(&r, zero);
            int k = 0;
            while (r.c.state == BRODY_STATE_WALKING && k++ < 1000)
                if (stepo(&r, o, 1))
                    return 1;
            CHECK(r.c.state == BRODY_STATE_STANDING && feet_at_neutral(&r, 0.1), "%s: not at the neutral places at the end", o->label);
        }
    }
    printf("gait: %s: %d changes of the command at random instants (reversals included)\n", kind_name(kind), changes);
    return 0;
}

/* The command swings back and forth between a diagonal and its opposite, with a half period from 0.4 to 1 cycle:
 * the feet are left far from their places at the instants of their lifts, the swings are longer than a step and
 * the joints would go past their fraction of the servo's speed (finding F27, found with this rhythm). */
static int test_alternating(const rig *base, obs *o)
{
    brody_gait_kind kind = base->c.gait.kind;
    const float cycle_steps = brody_gait_cycle_s(kind) / DT;
    int runs = 0;
    for (int diag = 0; diag < 2; diag++) {
        for (int i = 0; i < 7; i++) {
            int half = (int)(cycle_steps * (0.4f + 0.1f * (float)i) + 0.5f);
            rig r = *base;
            snprintf(o->label, sizeof o->label, "%s alternating %s, half period %d steps", kind_name(kind), diag ? "forward-right" : "forward-left", half);
            obs_begin(o, &r);
            for (int k = 0; k < 10; k++) {
                float sg = k % 2 ? -1.0f : 1.0f;
                brody_twist cmd = { sg * BRODY_GAIT_MAX_VX_MM_S, sg * (diag ? -1.0f : 1.0f) * BRODY_GAIT_MAX_VY_MM_S, 0.0f };
                CHECK(send_twist(&r, cmd) == BRODY_EVR_ACCEPTED, "%s: refused", o->label);
                if (stepo(&r, o, half))
                    return 1;
            }
            brody_twist zero = { 0.0f, 0.0f, 0.0f };
            send_twist(&r, zero);
            int k = 0;
            while (r.c.state == BRODY_STATE_WALKING && k++ < 1000)
                if (stepo(&r, o, 1))
                    return 1;
            CHECK(r.c.state == BRODY_STATE_STANDING && feet_at_neutral(&r, 0.1), "%s: not at the neutral places at the end", o->label);
            runs++;
        }
    }
    printf("gait: %s: %d runs of a command that alternates between two diagonals\n", kind_name(kind), runs);
    return 0;
}

static int test_switch(void)
{
    rig r;
    CHECK(stand_up(&r, BRODY_GAIT_TETRAPOD) == 0, "stand up");
    CHECK(r.c.gait.kind == BRODY_GAIT_TETRAPOD, "the tetrapod is the default");
    CHECK(brody_core_set_gait(&r.c, BRODY_GAIT_WAVE) == 1 && r.c.gait.kind == BRODY_GAIT_WAVE, "switch while standing");
    brody_twist cmd = { 50.0f, 0.0f, 0.0f };
    send_twist(&r, cmd);
    for (int i = 0; i < 10; i++)
        rig_step(&r);
    CHECK(brody_core_set_gait(&r.c, BRODY_GAIT_TETRAPOD) == 0 && r.c.gait.kind == BRODY_GAIT_WAVE, "switch while walking");
    CHECK(brody_core_set_gait(&r.c, (brody_gait_kind)7) == 0, "unknown gait");
    brody_core fresh;
    brody_core_init(&fresh);
    CHECK(fresh.gait.kind == BRODY_GAIT_TETRAPOD, "default gait after init");
    return 0;
}

/* The numbers of the timing, from the gait itself: which feet are down and for how long. */
static int test_timing(brody_gait_kind kind)
{
    brody_gait g;
    memset(&g, 0, sizeof g);
    g.kind = kind;
    brody_gait_init(&g);
    brody_twist cmd = { 60.0f, 0.0f, 0.0f };
    brody_vec3 feet[BRODY_LEG_COUNT];
    int lift_step[BRODY_LEG_COUNT], land_step[BRODY_LEG_COUNT];
    for (int i = 0; i < BRODY_LEG_COUNT; i++)
        lift_step[i] = land_step[i] = -1;
    unsigned prev = 0xFFu;
    int cycle_steps = (int)(brody_gait_cycle_s(kind) / DT + 0.5f);
    for (int s = 1; s <= cycle_steps; s++) {
        brody_gait_step(&g, DT, &cmd, feet);
        unsigned m = brody_gait_feet_down(&g);
        for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
            if ((prev >> leg & 1) && !(m >> leg & 1) && lift_step[leg] < 0)
                lift_step[leg] = s - 1;
            if (!(prev >> leg & 1) && (m >> leg & 1) && land_step[leg] < 0)
                land_step[leg] = s;
        }
        prev = m;
    }
    printf("gait: %s: cycle %.2f s, swing %.2f s (duty %.2f); lift at, land at (s from the start):", kind_name(kind),
           (double)brody_gait_cycle_s(kind), (double)brody_gait_swing_s(kind),
           1.0 - (double)brody_gait_swing_s(kind) / (double)brody_gait_cycle_s(kind));
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++)
        printf(" %s %.2f-%.2f", brody_legs[leg].name, (double)lift_step[leg] * (double)DT, (double)land_step[leg] * (double)DT);
    printf("\n");
    return 0;
}

int main(void)
{
    obs *o = NULL;
    static obs store[2];
    int bad = 0;
    for (int k = 0; k < 2; k++) {
        brody_gait_kind kind = k ? BRODY_GAIT_WAVE : BRODY_GAIT_TETRAPOD;
        o = &store[k];
        obs_reset_stats(o);
        rig base;
        CHECK(stand_up(&base, kind) == 0, "%s: the body does not stand up", kind_name(kind));
        CHECK(test_timing(kind) == 0, "timing");
        CHECK(test_zero_standing(&base) == 0, "zero command");
        o->check_apex = 1;
        bad |= test_grid(&base, o);
        bad |= test_goals(&base, o);
        o->check_apex = 0;
        bad |= test_changes(&base, o);
        bad |= test_alternating(&base, o);
        bad |= test_quick(&base, o);
        bad |= test_sit_walking(&base, o);
        if (bad)
            return 1;
        printf("gait: %s: at least %d feet on the floor (the fewest seen: %d); smallest margin of the centre of mass %.1f mm (%s);\n"
               "gait: %s: largest slip %.3f mm, largest miss of an angle %.4f mm, largest joint speed %.3f of the servo's (planned %.2f), "
               "apex %.2f to %.2f of the lift, touch-down speed %.3f (vertical) and %.3f (on the floor) of the peak\n",
               kind_name(kind), kind == BRODY_GAIT_WAVE ? 6 : 4, o->min_down, o->min_margin, o->margin_at, kind_name(kind),
               o->max_slip, o->max_follow_err, o->max_joint_frac, (double)BRODY_POSTURE_JOINT_SPEED_FRACTION,
               o->min_apex_ratio, o->max_apex_ratio, o->max_land_v_ratio, o->max_land_h_ratio);
        {
            brody_twist fwd = brody_gait_limit(kind, &(brody_twist){ 1e6f, 0.0f, 0.0f });
            brody_twist side = brody_gait_limit(kind, &(brody_twist){ 0.0f, 1e6f, 0.0f });
            brody_twist turn = brody_gait_limit(kind, &(brody_twist){ 0.0f, 0.0f, 1e6f });
            printf("gait: %s: the limits: forward %.1f mm/s, sideways %.1f mm/s, turn %.1f deg/s\n", kind_name(kind),
                   (double)fwd.vx_mm_s, (double)side.vy_mm_s, (double)turn.wz_rad_s * 180.0 / PI_D);
        }
    }
    CHECK(test_switch() == 0, "switch");
    printf("gait: PASS\n");
    return 0;
}
