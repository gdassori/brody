#include <math.h>
#include <stdio.h>
#include <string.h>

#include "brody/core.h"
#include "brody/kin.h"
#include "brody/params.h"
#include "brody/posture.h"

#define CHECK(cond, ...)                                    \
    do {                                                    \
        if (!(cond)) {                                      \
            printf("posture: FAIL (line %d): ", __LINE__);  \
            printf(__VA_ARGS__);                            \
            printf("\n");                                   \
            return 1;                                       \
        }                                                   \
    } while (0)

/* Written here, independently of posture.c, from the convention of posture.h: R = Rz(yaw) Ry(pitch) Rx(roll). */
static brody_vec3 body_to_world(const brody_pose *p, brody_vec3 b)
{
    float cr = cosf(p->roll_rad), sr = sinf(p->roll_rad), cp = cosf(p->pitch_rad), sp = sinf(p->pitch_rad);
    float cy = cosf(p->yaw_rad), sy = sinf(p->yaw_rad);
    /* roll about x, then pitch about y, then yaw about z, applied to the point in this order */
    float x1 = b.x, y1 = cr * b.y - sr * b.z, z1 = sr * b.y + cr * b.z;
    float x2 = cp * x1 + sp * z1, y2 = y1, z2 = -sp * x1 + cp * z1;
    brody_vec3 w = { cy * x2 - sy * y2, sy * x2 + cy * y2, z2 + p->z_mm };
    return w;
}

/* Neutral place of a foot, from the stated frame: a distance `reach` from the coxa axis along
 * the mount direction (from the sideways axis towards the front). */
static brody_vec3 place(int leg, float reach)
{
    const brody_leg_params *lp = &brody_legs[leg];
    float side = lp->mount_y_mm > 0.0f ? 1.0f : -1.0f;
    brody_vec3 v = { lp->mount_x_mm + reach * sinf(lp->mount_angle_rad),
                     lp->mount_y_mm + side * reach * cosf(lp->mount_angle_rad), 0.0f };
    return v;
}

static brody_vec3 foot_world(const brody_pose *pose, const float q[BRODY_SERVO_COUNT], int leg)
{
    brody_leg_points pts;
    brody_vec3 zero = { 0.0f, 0.0f, 0.0f };
    if (brody_leg_fk(leg, &q[3 * leg], &pts) != BRODY_KIN_OK)
        return zero;
    return body_to_world(pose, pts.foot);
}

static float horiz(brody_vec3 a, brody_vec3 b)
{
    return hypotf(a.x - b.x, a.y - b.y);
}

static int all_within_limits(const float q[BRODY_SERVO_COUNT])
{
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++)
        if (!brody_leg_within_limits(&q[3 * leg]))
            return 0;
    return 1;
}

/* ---- the poses ---------------------------------------------------------------------------- */

static int test_poses(int *accepted)
{
    float q[BRODY_SERVO_COUNT];
    brody_pose std = brody_pose_standing();
    CHECK(brody_posture_check(&std, q) == BRODY_POSTURE_OK, "standing pose refused");
    CHECK(std.z_mm == BRODY_FEMUR_AXIS_HEIGHT_MM, "standing height");

    /* the range that is allowed, and checked here: height 70..110 mm, roll, pitch and yaw within 0.2 rad, all combined */
    const float zs[] = { 70.0f, 80.0f, 90.0f, 100.0f, 110.0f };
    const float as[] = { -0.2f, -0.1f, 0.0f, 0.1f, 0.2f };
    float worst = 0.0f;
    for (int iz = 0; iz < 5; iz++)
        for (int ir = 0; ir < 5; ir++)
            for (int ip = 0; ip < 5; ip++)
                for (int iy = 0; iy < 5; iy++) {
                    brody_pose p = { zs[iz], as[ir], as[ip], as[iy] };
                    brody_posture_status st = brody_posture_check(&p, q);
                    CHECK(st == BRODY_POSTURE_OK, "pose z %g roll %g pitch %g yaw %g refused (%d)", (double)p.z_mm,
                          (double)p.roll_rad, (double)p.pitch_rad, (double)p.yaw_rad, (int)st);
                    CHECK(all_within_limits(q), "pose outside the limits");
                    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
                        brody_vec3 w = foot_world(&p, q, leg), n = place(leg, BRODY_FOOT_REACH_MM);
                        float e = sqrtf((w.x - n.x) * (w.x - n.x) + (w.y - n.y) * (w.y - n.y) + w.z * w.z);
                        worst = fmaxf(worst, e);
                        CHECK(e < 0.05f, "foot %d moved by %g mm in a pose", leg, (double)e);
                    }
                    (*accepted)++;
                }
    printf("posture: %d poses on the grid, largest foot error %.4f mm\n", *accepted, (double)worst);

    /* refused: the previous pose stays (checked on the core, which owns the pose) */
    brody_core c;
    brody_core_out out;
    brody_core_in in;
    brody_core_init(&c);
    memset(&in, 0, sizeof in);
    memcpy(in.angle_rad, c.goal, sizeof in.angle_rad);
    in.valid = 1;
    in.read_mask = BRODY_READ_ALL;
    brody_event ev = { BRODY_EV_STAND, { 0, 0, 0 }, { 0, 0, 0, 0 } };
    brody_core_event(&c, &ev);
    for (int i = 0; i < 1000 && c.state != BRODY_STATE_STANDING; i++) {
        brody_core_step(&c, 0.02f, &in, &out);
        memcpy(in.angle_rad, out.goal_rad, sizeof in.angle_rad);
    }
    CHECK(c.state == BRODY_STATE_STANDING, "did not stand");
    brody_event pe = { BRODY_EV_POSE, { 0, 0, 0 }, { 75.0f, 0.1f, -0.1f, 0.05f } };
    CHECK(brody_core_event(&c, &pe) == BRODY_EVR_ACCEPTED, "good pose refused");
    for (int i = 0; i < 200; i++) {
        brody_core_step(&c, 0.02f, &in, &out);
        memcpy(in.angle_rad, out.goal_rad, sizeof in.angle_rad);
    }
    CHECK(out.pose.z_mm == 75.0f && out.pose.roll_rad == 0.1f && out.pose.pitch_rad == -0.1f, "pose not reached");
    float nan = nanf("");
    const brody_pose bad[] = {
        { 10.0f, 0.0f, 0.0f, 0.0f },      /* belly on the floor */
        { 250.0f, 0.0f, 0.0f, 0.0f },     /* feet out of reach */
        { 80.0f, 1.0f, 0.0f, 0.0f },      /* joint limits */
        { 80.0f, 0.0f, 1.2f, 0.0f },
        { 80.0f, 0.0f, 0.0f, 1.5f },
        { nan, 0.0f, 0.0f, 0.0f },
        { 80.0f, INFINITY, 0.0f, 0.0f },
    };
    brody_core_out before = out;
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        brody_event be = { BRODY_EV_POSE, { 0, 0, 0 }, bad[i] };
        CHECK(brody_core_event(&c, &be) == BRODY_EVR_REFUSED, "bad pose %zu accepted", i);
        brody_core_step(&c, 0.02f, &in, &out);
        CHECK(out.report == BRODY_REPORT_POSE_REFUSED, "bad pose %zu: no report", i);
        CHECK(memcmp(&out.pose, &before.pose, sizeof out.pose) == 0 &&
                  memcmp(out.goal_rad, before.goal_rad, sizeof out.goal_rad) == 0,
              "bad pose %zu changed the pose", i);
    }
    return 0;
}

/* ---- the sequences ------------------------------------------------------------------------ */

typedef struct {
    float prev_q[BRODY_SERVO_COUNT];
    brody_vec3 prev_foot[BRODY_LEG_COUNT];
    brody_vec3 anchor[BRODY_LEG_COUNT];   /* where each foot touched the floor */
    int on_floor[BRODY_LEG_COUNT];
    int have_prev;
    long steps;
    float max_jump;
    float max_drag;
} watch;

static const float DT = BRODY_CONTROL_PERIOD_MS / 1000.0f;

/* The checks that hold at every step of every sequence. Returns 0 if all is well. */
static int watch_step(watch *w, const brody_core_out *out, const char *what)
{
    float vmax_step = BRODY_SERVO_MAX_SPEED_RAD_S * DT;
    CHECK(all_within_limits(out->goal_rad), "%s: a goal is outside the limits at step %ld", what, w->steps);
    brody_vec3 foot[BRODY_LEG_COUNT];
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        foot[leg] = foot_world(&out->pose, out->goal_rad, leg);
        CHECK(foot[leg].z > -0.1f, "%s: foot %d %g mm under the floor at step %ld", what, leg, (double)foot[leg].z, w->steps);
    }
    if (w->have_prev) {
        for (int i = 0; i < BRODY_SERVO_COUNT; i++) {
            float j = fabsf(out->goal_rad[i] - w->prev_q[i]);
            w->max_jump = fmaxf(w->max_jump, j);
            CHECK(j <= vmax_step, "%s: goal %d jumps by %g rad (limit %g) at step %ld", what, i, (double)j,
                  (double)vmax_step, w->steps);
        }
        for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
            /* a foot that is on the floor does not move sideways from where it touched down (so a slow drag counts too) */
            if (foot[leg].z < 0.1f) {
                if (!w->on_floor[leg])
                    w->anchor[leg] = foot[leg];
                float d = horiz(foot[leg], w->anchor[leg]);
                w->max_drag = fmaxf(w->max_drag, d);
                CHECK(d <= 0.1f, "%s: foot %d dragged %g mm on the floor at step %ld", what, leg, (double)d, w->steps);
                w->on_floor[leg] = 1;
            } else {
                w->on_floor[leg] = 0;
            }
        }
    }
    memcpy(w->prev_q, out->goal_rad, sizeof w->prev_q);
    memcpy(w->prev_foot, foot, sizeof foot);
    w->have_prev = 1;
    w->steps++;
    return 0;
}

static int at_rest_pose(const brody_core_out *out, const char *what)
{
    CHECK(out->state == BRODY_STATE_REST, "%s: not at rest (state %d)", what, (int)out->state);
    CHECK(out->torque == 0, "%s: torque on at rest", what);
    CHECK(out->height_mm == BRODY_REST_FEMUR_AXIS_HEIGHT_MM, "%s: height %g at rest", what, (double)out->height_mm);
    /* belly on the floor: the underside is at height - (axis height - underside standing) = 0, feet at the rest places */
    CHECK(fabsf(out->height_mm - (BRODY_FEMUR_AXIS_HEIGHT_MM - BRODY_UNDERSIDE_STANDING_MM)) < 1e-3f,
          "%s: the belly is not on the floor", what);
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        brody_vec3 w = foot_world(&out->pose, out->goal_rad, leg), n = place(leg, BRODY_REST_FOOT_REACH_MM);
        CHECK(horiz(w, n) < 0.05f && fabsf(w.z) < 0.05f, "%s: foot %d not at its rest place", what, leg);
    }
    return 0;
}

/* One run: stand up (if `sit_at_s` < 0 until standing), optionally `sit` at that time of the standing up,
 * optionally with a pose applied in between; then sit down until rest. */
static int run(const char *what, float sit_at_s, int with_pose, float *max_jump, float *max_drag, float *t_up, float *t_down)
{
    brody_core c;
    brody_core_in in;
    brody_core_out out;
    watch w;
    memset(&w, 0, sizeof w);
    brody_core_init(&c);
    memset(&in, 0, sizeof in);
    memcpy(in.angle_rad, c.goal, sizeof in.angle_rad);   /* the servos are where the core left them */
    in.valid = 1;
    in.read_mask = BRODY_READ_ALL;
    brody_core_step(&c, DT, &in, &out);
    CHECK(at_rest_pose(&out, what) == 0, "start");
    brody_event stand = { BRODY_EV_STAND, { 0, 0, 0 }, { 0, 0, 0, 0 } };
    brody_event sit = { BRODY_EV_SIT, { 0, 0, 0 }, { 0, 0, 0, 0 } };
    CHECK(brody_core_event(&c, &stand) == BRODY_EVR_ACCEPTED, "stand refused");
    float t = 0.0f;
    int sat = 0;
    for (long i = 0; i < 20000; i++) {
        if (sit_at_s >= 0.0f && !sat && t >= sit_at_s) {
            CHECK(brody_core_event(&c, &sit) == BRODY_EVR_ACCEPTED, "%s: sit refused", what);
            sat = 1;
        }
        brody_core_step(&c, DT, &in, &out);
        t += DT;
        if (watch_step(&w, &out, what))
            return 1;
        if (i == 0)
            CHECK(out.torque == 1, "%s: torque not on at the start", what);
        CHECK(out.torque == 1 || out.state == BRODY_STATE_REST, "%s: torque off while up", what);
        memcpy(in.angle_rad, out.goal_rad, sizeof in.angle_rad);   /* a perfect servo */
        if (out.state == BRODY_STATE_STANDING || out.state == BRODY_STATE_REST)
            break;
    }
    if (sit_at_s < 0.0f) {
        CHECK(out.state == BRODY_STATE_STANDING, "%s: did not reach standing", what);
        *t_up = t;
        float q[BRODY_SERVO_COUNT];
        brody_pose std = brody_pose_standing();
        CHECK(brody_posture_check(&std, q) == BRODY_POSTURE_OK, "std");
        for (int i = 0; i < BRODY_SERVO_COUNT; i++)
            CHECK(fabsf(out.goal_rad[i] - q[i]) < 1e-4f, "%s: standing goals differ from the standing pose", what);
        CHECK(out.height_mm == BRODY_FEMUR_AXIS_HEIGHT_MM, "%s: standing height", what);
        if (with_pose) {
            brody_event pe = { BRODY_EV_POSE, { 0, 0, 0 }, { 70.0f, 0.15f, -0.12f, 0.1f } };
            CHECK(brody_core_event(&c, &pe) == BRODY_EVR_ACCEPTED, "pose refused");
            for (int i = 0; i < 300; i++) {
                brody_core_step(&c, DT, &in, &out);
                if (watch_step(&w, &out, what))
                    return 1;
                memcpy(in.angle_rad, out.goal_rad, sizeof in.angle_rad);
            }
        }
        CHECK(brody_core_event(&c, &sit) == BRODY_EVR_ACCEPTED, "%s: sit refused", what);
        t = 0.0f;
        for (long i = 0; i < 20000 && out.state != BRODY_STATE_REST; i++) {
            brody_core_step(&c, DT, &in, &out);
            t += DT;
            if (watch_step(&w, &out, what))
                return 1;
            CHECK(out.torque == 1 || out.state == BRODY_STATE_REST, "%s: torque off while sitting down", what);
            memcpy(in.angle_rad, out.goal_rad, sizeof in.angle_rad);
        }
        *t_down = t;
    } else {
        /* a sit during the standing up: it ends on the belly, however far it had got */
        for (long i = 0; i < 20000 && out.state != BRODY_STATE_REST; i++) {
            brody_core_step(&c, DT, &in, &out);
            if (watch_step(&w, &out, what))
                return 1;
            memcpy(in.angle_rad, out.goal_rad, sizeof in.angle_rad);
        }
    }
    CHECK(at_rest_pose(&out, what) == 0, "end");
    *max_jump = fmaxf(*max_jump, w.max_jump);
    *max_drag = fmaxf(*max_drag, w.max_drag);
    return 0;
}

/* ---- the sitting down after a fault: the body goes down where its feet are ------------------- */

typedef struct {
    brody_core c;
    brody_core_in in;
    brody_core_out out;
    watch w;
} frig;

/* One control period; the servos follow the goals while the torque is on, and stay where they are when it is off. */
static void fstep(frig *r)
{
    brody_core_step(&r->c, DT, &r->in, &r->out);
    if (r->out.torque)
        memcpy(r->in.angle_rad, r->out.goal_rad, sizeof r->in.angle_rad);
}

static int fsend(frig *r, brody_event_kind k)
{
    brody_event ev;
    memset(&ev, 0, sizeof ev);
    ev.kind = k;
    return (int)brody_core_event(&r->c, &ev);
}

/* All eight feet on the floor at `reach` (anywhere, if it is negative), the belly on the floor, torque off, state `want`. */
static int belly_down(const frig *r, const char *what, brody_state want, float reach)
{
    CHECK(r->out.state == want && r->out.torque == 0, "%s: state %d torque %d at the end", what, (int)r->out.state,
          r->out.torque);
    CHECK(fabsf(r->out.height_mm - BRODY_REST_FEMUR_AXIS_HEIGHT_MM) < 1e-3f, "%s: height %g, the belly is not on the floor",
          what, (double)r->out.height_mm);
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        brody_vec3 w = foot_world(&r->out.pose, r->out.goal_rad, leg), n = place(leg, reach);
        CHECK((reach < 0.0f || horiz(w, n) < 0.1f) && fabsf(w.z) < 0.1f, "%s: foot %d is %g mm from its place at reach %g", what, leg,
              (double)horiz(w, n), (double)reach);
    }
    return 0;
}

/* From the fault: the cause has gone, `sit` leads to rest, `stand` stands up from the angles the servos have
 * (no goal jumps, no foot dragged on the floor), and a sit ends at rest. */
static int recover(frig *r, const char *what)
{
    CHECK(fsend(r, BRODY_EV_SIT) == BRODY_EVR_REFUSED, "%s: sit while the cause is there", what);
    CHECK(fsend(r, BRODY_EV_FAULT_CLEARED) == BRODY_EVR_ACCEPTED, "%s: cleared", what);
    CHECK(fsend(r, BRODY_EV_SIT) == BRODY_EVR_ACCEPTED, "%s: sit after the cause has gone", what);
    fstep(r);
    CHECK(r->out.state == BRODY_STATE_REST && r->out.torque == 0, "%s: no rest after the fault", what);
    CHECK(fsend(r, BRODY_EV_STAND) == BRODY_EVR_ACCEPTED, "%s: stand from rest after a fault", what);
    for (long i = 0; i < 20000 && r->out.state != BRODY_STATE_STANDING; i++) {
        fstep(r);
        if (r->c.sub == 0)   /* the engage: the feet, on the floor under a body that lies on its belly, go to their place */
            memset(&r->w, 0, sizeof r->w);
        CHECK(watch_step(&r->w, &r->out, what) == 0, "%s: standing up after the fault", what);
        CHECK(r->out.torque == 1, "%s: torque off while standing up", what);
    }
    CHECK(r->out.state == BRODY_STATE_STANDING, "%s: did not stand up after the fault", what);
    float q[BRODY_SERVO_COUNT];
    brody_pose std = brody_pose_standing();
    CHECK(brody_posture_check(&std, q) == BRODY_POSTURE_OK, "std");
    for (int i = 0; i < BRODY_SERVO_COUNT; i++)
        CHECK(fabsf(r->out.goal_rad[i] - q[i]) < 1e-4f, "%s: standing goals differ from the standing pose", what);
    CHECK(fsend(r, BRODY_EV_SIT) == BRODY_EVR_ACCEPTED, "%s: sit after standing up again", what);
    for (long i = 0; i < 20000 && r->out.state != BRODY_STATE_REST; i++) {
        fstep(r);
        CHECK(watch_step(&r->w, &r->out, what) == 0, "%s: sitting down again", what);
    }
    return at_rest_pose(&r->out, what);
}

/* A fault while standing, standing up (at `arg` seconds) or walking (`arg` steps after a few steps of the walk).
 * No foot leaves the floor or moves sideways once the body is up (and in the standing up once the body has begun to
 * rise); no goal jumps; the end is `fault` with the belly on the floor and the torque off. */
static int fault_case(const char *what, int mode, float arg, brody_event_kind kind, float *max_step)
{
    frig r;
    memset(&r, 0, sizeof r);
    brody_core_init(&r.c);
    memcpy(r.in.angle_rad, r.c.goal, sizeof r.in.angle_rad);
    r.in.valid = 1;
    r.in.read_mask = BRODY_READ_ALL;
    fstep(&r);
    CHECK(fsend(&r, BRODY_EV_STAND) == BRODY_EVR_ACCEPTED, "%s: stand", what);
    if (mode == 1) {
        for (int i = 0; i < (int)(arg / DT); i++)
            fstep(&r);
    } else {
        for (long i = 0; i < 20000 && r.out.state != BRODY_STATE_STANDING; i++)
            fstep(&r);
        CHECK(r.out.state == BRODY_STATE_STANDING, "%s: not standing", what);
        for (int i = 0; i < 40; i++)
            fstep(&r);
        if (mode == 2) {
            brody_event ev = { BRODY_EV_TWIST, { 50.0f, 0.0f, 0.0f }, { 0, 0, 0, 0 } };
            CHECK(brody_core_event(&r.c, &ev) == BRODY_EVR_ACCEPTED, "%s: twist", what);
            for (int i = 0; i < 100 + (int)arg; i++)
                fstep(&r);
            CHECK(r.out.state == BRODY_STATE_WALKING, "%s: not walking", what);
        }
    }
    int rising = mode != 1 || r.c.seq_u > brody_sequence_duration() - BRODY_POSTURE_RISE_TIME_S;
    CHECK(fsend(&r, kind) == BRODY_EVR_ACCEPTED, "%s: the fault event", what);
    memset(&r.w, 0, sizeof r.w);
    brody_vec3 ref[BRODY_LEG_COUNT];
    float zprev[BRODY_LEG_COUNT];
    int n = 0;
    for (long i = 0; i < 20000 && r.out.state != BRODY_STATE_FAULT; i++, n++) {
        fstep(&r);
        if (r.out.state == BRODY_STATE_FAULT)
            break;
        CHECK(r.out.torque == 1, "%s: torque off before the end", what);
        CHECK(r.out.state == BRODY_STATE_SITTING_DOWN, "%s: state %d on the way down", what, (int)r.out.state);
        for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
            brody_vec3 f = foot_world(&r.out.pose, r.out.goal_rad, leg);
            if (n == 2)
                ref[leg] = f;
            if (n >= 2 && rising) {   /* the body has stopped: a foot only goes down, and none moves sideways */
                CHECK(f.z <= zprev[leg] + 0.01f, "%s: foot %d goes up (%g mm) at step %d", what, leg, (double)f.z, n);
                CHECK(horiz(f, ref[leg]) < 0.1f, "%s: foot %d moves %g mm sideways at step %d", what, leg,
                      (double)horiz(f, ref[leg]), n);
            }
            zprev[leg] = f.z;
        }
        if (mode != 2) {   /* the feet are on the floor and stay: the standing up too, once the body rises */
            if (rising)
                for (int leg = 0; leg < BRODY_LEG_COUNT; leg++)
                    CHECK(foot_world(&r.out.pose, r.out.goal_rad, leg).z < 0.1f, "%s: a foot is in the air", what);
            if (watch_step(&r.w, &r.out, what))
                return 1;
        } else {
            if (n > 0)
                for (int k = 0; k < BRODY_SERVO_COUNT; k++)
                    CHECK(fabsf(r.out.goal_rad[k] - r.w.prev_q[k]) <= BRODY_SERVO_MAX_SPEED_RAD_S * DT * 1.3f,
                          "%s: goal %d jumps at step %d", what, k, n);
            memcpy(r.w.prev_q, r.out.goal_rad, sizeof r.w.prev_q);
            r.w.have_prev = 1;
            CHECK(all_within_limits(r.out.goal_rad), "%s: a goal is outside the limits", what);
        }
        if (r.w.have_prev)
            *max_step = fmaxf(*max_step, r.w.max_jump);
    }
    float reach = rising ? BRODY_FOOT_REACH_MM : BRODY_REST_FOOT_REACH_MM;
    if (belly_down(&r, what, BRODY_STATE_FAULT, mode == 2 ? -1.0f : reach))
        return 1;
    /* held: the goals stay and the torque stays off */
    float held[BRODY_SERVO_COUNT];
    memcpy(held, r.out.goal_rad, sizeof held);
    for (int i = 0; i < 20; i++)
        fstep(&r);
    CHECK(memcmp(held, r.out.goal_rad, sizeof held) == 0 && r.out.state == BRODY_STATE_FAULT, "%s: fault holds", what);
    return recover(&r, what);
}

static int test_fault_down(int *cases)
{
    float max_step = 0.0f;
    brody_event_kind kinds[2] = { BRODY_EV_SERVO_FAULT, BRODY_EV_BUS_FAULT };
    for (int k = 0; k < 2; k++) {
        if (fault_case("fault while standing", 0, 0.0f, kinds[k], &max_step))
            return 1;
        (*cases)++;
        for (int off = 0; off < 70; off += 3) {
            char name[64];
            snprintf(name, sizeof name, "fault while walking at +%d", off);
            if (fault_case(name, 2, (float)off, kinds[k], &max_step))
                return 1;
            (*cases)++;
        }
    }
    /* at any moment of the standing up: below the rise the sequence turns back to the belly with the feet at the
     * rest reach; above it, the body goes down where the feet are */
    for (float s = 0.03f; s < 5.0f; s += 0.11f) {
        char name[64];
        snprintf(name, sizeof name, "fault at %.2f s of the standing up", (double)s);
        if (fault_case(name, 1, s, kinds[(int)(s * 100.0f) & 1], &max_step))
            return 1;
        (*cases)++;
    }
    return 0;
}

int main(void)
{
    int accepted = 0;
    if (test_poses(&accepted))
        return 1;

    float jump = 0.0f, drag = 0.0f, tu = 0.0f, td = 0.0f;
    if (run("stand and sit", -1.0f, 0, &jump, &drag, &tu, &td))
        return 1;
    if (run("stand, pose, sit", -1.0f, 1, &jump, &drag, &tu, &td))
        return 1;
    /* a sit at any moment of the standing up (the rule: the sequence turns back by the way it came) */
    int n = 0;
    for (float s = 0.03f; s < 5.0f; s += 0.07f, n++) {
        char name[64];
        snprintf(name, sizeof name, "sit at %.2f s of the standing up", (double)s);
        if (run(name, s, 0, &jump, &drag, &tu, &td))
            return 1;
    }
    int fault_cases = 0;
    if (test_fault_down(&fault_cases))
        return 1;
    printf("posture: %d faults (standing, walking, standing up) go down where the feet are, with no foot lifted or dragged, and recover to a stand\n",
           fault_cases);
    printf("posture: standing up %.2f s, sitting down %.2f s; largest goal step %.4f rad (limit %.4f); largest drag %.4f mm; %d interrupted runs\n",
           (double)tu, (double)td, (double)jump, (double)(BRODY_SERVO_MAX_SPEED_RAD_S * DT), (double)drag, n);
    printf("posture: PASS\n");
    return 0;
}
