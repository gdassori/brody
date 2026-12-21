#include <math.h>
#include <string.h>

#include "brody/core.h"

const char *brody_core_version(void)
{
    return "0.0.0";
}

/* What a leg does in the sitting down after a fault, from the joints that do not answer (brody_core_in.read_mask). */
enum {
    LEG_PLAIN,         /* all answer, or femur and tibia both silent: the leg follows its foot as it is */
    LEG_OPEN_TIBIA,    /* the femur is silent: the tibia opens until the foot is clear of the floor */
    LEG_RAISE_FEMUR,   /* the tibia is silent: the femur raises until the foot is clear of the floor */
    LEG_COXA_HELD      /* only the coxa is silent: the leg works in the plane of the coxa it has */
};

/* Sub-states of standing up and sitting down. */
enum {
    SUB_ENGAGE,   /* standing up: torque on, goals from the angles read to the rest pose */
    SUB_SEQ,      /* the sequence of posture.h, forwards (standing up) or backwards (sitting down) */
    SUB_LEVEL,    /* sitting down: the pose goes back to the standing pose first */
    SUB_DOWN      /* sitting down after a fault: the body lowers where the feet are, no foot moves */
};

/* A body whose angles are within this of the belly pose with the feet at the standing reach (and nearer
 * to it than to the rest pose) stands up from there. */
#define ENGAGE_NEAR_RAD 0.3f

/* Peak speed of a smoothstep of length T over a distance D is 1.875 D / T. */
#define SMOOTHSTEP_PEAK 1.875f

static void report_leg(brody_core *c, brody_report code, int leg)
{
    if (c->n_reports < (int)(sizeof c->reports / sizeof c->reports[0])) {
        c->report_leg[c->n_reports] = leg;
        c->reports[c->n_reports++] = (int)code;
    }
}

static void report(brody_core *c, brody_report code)
{
    report_leg(c, code, -1);
}

/* The levelling is given up with the body: where the body goes to rest, to a fault or begins to sit, the pose that was
 * asked is the pose that is held, and the sequences work from it. */
static void level_reset(brody_core *c)
{
    c->trim_roll = c->trim_pitch = 0.0f;
    c->level_gave_up = 0;
}

static void rest_goals(brody_core *c)
{
    float q[BRODY_SERVO_COUNT];
    if (brody_sequence_goals(0.0f, q, NULL) == BRODY_POSTURE_OK)
        memcpy(c->goal, q, sizeof q);
}

static void neutral_feet(brody_vec3 feet[BRODY_LEG_COUNT])
{
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++)
        feet[leg] = brody_foot_place(leg, BRODY_FOOT_REACH_MM);
}

/* The foot places of a walking body, in the world frame (gait.h): the commanded twist (c->twist) goes
 * in, the 8 places come out. Returns 1 when every foot is on the floor at its neutral place and the
 * body does not move (so that a `sit` or a pose may begin, or the state may return to standing), and 0
 * while the legs step or the body moves. */
static int gait_feet(brody_core *c, float dt, brody_vec3 feet[BRODY_LEG_COUNT])
{
    return brody_gait_step(&c->gait, dt, &c->twist, feet);
}

static float max_joint_diff(const float a[BRODY_SERVO_COUNT], const float b[BRODY_SERVO_COUNT])
{
    float d = 0.0f;
    for (int i = 0; i < BRODY_SERVO_COUNT; i++)
        d = fmaxf(d, fabsf(a[i] - b[i]));
    return d;
}

/* The time of a movement of the joints by at most `d` radians with a smoothstep profile that keeps
 * its peak speed at a fraction of the no-load speed of the servo, and not less than `tmin`. */
static float move_time(float d, float tmin)
{
    float t = SMOOTHSTEP_PEAK * d / (BRODY_POSTURE_JOINT_SPEED_FRACTION * BRODY_SERVO_MAX_SPEED_RAD_S);
    return fmaxf(t, tmin);
}

static int pose_equal(const brody_pose *a, const brody_pose *b)
{
    return a->z_mm == b->z_mm && a->roll_rad == b->roll_rad && a->pitch_rad == b->pitch_rad &&
           a->yaw_rad == b->yaw_rad;
}

static void pose_lerp(brody_pose *o, const brody_pose *a, const brody_pose *b, float s)
{
    o->z_mm = a->z_mm + (b->z_mm - a->z_mm) * s;
    o->roll_rad = a->roll_rad + (b->roll_rad - a->roll_rad) * s;
    o->pitch_rad = a->pitch_rad + (b->pitch_rad - a->pitch_rad) * s;
    o->yaw_rad = a->yaw_rad + (b->yaw_rad - a->yaw_rad) * s;
}

static int angles_of(const brody_pose *p, float q[BRODY_SERVO_COUNT])
{
    brody_vec3 feet[BRODY_LEG_COUNT];
    neutral_feet(feet);
    return brody_posture_angles(p, feet, q) == BRODY_POSTURE_OK;
}

/* Start a change of pose from the present pose to `to`, already known to be fine. */
static void blend_to(brody_core *c, const brody_pose *to)
{
    float qa[BRODY_SERVO_COUNT], qb[BRODY_SERVO_COUNT];
    float d = 0.0f;
    if (angles_of(&c->pose, qa) && angles_of(to, qb))
        d = max_joint_diff(qa, qb);
    c->pose_from = c->pose;
    c->pose_to = *to;
    c->pose_t = 0.0f;
    c->pose_T = move_time(d, BRODY_POSTURE_POSE_TIME_MIN_S);
}

/* A pose is accepted if it, and four points of the way to it, pass brody_posture_check. */
static int pose_ok(const brody_core *c, const brody_pose *to)
{
    float q[BRODY_SERVO_COUNT];
    for (int i = 1; i <= 4; i++) {
        brody_pose p;
        pose_lerp(&p, &c->pose, to, brody_smoothstep(0.25f * (float)i));
        if (brody_posture_check(&p, q) != BRODY_POSTURE_OK)
            return 0;
    }
    return 1;
}

/* The time of the sequence at which the body has risen: all feet at the standing reach on the floor,
 * the belly down. Below it the sequence only moves feet that are in the air. */
static float rise_start(void)
{
    return brody_sequence_duration() - BRODY_POSTURE_RISE_TIME_S;
}

/* A foot of the sequence counts as in the air when its goal is this far above the floor, millimetres (the floor
 * model touches within 1 mm). */
#define AIR_CLEAR_MM 2.0f

/* The feet that carry nothing, for the body to take the zero of their pressure sensors (core.h, air_mask). */
static unsigned air_mask(const brody_core *c)
{
    const unsigned all = (1u << BRODY_LEG_COUNT) - 1u;
    unsigned air = 0;
    switch (c->state) {
    case BRODY_STATE_REST:
    case BRODY_STATE_FAULT:
        return all;   /* on the belly */
    case BRODY_STATE_STANDING_UP:
    case BRODY_STATE_SITTING_DOWN:
        if (c->sub == SUB_ENGAGE)
            return all;
        if (c->sub == SUB_SEQ && c->seq_u < rise_start()) {
            /* the body lies on its belly: only the feet that are lifted are known to carry nothing */
            for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
                brody_leg_points pts;
                if (brody_leg_fk(leg, &c->goal[BRODY_JOINTS_PER_LEG * leg], &pts) == BRODY_KIN_OK &&
                    brody_sequence_height(c->seq_u) + pts.foot.z > AIR_CLEAR_MM)
                    air |= 1u << leg;
            }
            return air;
        }
        break;
    default:
        break;
    }
    return ~brody_gait_feet_down(&c->gait) & all;
}

/* ---- the sitting down after a fault, with a joint that does not answer ----------------------------------
 * A silent joint holds its last angle. Lowering the body on feet that stay where they are would hang it on
 * the foot of a leg whose femur holds: the other legs give way and the body turns about that foot. So the
 * leg takes its foot off the floor with the joint that still answers, first; then the body goes down. */

/* Height of the foot above the femur axis, in the plane of the leg (kin.h). */
static float foot_height(float femur, float tibia)
{
    return BRODY_LEG_FEMUR_MM * sinf(femur) + BRODY_LEG_TIBIA_MM * sinf(femur + tibia);
}

/* The angle of the joint `joint` (femur or tibia; both raise the foot when they increase) that puts the foot at
 * BRODY_POSTURE_STUCK_FOOT_CLEARANCE_MM above the floor when the belly is on it, going from `from` towards the upper
 * limit of the joint and no further than needed. If the limit is not enough: the angle of the greatest height. */
static float clear_angle(int joint, float fixed, float from)
{
    const float need = BRODY_POSTURE_STUCK_FOOT_CLEARANCE_MM - BRODY_REST_FEMUR_AXIS_HEIGHT_MM;
    const float step = 0.005f, top = brody_joint_limit_rad[joint][1];
    float best = from, best_h = -1e9f;
    for (float a = from;; a += step) {
        a = fminf(a, top);
        float h = joint == BRODY_JOINT_TIBIA ? foot_height(fixed, a) : foot_height(a, fixed);
        if (h >= need)
            return a;
        if (h > best_h) {
            best_h = h;
            best = a;
        }
        if (a >= top)
            return best;
    }
}

/* Decide, from the joints that did not answer in this period, what each leg does. */
static void plan_fault_legs(brody_core *c, const brody_core_in *in)
{
    float d_max = 0.0f;
    c->silent = 0;
    c->clearing = 0;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++)
        c->leg_mode[leg] = LEG_PLAIN;
    if (!in)
        return;
    c->silent = ~in->read_mask & BRODY_READ_ALL;
    memcpy(c->held, in->angle_rad, sizeof c->held);
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        uint32_t bits = (c->silent >> (3 * leg)) & 7u;
        const float *q = &in->angle_rad[3 * leg];
        if (!isfinite(q[0]) || !isfinite(q[1]) || !isfinite(q[2]))
            continue;
        if ((bits & 2u) && !(bits & 4u)) {
            c->leg_mode[leg] = LEG_OPEN_TIBIA;
            c->clear_from[leg] = q[2];
            c->clear_to[leg] = clear_angle(BRODY_JOINT_TIBIA, q[1], q[2]);
        } else if ((bits & 4u) && !(bits & 2u)) {
            c->leg_mode[leg] = LEG_RAISE_FEMUR;
            c->clear_from[leg] = q[1];
            c->clear_to[leg] = clear_angle(BRODY_JOINT_FEMUR, q[2], q[1]);
        } else if (bits == 1u) {
            c->leg_mode[leg] = LEG_COXA_HELD;
        }
        if (c->leg_mode[leg] == LEG_OPEN_TIBIA || c->leg_mode[leg] == LEG_RAISE_FEMUR)
            d_max = fmaxf(d_max, fabsf(c->clear_to[leg] - c->clear_from[leg]));
    }
    if (d_max > 0.0f) {
        c->clearing = 1;
        c->clear_stage = 0;
        c->clear_t = 0.0f;
        c->clear_T = move_time(d_max, BRODY_POSTURE_POSE_TIME_MIN_S);
    }
}

/* Over the goals of the lowering: the silent joints get their held angle (the servo never hears the goal, and
 * nothing jumps when it answers again), a leg with a silent femur or tibia moves the other one to clear the foot, and
 * a leg with a silent coxa puts its foot in the plane of the coxa it has. */
static void apply_silent_legs(brody_core *c, const brody_vec3 feet[BRODY_LEG_COUNT])
{
    float s = c->clear_T > 0.0f ? brody_smoothstep(fminf(c->clear_t / c->clear_T, 1.0f)) : 1.0f;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        float *g = &c->goal[3 * leg];
        float v = c->clear_from[leg] + (c->clear_to[leg] - c->clear_from[leg]) * s;
        if (c->leg_mode[leg] == LEG_OPEN_TIBIA) {
            g[2] = v;
        } else if (c->leg_mode[leg] == LEG_RAISE_FEMUR) {
            g[1] = v;
        } else if (c->leg_mode[leg] == LEG_COXA_HELD) {
            const brody_leg_params *lp = &brody_legs[leg];
            float side = lp->mount_y_mm > 0.0f ? 1.0f : -1.0f, held = c->held[3 * leg];
            brody_vec3 f = brody_world_to_body(&c->pose, feet[leg]);
            float a = lp->mount_angle_rad + g[0];   /* the direction the plan gave the leg */
            float r = (f.x - lp->mount_x_mm) * sinf(a) + (f.y - lp->mount_y_mm) * side * cosf(a);
            float b = lp->mount_angle_rad + held;
            brody_vec3 t = { lp->mount_x_mm + r * sinf(b), lp->mount_y_mm + side * r * cosf(b), f.z };
            float q[3];
            if (brody_leg_ik(leg, &t, q) == BRODY_KIN_OK) {
                g[1] = q[1];
                g[2] = q[2];
            }
        }
        for (int j = 0; j < 3; j++)
            if ((c->silent >> (3 * leg + j)) & 1u)
                g[j] = c->held[3 * leg + j];
    }
}

static void to_fault(brody_core *c)
{
    c->state = BRODY_STATE_FAULT;
    c->torque = 0;
    level_reset(c);
    c->want_stand = c->pending_sit = 0;
    c->twist = (brody_twist){ 0.0f, 0.0f, 0.0f };
    c->pose_T = 0.0f;
}

static void to_rest(brody_core *c)
{
    brody_gait_init(&c->gait);
    c->pending_pose = 0;
    c->state = BRODY_STATE_REST;
    c->torque = 0;
    level_reset(c);
    c->pending_sit = c->then_fault = 0;
    c->twist = (brody_twist){ 0.0f, 0.0f, 0.0f };
    c->pose_T = 0.0f;
    rest_goals(c);
}

/* Begin to sit down from a standing or walking body (the feet are at their places). */
static void begin_sit(brody_core *c)
{
    brody_pose std = brody_pose_standing();
    c->state = BRODY_STATE_SITTING_DOWN;
    c->pending_sit = 0;
    level_reset(c);
    c->seq_floor = 0.0f;
    c->twist = (brody_twist){ 0.0f, 0.0f, 0.0f };
    c->seq_dir = -1.0f;
    if (pose_equal(&c->pose, &std) && c->pose_T == 0.0f) {
        c->sub = SUB_SEQ;
        c->seq_u = brody_sequence_duration();
        c->seq_rate = 0.0f;
    } else {
        c->sub = SUB_LEVEL;   /* the pose goes back to the standing pose, then the sequence */
        blend_to(c, &std);
    }
}

/* Sit down from a standing or walking body. If the feet are not at their neutral places (after a quick
 * stop, or while a step is on), the gait first brings them back, and the sitting down begins when it
 * says so (`pending_sit`). */
static void go_sit(brody_core *c)
{
    if (brody_gait_at_neutral(&c->gait)) {
        begin_sit(c);
        return;
    }
    c->state = BRODY_STATE_WALKING;
    c->pending_sit = 1;
    c->pending_pose = 0;
    c->twist = (brody_twist){ 0.0f, 0.0f, 0.0f };
}

/* Sit down after a fault from a standing or walking body, or one that is levelling: the body stops (the
 * feet in the air go down where they are), then it lowers onto its belly with every foot where it is on
 * the floor. No foot is lifted or moved sideways; the feet are not walked home. */
static void fault_down(brody_core *c)
{
    brody_gait_quick_stop(&c->gait);
    c->state = BRODY_STATE_SITTING_DOWN;
    c->sub = SUB_DOWN;
    level_reset(c);
    c->then_fault = 1;
    c->pending_sit = c->pending_pose = 0;
    c->twist = (brody_twist){ 0.0f, 0.0f, 0.0f };
    c->pose_T = 0.0f;       /* a levelling stops where it is */
    c->down_plan = 1;       /* the next step knows which joints answer: it plans the legs, then the lowering */
    c->clearing = 0;
}

/* Sit down, or go to the fault if `then_fault`, from any state in which the body is up or rising. */
static void sit_or_fault(brody_core *c, int then_fault)
{
    switch (c->state) {
    case BRODY_STATE_REST:
        if (then_fault)
            to_fault(c);
        break;
    case BRODY_STATE_STANDING_UP:
        if (c->sub == SUB_ENGAGE) {   /* nothing has moved yet: the belly is on the floor */
            if (then_fault)
                to_fault(c);
            else
                to_rest(c);
        } else {
            /* the sequence turns back by the way it came (feet are never dragged), after a ramp; after a
             * fault, if the body has begun to rise, it goes down only to the belly with the feet at the
             * standing reach: no foot is lifted */
            c->state = BRODY_STATE_SITTING_DOWN;
            c->then_fault = c->then_fault || then_fault;
            c->seq_dir = -1.0f;
            c->seq_floor = then_fault && c->seq_u > rise_start() ? rise_start() : 0.0f;
        }
        break;
    case BRODY_STATE_STANDING:
        if (then_fault)
            fault_down(c);
        else
            go_sit(c);
        break;
    case BRODY_STATE_WALKING:
        if (then_fault) {
            fault_down(c);
        } else {
            c->pending_sit = 1;   /* the gait first brings every foot to its place */
            c->pending_pose = 0;
            c->twist = (brody_twist){ 0.0f, 0.0f, 0.0f };
        }
        break;
    case BRODY_STATE_SITTING_DOWN:
        if (!then_fault || c->then_fault)
            break;
        c->then_fault = 1;
        if (c->sub == SUB_LEVEL)
            fault_down(c);   /* the feet are at their places: lower from the pose it has */
        else if (c->sub == SUB_SEQ && c->seq_u > rise_start())
            c->seq_floor = rise_start();   /* stop with the belly down, feet at the standing reach */
        break;
    case BRODY_STATE_FAULT:
        break;
    }
}

static int twist_finite(const brody_twist *t)
{
    return isfinite(t->vx_mm_s) && isfinite(t->vy_mm_s) && isfinite(t->wz_rad_s);
}

static int twist_zero(const brody_twist *t)
{
    return t->vx_mm_s == 0.0f && t->vy_mm_s == 0.0f && t->wz_rad_s == 0.0f;
}

static void to_standing(brody_core *c)
{
    c->state = BRODY_STATE_STANDING;
    c->pending_sit = 0;
    c->twist = (brody_twist){ 0.0f, 0.0f, 0.0f };
    c->idle_t = 0.0f;
}

/* The body stops at once, the feet in the air go down where they are (goal G7), and the state is
 * standing; a sit that waits for the feet stays, and the gait then brings them back first. */
static void quick_stop(brody_core *c)
{
    brody_gait_quick_stop(&c->gait);
    c->pending_pose = 0;
    if (c->pending_sit)
        return;
    to_standing(c);
}

int brody_core_set_gait(brody_core *c, brody_gait_kind kind)
{
    if (!c || (kind != BRODY_GAIT_TETRAPOD && kind != BRODY_GAIT_WAVE))
        return 0;
    if (c->state != BRODY_STATE_REST && c->state != BRODY_STATE_STANDING)
        return 0;
    c->gait.kind = kind;
    return 1;
}

void brody_core_init(brody_core *c)
{
    memset(c, 0, sizeof *c);
    brody_gait_init(&c->gait);
    c->state = BRODY_STATE_REST;
    c->idle_timeout_s = BRODY_POSTURE_IDLE_TIMEOUT_S;
    c->pose = brody_pose_rest();
    c->seq_dir = 1.0f;
    rest_goals(c);
}

/* The table of the transitions of the design, row by row, is in test/states_test.c. Where the table
 * is silent the rules are in the comments below and in core/README.md. */
brody_event_result brody_core_event(brody_core *c, const brody_event *ev)
{
    if (!c || !ev)
        return BRODY_EVR_REFUSED;
    brody_state s = c->state;
    switch (ev->kind) {
    case BRODY_EV_STAND:
        if (s == BRODY_STATE_REST) {
            c->want_stand = 1;   /* starts at the next step, which has the angles */
            return BRODY_EVR_ACCEPTED;
        }
        if (s == BRODY_STATE_FAULT) {
            report(c, BRODY_REPORT_STAND_REFUSED);
            return BRODY_EVR_REFUSED;
        }
        return BRODY_EVR_IGNORED;   /* already up or rising; during sitting down: finish first */

    case BRODY_EV_SIT:
        if (s == BRODY_STATE_REST) {
            c->want_stand = 0;
            return BRODY_EVR_IGNORED;
        }
        if (s == BRODY_STATE_FAULT) {
            if (c->cause_active || c->tip_active) {
                report(c, BRODY_REPORT_SIT_REFUSED);
                return BRODY_EVR_REFUSED;
            }
            to_rest(c);
            return BRODY_EVR_ACCEPTED;
        }
        if (s == BRODY_STATE_SITTING_DOWN)
            return BRODY_EVR_IGNORED;
        sit_or_fault(c, 0);
        return BRODY_EVR_ACCEPTED;

    case BRODY_EV_STOP:
    case BRODY_EV_TWIST_TIMEOUT:
        if (s != BRODY_STATE_WALKING)
            return BRODY_EVR_IGNORED;
        quick_stop(c);
        return BRODY_EVR_ACCEPTED;

    case BRODY_EV_TWIST:
        if (!twist_finite(&ev->twist))
            return BRODY_EVR_REFUSED;
        if (s == BRODY_STATE_STANDING) {
            if (twist_zero(&ev->twist))
                return BRODY_EVR_IGNORED;
            c->state = BRODY_STATE_WALKING;
            c->twist = ev->twist;
            c->idle_t = 0.0f;
            return BRODY_EVR_ACCEPTED;
        }
        if (s == BRODY_STATE_WALKING) {
            if (c->pending_sit)
                return BRODY_EVR_IGNORED;   /* a sit is waiting for the feet: it wins */
            if (!twist_zero(&ev->twist))
                c->pending_pose = 0;   /* a twist replaces a pose that waits for the feet */
            c->twist = ev->twist;   /* a zero twist: the gait finishes its steps, then the state is standing */
            return BRODY_EVR_ACCEPTED;
        }
        return BRODY_EVR_IGNORED;

    case BRODY_EV_POSE: {
        brody_pose to = ev->pose;
        to.roll_rad += c->trim_roll;   /* what the levelling has added stays on top of the pose that is asked */
        to.pitch_rad += c->trim_pitch;
        if (s != BRODY_STATE_STANDING || !pose_ok(c, &to)) {
            report(c, BRODY_REPORT_POSE_REFUSED);
            return BRODY_EVR_REFUSED;   /* the previous pose stays */
        }
        c->idle_t = 0.0f;
        if (brody_gait_at_neutral(&c->gait)) {
            blend_to(c, &to);
        } else {   /* the feet are not at their places (after a quick stop): they come back first */
            c->pose_req = to;
            c->pending_pose = 1;
            c->state = BRODY_STATE_WALKING;
            c->twist = (brody_twist){ 0.0f, 0.0f, 0.0f };
        }
        return BRODY_EVR_ACCEPTED;
    }

    case BRODY_EV_LINK_LOST:
    case BRODY_EV_BATTERY_LOW:
        if (s == BRODY_STATE_REST || s == BRODY_STATE_SITTING_DOWN || s == BRODY_STATE_FAULT)
            return BRODY_EVR_IGNORED;
        report(c, ev->kind == BRODY_EV_LINK_LOST ? BRODY_REPORT_LINK_LOST : BRODY_REPORT_BATTERY_LOW);
        sit_or_fault(c, 0);
        return BRODY_EVR_ACCEPTED;

    case BRODY_EV_EDGE:
        if (s != BRODY_STATE_WALKING)
            return BRODY_EVR_IGNORED;
        report(c, BRODY_REPORT_EDGE);
        quick_stop(c);
        return BRODY_EVR_ACCEPTED;

    case BRODY_EV_SERVO_FAULT:
    case BRODY_EV_BUS_FAULT:
        c->cause_active = 1;
        report(c, ev->kind == BRODY_EV_SERVO_FAULT ? BRODY_REPORT_SERVO_FAULT : BRODY_REPORT_BUS_FAULT);
        sit_or_fault(c, 1);
        return BRODY_EVR_ACCEPTED;

    case BRODY_EV_TIPPED:
        c->cause_active = 1;
        report(c, BRODY_REPORT_TIPPED);
        if (s != BRODY_STATE_FAULT)
            to_fault(c);   /* torque off at once, whatever the state */
        return BRODY_EVR_ACCEPTED;

    case BRODY_EV_FAULT_CLEARED:
        if (!c->cause_active)
            return BRODY_EVR_IGNORED;
        c->cause_active = 0;
        return BRODY_EVR_ACCEPTED;

    case BRODY_EV_NONE:
    default:
        return BRODY_EVR_REFUSED;
    }
}

/* One step of the sequence of posture.h, with the speed of its time ramped (a turn-back is smooth). */
static void seq_step(brody_core *c, float dt)
{
    float dr = dt / BRODY_POSTURE_REVERSE_RAMP_TIME_S;
    if (c->seq_rate < c->seq_dir)
        c->seq_rate = fminf(c->seq_rate + dr, c->seq_dir);
    else if (c->seq_rate > c->seq_dir)
        c->seq_rate = fmaxf(c->seq_rate - dr, c->seq_dir);
    float total = brody_sequence_duration();
    c->seq_u += c->seq_rate * dt;
    if (c->seq_u > total)
        c->seq_u = total;
    if (c->seq_u < c->seq_floor)
        c->seq_u = c->seq_floor;
    float q[BRODY_SERVO_COUNT];
    if (brody_sequence_goals(c->seq_u, q, NULL) == BRODY_POSTURE_OK)
        memcpy(c->goal, q, sizeof q);
}

static void pose_step(brody_core *c, float dt)
{
    if (c->pose_T > 0.0f) {
        c->pose_t += dt;
        if (c->pose_t >= c->pose_T) {
            c->pose = c->pose_to;
            c->pose_T = 0.0f;
        } else {
            pose_lerp(&c->pose, &c->pose_from, &c->pose_to, brody_smoothstep(c->pose_t / c->pose_T));
        }
    }
}

static void hold_pose_goals(brody_core *c, const brody_vec3 feet[BRODY_LEG_COUNT])
{
    float q[BRODY_SERVO_COUNT];
    if (brody_posture_angles(&c->pose, feet, q) == BRODY_POSTURE_OK)
        memcpy(c->goal, q, sizeof q);
}

/* ---- What the senses make the core do (task 2.19, design D13 points 3 to 5) --------------------------------
 * With no senses (`in` null, or `have` zero) none of this runs and the core is what it was before them. A reading
 * older than its stale time is not used. */

static int imu_fresh(const brody_core_in *in)
{
    return in && (in->senses.have & BRODY_CORE_SENSE_IMU) && in->senses.imu_age_s <= BRODY_BALANCE_IMU_STALE_TIME_S;
}

/* The turned-over rule: an attitude beyond the limit for the time is a fault of its own kind, at any state, torque off
 * at once. It clears when the body has been within the clear limit for a time; the fault is then left as the others
 * are, by a `sit`. A reading that is not fresh is no reading: the time starts again, and the staleness is reported once. */
static void tipped_rule(brody_core *c, float dt, const brody_core_in *in)
{
    int have = in && (in->senses.have & BRODY_CORE_SENSE_IMU);
    if (have && !imu_fresh(in)) {
        if (!c->imu_stale_reported) {
            c->imu_stale_reported = 1;
            report(c, BRODY_REPORT_IMU_STALE);
        }
        c->tip_t = c->tip_clear_t = 0.0f;
        return;
    }
    c->imu_stale_reported = 0;
    if (!have) {
        c->tip_t = c->tip_clear_t = 0.0f;
        return;
    }
    float worst = fmaxf(fabsf(in->senses.roll_rad), fabsf(in->senses.pitch_rad));
    if (!isfinite(worst))
        return;
    if (worst > BRODY_BALANCE_TIPPED_LIMIT_RAD) {
        c->tip_clear_t = 0.0f;
        c->tip_t += dt;
        if (c->tip_t >= BRODY_BALANCE_TIPPED_TIME_S - 1e-4f && !c->tip_active) {
            c->tip_active = 1;
            report(c, BRODY_REPORT_TIPPED);
            if (c->state != BRODY_STATE_FAULT)
                to_fault(c);
        }
    } else {
        c->tip_t = 0.0f;
        if (c->tip_active && worst <= BRODY_BALANCE_TIPPED_CLEAR_LIMIT_RAD) {
            c->tip_clear_t += dt;
            if (c->tip_clear_t >= BRODY_BALANCE_TIPPED_CLEAR_TIME_S - 1e-4f)
                c->tip_active = 0;
        } else {
            c->tip_clear_t = 0.0f;
        }
    }
}

/* A foot that the core holds in stance, whose trusted sensor says no touch for the time: reported once for each occurrence
 * (until the foot touches again, or is lifted). Nothing is done about it (design D13 point 5). */
static void foot_no_floor_rule(brody_core *c, float dt, const brody_core_in *in)
{
    int stance = c->state == BRODY_STATE_STANDING || c->state == BRODY_STATE_WALKING;
    int fresh = in && (in->senses.have & BRODY_CORE_SENSE_FEET) && in->senses.feet_age_s <= BRODY_BALANCE_FEET_STALE_TIME_S;
    unsigned air = stance && fresh ? air_mask(c) : 0u;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        if (!stance || !fresh || ((air >> leg) & 1u) || !in->senses.trusted[leg] || in->senses.touch[leg]) {
            c->nofloor_t[leg] = 0.0f;
            c->nofloor_reported[leg] = 0;
            continue;
        }
        c->nofloor_t[leg] += dt;
        if (c->nofloor_t[leg] >= BRODY_BALANCE_FOOT_NO_FLOOR_TIME_S - 1e-4f && !c->nofloor_reported[leg]) {
            c->nofloor_reported[leg] = 1;
            report_leg(c, BRODY_REPORT_FOOT_NO_FLOOR, leg);
        }
    }
}

/* What the legs feel, for the reflexes of the gait (gait.h, "The legs on uneven ground"): the touch of the feet, if the
 * sample is recent. Without it the gait is what it was. */
static void feel_feed(brody_core *c, const brody_core_in *in)
{
    int fresh = in && (in->senses.have & BRODY_CORE_SENSE_FEET) && in->senses.feet_age_s <= BRODY_BALANCE_FEET_STALE_TIME_S;
    brody_gait_feel(&c->gait, fresh, fresh ? in->senses.touch : NULL, fresh ? in->senses.trusted : NULL);
}

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

/* Level on a slope, standing. A slow loop: the sensed attitude, less the attitude that was asked (the pose asked is the
 * pose the body keeps, on top of level), is the error; the posture turns against it, an axis at a time past a dead band,
 * at a rate that is limited, and never past what the posture allows (brody_posture_check, and `level_max`). No foot
 * moves: only the pose does, over the feet where they stand. If a step is not allowed and the body is still further
 * from level than the tolerance, the levelling reports it once and holds what it has. Returns 1 while it moves. */
static int level_step(brody_core *c, float dt, const brody_core_in *in)
{
    if (!imu_fresh(in))
        return 0;
    float err[2] = { in->senses.roll_rad - (c->pose.roll_rad - c->trim_roll),
                     in->senses.pitch_rad - (c->pose.pitch_rad - c->trim_pitch) };
    if (!isfinite(err[0]) || !isfinite(err[1]))
        return 0;
    if (fabsf(err[0]) <= BRODY_BALANCE_LEVEL_TOLERANCE_RAD && fabsf(err[1]) <= BRODY_BALANCE_LEVEL_TOLERANCE_RAD)
        c->level_gave_up = 0;
    float step[2] = { 0.0f, 0.0f }, rate = BRODY_BALANCE_LEVEL_RATE_RAD_S * dt;
    int want = 0;
    for (int i = 0; i < 2; i++) {
        if (fabsf(err[i]) > BRODY_BALANCE_LEVEL_DEADBAND_RAD) {
            step[i] = clampf(-BRODY_BALANCE_LEVEL_GAIN_PER_S * err[i] * dt, -rate, rate);
            want = 1;
        }
    }
    if (!want)
        return 0;
    /* both axes, or the one that can still move */
    static const int tries[3][2] = { { 1, 1 }, { 1, 0 }, { 0, 1 } };
    for (int t = 0; t < 3; t++) {
        brody_pose p = c->pose;
        float tr = c->trim_roll + (tries[t][0] ? step[0] : 0.0f), tp = c->trim_pitch + (tries[t][1] ? step[1] : 0.0f);
        float q[BRODY_SERVO_COUNT];
        if ((tries[t][0] && step[0] == 0.0f) || (tries[t][1] && step[1] == 0.0f))
            continue;
        if (fabsf(tr) > BRODY_BALANCE_LEVEL_MAX_RAD || fabsf(tp) > BRODY_BALANCE_LEVEL_MAX_RAD)
            continue;
        p.roll_rad += tr - c->trim_roll;
        p.pitch_rad += tp - c->trim_pitch;
        if (brody_posture_check(&p, q) != BRODY_POSTURE_OK)
            continue;
        c->pose = p;
        c->trim_roll = tr;
        c->trim_pitch = tp;
        return 1;
    }
    if ((fabsf(err[0]) > BRODY_BALANCE_LEVEL_TOLERANCE_RAD || fabsf(err[1]) > BRODY_BALANCE_LEVEL_TOLERANCE_RAD) &&
        !c->level_gave_up) {
        c->level_gave_up = 1;
        report(c, BRODY_REPORT_LEVEL_LIMIT);
    }
    return 0;
}

void brody_core_step(brody_core *c, float dt, const brody_core_in *in, brody_core_out *out)
{
    if (!(dt > 0.0f) || !isfinite(dt))
        dt = 0.0f;
    brody_vec3 feet[BRODY_LEG_COUNT];
    int moving = 0;

    tipped_rule(c, dt, in);
    foot_no_floor_rule(c, dt, in);
    feel_feed(c, in);

    switch (c->state) {
    case BRODY_STATE_REST:
        if (c->want_stand) {
            c->want_stand = 0;
            int ok = in && in->valid;
            for (int i = 0; ok && i < BRODY_SERVO_COUNT; i++)
                ok = isfinite(in->angle_rad[i]);
            if (!ok) {
                report(c, BRODY_REPORT_STAND_REFUSED);   /* does not start; torque stays off */
                break;
            }
            float rest[BRODY_SERVO_COUNT];
            if (brody_sequence_goals(0.0f, rest, NULL) != BRODY_POSTURE_OK)
                break;
            /* a body that lies on its belly with its feet at the standing reach (after a fault) is taken
             * to that pose, and the sequence begins at the rise: no foot is dragged to the rest reach */
            float down[BRODY_SERVO_COUNT];
            c->seq_start = 0.0f;
            if (brody_sequence_goals(rise_start(), down, NULL) == BRODY_POSTURE_OK &&
                max_joint_diff(in->angle_rad, down) < ENGAGE_NEAR_RAD &&
                max_joint_diff(in->angle_rad, down) < max_joint_diff(in->angle_rad, rest)) {
                memcpy(rest, down, sizeof rest);
                c->seq_start = rise_start();
            }
            memcpy(c->engage_from, in->angle_rad, sizeof c->engage_from);
            memcpy(c->engage_to, rest, sizeof c->engage_to);
            c->engage_t = 0.0f;
            c->engage_T = move_time(max_joint_diff(in->angle_rad, rest), BRODY_POSTURE_ENGAGE_TIME_MIN_S);
            c->state = BRODY_STATE_STANDING_UP;
            c->sub = SUB_ENGAGE;
            c->seq_dir = 1.0f;
            c->torque = 1;
            memcpy(c->goal, in->angle_rad, sizeof c->goal);   /* the goals equal the present angles: nothing jumps */
            moving = 1;
        }
        break;

    case BRODY_STATE_STANDING_UP:
        moving = 1;
        if (c->sub == SUB_ENGAGE) {
            c->engage_t += dt;
            float s = brody_smoothstep(c->engage_t / c->engage_T);
            for (int i = 0; i < BRODY_SERVO_COUNT; i++)
                c->goal[i] = c->engage_from[i] + (c->engage_to[i] - c->engage_from[i]) * s;
            if (c->engage_t >= c->engage_T) {
                c->sub = SUB_SEQ;
                c->seq_u = c->seq_start;
                c->seq_rate = 0.0f;
            }
        } else {
            seq_step(c, dt);
            if (c->seq_u >= brody_sequence_duration()) {
                c->pose = brody_pose_standing();
                c->pose_T = 0.0f;
                level_reset(c);
                to_standing(c);
                moving = 0;
            }
        }
        break;

    case BRODY_STATE_STANDING: {
        pose_step(c, dt);
        int landing = brody_gait_land(&c->gait, dt, feet);   /* after a quick stop; else the feet stand */
        int levelling = c->pose_T == 0.0f && !landing && level_step(c, dt, in);
        hold_pose_goals(c, feet);
        moving = c->pose_T > 0.0f || landing || levelling;
        if (!moving) {
            c->idle_t += dt;
            if (c->idle_t >= c->idle_timeout_s) {   /* standing still for too long (D3) */
                report(c, BRODY_REPORT_IDLE_TIMEOUT);
                go_sit(c);
            }
        }
        break;
    }

    case BRODY_STATE_WALKING: {
        pose_step(c, dt);
        int settled = gait_feet(c, dt, feet);
        int alarm_leg, alarm = brody_gait_alarm(&c->gait, &alarm_leg);
        hold_pose_goals(c, feet);
        moving = 1;
        if (alarm) {   /* a foot met something it could not get over, or found no floor: the walk stops (D14 points 3 and 4) */
            report_leg(c, BRODY_REPORT_EDGE, alarm_leg);
            quick_stop(c);
        } else if (settled) {
            if (c->pending_sit) {
                begin_sit(c);
            } else {
                int pose = c->pending_pose;
                to_standing(c);   /* the zero twist is done: every foot is at its place */
                if (pose) {
                    c->pending_pose = 0;
                    blend_to(c, &c->pose_req);
                }
                moving = c->pose_T > 0.0f;
            }
        }
        break;
    }

    case BRODY_STATE_SITTING_DOWN:
        moving = 1;
        if (c->sub == SUB_LEVEL) {
            pose_step(c, dt);
            neutral_feet(feet);
            hold_pose_goals(c, feet);
            if (c->pose_T == 0.0f) {
                c->sub = SUB_SEQ;
                c->seq_u = brody_sequence_duration();
                c->seq_rate = 0.0f;
            }
        } else if (c->sub == SUB_DOWN) {
            brody_pose rest = brody_pose_rest();
            if (c->down_plan) {
                c->down_plan = 0;
                plan_fault_legs(c, in);
                if (!c->clearing)
                    blend_to(c, &rest);
            }
            pose_step(c, dt);
            int landing = brody_gait_land(&c->gait, dt, feet);   /* the feet that were in the air finish going down */
            hold_pose_goals(c, feet);
            if (c->clearing && c->clear_stage == 0 && !landing) {   /* every foot is down: the body rises a little on the others, so */
                brody_pose up = c->pose;                            /* that the foot held by its femur leaves the floor straight up */
                up.z_mm += BRODY_POSTURE_STUCK_FOOT_LIFT_MM;
                blend_to(c, &up);
                c->clear_stage = 1;
            } else if (c->clearing && c->clear_stage == 1 && c->pose_T == 0.0f) {
                c->clear_stage = 2;   /* the body is up and the others carry it: the leg opens */
            } else if (c->clearing && c->clear_stage == 2) {
                c->clear_t += dt;
                if (c->clear_t >= c->clear_T) {
                    c->clear_t = c->clear_T;
                    c->clearing = 0;
                    blend_to(c, &rest);   /* the feet are clear: the body goes down */
                }
            }
            apply_silent_legs(c, feet);
            if (!c->clearing && c->pose_T == 0.0f) {   /* belly on the floor, feet where they were: torque off */
                c->height_mm = c->pose.z_mm;
                to_fault(c);
                moving = 0;
            }
        } else {
            seq_step(c, dt);
            if (c->seq_u <= c->seq_floor) {   /* belly on the floor: torque off */
                c->height_mm = brody_sequence_height(c->seq_u);
                if (c->then_fault)
                    to_fault(c);
                else
                    to_rest(c);
                moving = 0;
            }
        }
        break;

    case BRODY_STATE_FAULT:
        break;   /* torque off, goals held */
    }

    memcpy(out->goal_rad, c->goal, sizeof out->goal_rad);
    out->torque = c->torque;
    out->state = c->state;
    out->moving = moving;
    out->pose = c->pose;
    if (c->state == BRODY_STATE_REST || (c->state == BRODY_STATE_STANDING_UP && c->sub == SUB_ENGAGE))
        c->height_mm = BRODY_REST_FEMUR_AXIS_HEIGHT_MM;
    else if (c->state == BRODY_STATE_STANDING_UP || (c->state == BRODY_STATE_SITTING_DOWN && c->sub == SUB_SEQ))
        c->height_mm = brody_sequence_height(c->seq_u);
    else if (c->state != BRODY_STATE_FAULT)
        c->height_mm = c->pose.z_mm;   /* standing, walking, levelling; a fault holds the last height */
    out->height_mm = c->height_mm;
    out->level_roll_rad = c->trim_roll;
    out->level_pitch_rad = c->trim_pitch;
    out->air_mask = air_mask(c);
    out->pose.z_mm = c->height_mm;   /* in a sequence the pose is flat at the height of the sequence */
    out->report = BRODY_REPORT_NONE;
    out->report_leg = -1;
    if (c->n_reports > 0) {
        out->report = (brody_report)c->reports[0];
        out->report_leg = c->report_leg[0];
        c->n_reports--;
        memmove(c->reports, c->reports + 1, (size_t)c->n_reports * sizeof c->reports[0]);
        memmove(c->report_leg, c->report_leg + 1, (size_t)c->n_reports * sizeof c->report_leg[0]);
    }
}
