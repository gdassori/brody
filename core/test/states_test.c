#include <math.h>
#include <stdio.h>
#include <string.h>

#include "brody/core.h"
#include "brody/params.h"

#define CHECK(cond, ...)                                   \
    do {                                                   \
        if (!(cond)) {                                     \
            printf("states: FAIL (line %d): ", __LINE__);  \
            printf(__VA_ARGS__);                           \
            printf("\n");                                  \
            return 1;                                      \
        }                                                  \
    } while (0)

static const float DT = BRODY_CONTROL_PERIOD_MS / 1000.0f;

/* The core with a perfect servo under it: the angles read are the goals of the last step. */
typedef struct {
    brody_core c;
    brody_core_in in;
    brody_core_out out;
} rig;

static void rig_init(rig *r)
{
    brody_core_init(&r->c);
    memset(&r->in, 0, sizeof r->in);
    memcpy(r->in.angle_rad, r->c.goal, sizeof r->in.angle_rad);
    r->in.valid = 1;
    r->in.read_mask = BRODY_READ_ALL;
    memset(&r->out, 0, sizeof r->out);
}

static void rig_step(rig *r, int n)
{
    for (int i = 0; i < n; i++) {
        brody_core_step(&r->c, DT, &r->in, &r->out);
        memcpy(r->in.angle_rad, r->out.goal_rad, sizeof r->in.angle_rad);
    }
}

static brody_event_result send(rig *r, brody_event_kind k)
{
    brody_event ev;
    memset(&ev, 0, sizeof ev);
    ev.kind = k;
    return brody_core_event(&r->c, &ev);
}

static brody_event_result send_twist(rig *r, float vx, float vy, float wz)
{
    brody_event ev;
    memset(&ev, 0, sizeof ev);
    ev.kind = BRODY_EV_TWIST;
    ev.twist.vx_mm_s = vx;
    ev.twist.vy_mm_s = vy;
    ev.twist.wz_rad_s = wz;
    return brody_core_event(&r->c, &ev);
}

static brody_event_result send_pose(rig *r, float z, float roll, float pitch, float yaw)
{
    brody_event ev;
    memset(&ev, 0, sizeof ev);
    ev.kind = BRODY_EV_POSE;
    ev.pose.z_mm = z;
    ev.pose.roll_rad = roll;
    ev.pose.pitch_rad = pitch;
    ev.pose.yaw_rad = yaw;
    return brody_core_event(&r->c, &ev);
}

/* Run until the state is one that does not change by itself (or for at most 12 s). */
static void settle(rig *r)
{
    for (int i = 0; i < 600; i++) {
        brody_state s = r->c.state;
        /* walking with a twist goes on; with a zero twist (or a sit or a pose waiting) the legs finish their steps first */
        int walks_on = s == BRODY_STATE_WALKING && (r->c.twist.vx_mm_s != 0.0f || r->c.twist.vy_mm_s != 0.0f ||
                                                    r->c.twist.wz_rad_s != 0.0f);
        if ((s == BRODY_STATE_REST || s == BRODY_STATE_STANDING || walks_on || s == BRODY_STATE_FAULT) &&
            !r->c.want_stand && !r->c.pending_sit)
            return;
        rig_step(r, 1);
    }
}

static const char *state_name(brody_state s)
{
    static const char *n[] = { "rest", "standing up", "standing", "walking", "sitting down", "fault" };
    return (int)s >= 0 && (int)s < 6 ? n[(int)s] : "?";
}

typedef enum { AT_REST, AT_UP, AT_STANDING, AT_WALKING, AT_DOWN, AT_FAULT } where;

static int go(rig *r, where w)
{
    rig_init(r);
    if (w == AT_REST)
        return 0;
    if (w == AT_FAULT) {
        send(r, BRODY_EV_TIPPED);
        rig_step(r, 1);
        return r->c.state == BRODY_STATE_FAULT ? 0 : 1;
    }
    send(r, BRODY_EV_STAND);
    if (w == AT_UP) {
        rig_step(r, 100);   /* 2 s: in the sequence, a foot of bus A is in the air or just down */
        return r->c.state == BRODY_STATE_STANDING_UP ? 0 : 1;
    }
    settle(r);
    if (r->c.state != BRODY_STATE_STANDING)
        return 1;
    if (w == AT_WALKING) {
        send_twist(r, 50.0f, 0.0f, 0.0f);
        rig_step(r, 1);
        return r->c.state == BRODY_STATE_WALKING ? 0 : 1;
    }
    if (w == AT_DOWN) {
        send(r, BRODY_EV_SIT);
        rig_step(r, 50);
        return r->c.state == BRODY_STATE_SITTING_DOWN ? 0 : 1;
    }
    return 0;
}

/* ---- the matrix: every event in every state ---------------------------------------------- */

typedef struct {
    const char *name;
    int kind;               /* a brody_event_kind, or one of the specials below */
    brody_event_result result[6];       /* per state: rest, up, standing, walking, down, fault */
    brody_state settled[6];             /* the state after the event and 12 s */
    brody_report report[6];             /* the report of the first step after the event */
} row;

enum { K_TWIST_NZ = 100, K_TWIST_ZERO, K_POSE_GOOD, K_POSE_BAD, K_SIT_CLEARED };

#define A BRODY_EVR_ACCEPTED
#define I BRODY_EVR_IGNORED
#define X BRODY_EVR_REFUSED
#define R BRODY_STATE_REST
#define U BRODY_STATE_STANDING_UP
#define S BRODY_STATE_STANDING
#define W BRODY_STATE_WALKING
#define D BRODY_STATE_SITTING_DOWN
#define F BRODY_STATE_FAULT
#define N BRODY_REPORT_NONE

static const row rows[] = {
    /* name        kind                   results                  settled                  report of the first step */
    { "stand", BRODY_EV_STAND,
      { A, I, I, I, I, X }, { S, S, S, W, R, F }, { N, N, N, N, N, BRODY_REPORT_STAND_REFUSED } },
    { "sit", BRODY_EV_SIT,
      { I, A, A, A, I, X }, { R, R, R, R, R, F }, { N, N, N, N, N, BRODY_REPORT_SIT_REFUSED } },
    { "stop", BRODY_EV_STOP,
      { I, I, I, A, I, I }, { R, S, S, S, R, F }, { N, N, N, N, N, N } },
    { "twist, not zero", K_TWIST_NZ,
      { I, I, A, A, I, I }, { R, S, W, W, R, F }, { N, N, N, N, N, N } },
    { "twist, zero", K_TWIST_ZERO,
      { I, I, I, A, I, I }, { R, S, S, S, R, F }, { N, N, N, N, N, N } },
    { "pose, good", K_POSE_GOOD,
      { X, X, A, X, X, X }, { R, S, S, W, R, F }, { BRODY_REPORT_POSE_REFUSED, BRODY_REPORT_POSE_REFUSED, N,
        BRODY_REPORT_POSE_REFUSED, BRODY_REPORT_POSE_REFUSED, BRODY_REPORT_POSE_REFUSED } },
    { "pose, out of range", K_POSE_BAD,
      { X, X, X, X, X, X }, { R, S, S, W, R, F }, { BRODY_REPORT_POSE_REFUSED, BRODY_REPORT_POSE_REFUSED,
        BRODY_REPORT_POSE_REFUSED, BRODY_REPORT_POSE_REFUSED, BRODY_REPORT_POSE_REFUSED, BRODY_REPORT_POSE_REFUSED } },
    { "twist timeout", BRODY_EV_TWIST_TIMEOUT,
      { I, I, I, A, I, I }, { R, S, S, S, R, F }, { N, N, N, N, N, N } },
    { "link lost", BRODY_EV_LINK_LOST,
      { I, A, A, A, I, I }, { R, R, R, R, R, F },
      { N, BRODY_REPORT_LINK_LOST, BRODY_REPORT_LINK_LOST, BRODY_REPORT_LINK_LOST, N, N } },
    { "battery low", BRODY_EV_BATTERY_LOW,
      { I, A, A, A, I, I }, { R, R, R, R, R, F },
      { N, BRODY_REPORT_BATTERY_LOW, BRODY_REPORT_BATTERY_LOW, BRODY_REPORT_BATTERY_LOW, N, N } },
    { "edge or obstacle", BRODY_EV_EDGE,
      { I, I, I, A, I, I }, { R, S, S, S, R, F }, { N, N, N, BRODY_REPORT_EDGE, N, N } },
    { "servo hot or overloaded", BRODY_EV_SERVO_FAULT,
      { A, A, A, A, A, A }, { F, F, F, F, F, F }, { BRODY_REPORT_SERVO_FAULT, BRODY_REPORT_SERVO_FAULT,
        BRODY_REPORT_SERVO_FAULT, BRODY_REPORT_SERVO_FAULT, BRODY_REPORT_SERVO_FAULT, BRODY_REPORT_SERVO_FAULT } },
    { "bus does not answer", BRODY_EV_BUS_FAULT,
      { A, A, A, A, A, A }, { F, F, F, F, F, F }, { BRODY_REPORT_BUS_FAULT, BRODY_REPORT_BUS_FAULT,
        BRODY_REPORT_BUS_FAULT, BRODY_REPORT_BUS_FAULT, BRODY_REPORT_BUS_FAULT, BRODY_REPORT_BUS_FAULT } },
    { "tipped over", BRODY_EV_TIPPED,
      { A, A, A, A, A, A }, { F, F, F, F, F, F }, { BRODY_REPORT_TIPPED, BRODY_REPORT_TIPPED, BRODY_REPORT_TIPPED,
        BRODY_REPORT_TIPPED, BRODY_REPORT_TIPPED, BRODY_REPORT_TIPPED } },
    { "cause gone (no cause noted)", BRODY_EV_FAULT_CLEARED,
      { I, I, I, I, I, A }, { R, S, S, W, R, F }, { N, N, N, N, N, N } },
    { "sit after the cause has gone", K_SIT_CLEARED,
      { I, A, A, A, I, A }, { R, R, R, R, R, R }, { N, N, N, N, N, N } },
};

static brody_event_result deliver(rig *r, int kind)
{
    switch (kind) {
    case K_TWIST_NZ: return send_twist(r, 40.0f, 0.0f, 0.1f);
    case K_TWIST_ZERO: return send_twist(r, 0.0f, 0.0f, 0.0f);
    case K_POSE_GOOD: return send_pose(r, 75.0f, 0.05f, 0.0f, 0.0f);
    case K_POSE_BAD: return send_pose(r, 10.0f, 0.0f, 0.0f, 0.0f);
    case K_SIT_CLEARED:
        if (r->c.state == BRODY_STATE_FAULT)
            send(r, BRODY_EV_FAULT_CLEARED);
        return send(r, BRODY_EV_SIT);
    default: return send(r, (brody_event_kind)kind);
    }
}

static int test_matrix(void)
{
    static const where order[6] = { AT_REST, AT_UP, AT_STANDING, AT_WALKING, AT_DOWN, AT_FAULT };
    int cells = 0;
    for (size_t k = 0; k < sizeof rows / sizeof rows[0]; k++)
        for (int s = 0; s < 6; s++) {
            rig r;
            CHECK(go(&r, order[s]) == 0, "cannot reach %s", state_name((brody_state)s));
            brody_state before = r.c.state;
            brody_event_result res = deliver(&r, rows[k].kind);
            CHECK(res == rows[k].result[s], "%s in %s: result %d, expected %d", rows[k].name, state_name(before),
                  (int)res, (int)rows[k].result[s]);
            if (res != BRODY_EVR_ACCEPTED && rows[k].kind != K_SIT_CLEARED)
                CHECK(r.c.state == before, "%s in %s: a refused or ignored event changed the state", rows[k].name,
                      state_name(before));
            rig_step(&r, 1);
            CHECK(r.out.report == rows[k].report[s], "%s in %s: report %d, expected %d", rows[k].name, state_name(before),
                  (int)r.out.report, (int)rows[k].report[s]);
            settle(&r);
            CHECK(r.c.state == rows[k].settled[s], "%s in %s: ends in %s, expected %s", rows[k].name, state_name(before),
                  state_name(r.c.state), state_name(rows[k].settled[s]));
            if (r.c.state == BRODY_STATE_REST || r.c.state == BRODY_STATE_FAULT)
                CHECK(r.out.torque == 0, "%s in %s: torque on at the end", rows[k].name, state_name(before));
            cells++;
        }
    printf("states: %d cells of the matrix of events and states\n", cells);
    return 0;
}

/* ---- the rows of the table of the design, each with its path ------------------------------ */

static int test_table(void)
{
    rig r;

    /* row 1: rest --stand--> standing up, then standing; torque on from the start, off at the rest */
    rig_init(&r);
    CHECK(r.c.state == BRODY_STATE_REST && r.out.torque == 0, "init");
    rig_step(&r, 3);
    CHECK(r.out.state == BRODY_STATE_REST && !r.out.torque && !r.out.moving, "rest is still");
    CHECK(send(&r, BRODY_EV_STAND) == BRODY_EVR_ACCEPTED, "row 1");
    float present[BRODY_SERVO_COUNT];
    memcpy(present, r.in.angle_rad, sizeof present);
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_STANDING_UP && r.out.torque && r.out.moving, "row 1: standing up");
    CHECK(memcmp(r.out.goal_rad, present, sizeof present) == 0, "row 1: the goals are not the present angles");
    int saw_standing_up = 0;
    for (int i = 0; i < 600 && r.out.state != BRODY_STATE_STANDING; i++) {
        saw_standing_up |= r.out.state == BRODY_STATE_STANDING_UP;
        CHECK(r.out.torque, "row 1: torque off while standing up");
        rig_step(&r, 1);
    }
    CHECK(saw_standing_up && r.out.state == BRODY_STATE_STANDING && r.out.torque && !r.out.moving, "row 1: standing");
    CHECK(r.out.height_mm == BRODY_FEMUR_AXIS_HEIGHT_MM, "row 1: height");

    /* row 2: standing --twist, not zero--> walking */
    CHECK(send_twist(&r, 30.0f, 0.0f, 0.0f) == BRODY_EVR_ACCEPTED, "row 2");
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_WALKING && r.out.moving, "row 2");
    float walking_goals[BRODY_SERVO_COUNT];
    memcpy(walking_goals, r.out.goal_rad, sizeof walking_goals);

    /* row 3a: walking --stop--> standing at once (the quick stop: the feet in the air go down where they
     * are, within 0.2 s, and stay; the details are in gait_test.c) */
    rig_step(&r, 40);
    (void)walking_goals;
    CHECK(send(&r, BRODY_EV_STOP) == BRODY_EVR_ACCEPTED, "row 3a");
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_STANDING, "row 3a");
    rig_step(&r, 10);
    CHECK(r.out.state == BRODY_STATE_STANDING && !r.out.moving, "row 3a: still moving 0.2 s after the stop");
    memcpy(walking_goals, r.out.goal_rad, sizeof walking_goals);
    rig_step(&r, 10);
    CHECK(memcmp(walking_goals, r.out.goal_rad, sizeof walking_goals) == 0, "row 3a: the feet moved after the stop");
    /* row 3b: walking --a zero twist--> standing, when the legs have finished their steps (the feet at
     * their neutral places) */
    send_twist(&r, 30.0f, 0.0f, 0.0f);
    rig_step(&r, 1);
    CHECK(send_twist(&r, 0.0f, 0.0f, 0.0f) == BRODY_EVR_ACCEPTED, "row 3b");
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_WALKING, "row 3b: the zero twist ends the walk gracefully, not at once");
    for (int i = 0; i < 600 && r.out.state == BRODY_STATE_WALKING; i++)
        rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_STANDING && !r.out.moving, "row 3b");
    /* row 3c: walking --no twist for 0.5 s (the event of body/)--> standing, quick like a stop */
    send_twist(&r, 30.0f, 0.0f, 0.0f);
    rig_step(&r, 1);
    CHECK(send(&r, BRODY_EV_TWIST_TIMEOUT) == BRODY_EVR_ACCEPTED, "row 3c");
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_STANDING, "row 3c");
    rig_step(&r, 10);
    CHECK(!r.out.moving, "row 3c");

    /* row 4: walking --edge or obstacle--> standing, with an event */
    send_twist(&r, 30.0f, 0.0f, 0.0f);
    rig_step(&r, 1);
    CHECK(send(&r, BRODY_EV_EDGE) == BRODY_EVR_ACCEPTED, "row 4");
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_STANDING && r.out.report == BRODY_REPORT_EDGE, "row 4");

    /* row 5a: standing --sit--> sitting down, then rest (torque off only at the end) */
    CHECK(send(&r, BRODY_EV_SIT) == BRODY_EVR_ACCEPTED, "row 5a");
    int saw_down = 0;
    for (int i = 0; i < 600 && r.out.state != BRODY_STATE_REST; i++) {
        rig_step(&r, 1);
        if (r.out.state == BRODY_STATE_SITTING_DOWN) {
            saw_down = 1;
            CHECK(r.out.torque, "row 5a: torque off while sitting down");
        }
    }
    CHECK(saw_down && r.out.state == BRODY_STATE_REST && !r.out.torque, "row 5a");
    /* row 5b: standing --no link for 5 s--> sitting down, then rest */
    /* row 5c: standing --a low battery--> sitting down, then rest */
    brody_event_kind why[2] = { BRODY_EV_LINK_LOST, BRODY_EV_BATTERY_LOW };
    for (int k = 0; k < 2; k++) {
        CHECK(go(&r, AT_STANDING) == 0, "row 5 setup");
        CHECK(send(&r, why[k]) == BRODY_EVR_ACCEPTED, "row 5b/c");
        rig_step(&r, 1);
        CHECK(r.out.state == BRODY_STATE_SITTING_DOWN, "row 5b/c: sitting down");
        settle(&r);
        CHECK(r.out.state == BRODY_STATE_REST && !r.out.torque, "row 5b/c: rest");
    }
    /* row 5d: standing --standing still for too long--> sitting down, then rest: see test_idle */

    /* row 6: any --a hot or overloaded servo, a bus that does not answer--> sitting down, then fault */
    where from[5] = { AT_UP, AT_STANDING, AT_WALKING, AT_DOWN, AT_REST };
    brody_event_kind fk[2] = { BRODY_EV_SERVO_FAULT, BRODY_EV_BUS_FAULT };
    for (int f = 0; f < 2; f++)
        for (int s = 0; s < 5; s++) {
            CHECK(go(&r, from[s]) == 0, "row 6 setup %d", s);
            CHECK(send(&r, fk[f]) == BRODY_EVR_ACCEPTED, "row 6");
            if (from[s] == AT_REST) {
                CHECK(r.c.state == BRODY_STATE_FAULT, "row 6 from rest: fault at once");
                rig_step(&r, 1);
                CHECK(r.out.state == BRODY_STATE_FAULT && !r.out.torque, "row 6 from rest: torque stays off");
                continue;
            }
            rig_step(&r, 1);
            CHECK(r.out.state == BRODY_STATE_SITTING_DOWN && r.out.torque, "row 6 from %d: sitting down first", s);
            int down = 0;
            for (int i = 0; i < 600 && r.out.state != BRODY_STATE_FAULT; i++) {
                rig_step(&r, 1);
                down |= r.out.state == BRODY_STATE_SITTING_DOWN;
                CHECK(r.out.state == BRODY_STATE_FAULT || r.out.torque, "row 6: torque off before the end");
            }
            CHECK(down && r.out.state == BRODY_STATE_FAULT && !r.out.torque, "row 6 from %d: fault, torque off", s);
        }

    /* row 7: any --tipped over--> fault, torque off at once */
    where from7[5] = { AT_REST, AT_UP, AT_STANDING, AT_WALKING, AT_DOWN };
    for (int s = 0; s < 5; s++) {
        CHECK(go(&r, from7[s]) == 0, "row 7 setup");
        CHECK(send(&r, BRODY_EV_TIPPED) == BRODY_EVR_ACCEPTED, "row 7");
        rig_step(&r, 1);
        CHECK(r.out.state == BRODY_STATE_FAULT && !r.out.torque && !r.out.moving, "row 7 from %d", s);
        float held[BRODY_SERVO_COUNT];
        memcpy(held, r.out.goal_rad, sizeof held);
        rig_step(&r, 10);
        CHECK(memcmp(held, r.out.goal_rad, sizeof held) == 0 && r.out.state == BRODY_STATE_FAULT, "row 7: fault holds");
    }

    /* row 8: fault --sit after the cause has gone--> rest; before that, refused with an event */
    CHECK(go(&r, AT_FAULT) == 0, "row 8 setup");
    CHECK(send(&r, BRODY_EV_SIT) == BRODY_EVR_REFUSED, "row 8: sit before the cause has gone");
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_FAULT && r.out.report == BRODY_REPORT_SIT_REFUSED, "row 8: refused with an event");
    CHECK(send(&r, BRODY_EV_FAULT_CLEARED) == BRODY_EVR_ACCEPTED, "row 8: cleared");
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_FAULT && !r.out.torque, "row 8: clearing alone does not leave the fault");
    CHECK(send(&r, BRODY_EV_SIT) == BRODY_EVR_ACCEPTED, "row 8: sit after the cause has gone");
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_REST && !r.out.torque && r.out.report == BRODY_REPORT_NONE, "row 8: rest");
    return 0;
}

/* ---- the rest ------------------------------------------------------------------------------ */

static int test_extras(void)
{
    rig r;

    /* a start without valid angles does not start and reports (rest and torque off stay) */
    rig_init(&r);
    r.in.valid = 0;
    send(&r, BRODY_EV_STAND);
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_REST && !r.out.torque && r.out.report == BRODY_REPORT_STAND_REFUSED, "no angles");
    rig_step(&r, 5);
    CHECK(r.out.state == BRODY_STATE_REST && r.out.report == BRODY_REPORT_NONE, "no angles: nothing pending");
    rig_init(&r);
    r.in.angle_rad[7] = nanf("");
    send(&r, BRODY_EV_STAND);
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_REST && r.out.report == BRODY_REPORT_STAND_REFUSED, "NaN angle");
    rig_init(&r);
    send(&r, BRODY_EV_STAND);
    brody_core_step(&r.c, DT, NULL, &r.out);
    CHECK(r.out.state == BRODY_STATE_REST && r.out.report == BRODY_REPORT_STAND_REFUSED, "no input at all");

    /* standing up from angles a little off the rest pose: the goals start at the present angles, then converge */
    rig_init(&r);
    for (int i = 0; i < BRODY_SERVO_COUNT; i++)
        r.in.angle_rad[i] += 0.03f * (float)((i % 3) - 1);
    float off[BRODY_SERVO_COUNT];
    memcpy(off, r.in.angle_rad, sizeof off);
    send(&r, BRODY_EV_STAND);
    rig_step(&r, 1);
    CHECK(memcmp(off, r.out.goal_rad, sizeof off) == 0, "engage: goals jump from the present angles");
    float rest[BRODY_SERVO_COUNT];
    rig_init(&r);
    memcpy(rest, r.out.goal_rad, sizeof rest);
    rig_step(&r, 1);
    memcpy(rest, r.out.goal_rad, sizeof rest);
    {
        rig r2;
        rig_init(&r2);
        memcpy(r2.in.angle_rad, off, sizeof off);
        send(&r2, BRODY_EV_STAND);
        float prev[BRODY_SERVO_COUNT];
        rig_step(&r2, 1);
        memcpy(prev, r2.out.goal_rad, sizeof prev);
        for (int i = 0; i < 20; i++) {
            rig_step(&r2, 1);
            for (int j = 0; j < BRODY_SERVO_COUNT; j++)
                CHECK(fabsf(r2.out.goal_rad[j] - prev[j]) < BRODY_SERVO_MAX_SPEED_RAD_S * DT, "engage: a goal jumps");
            memcpy(prev, r2.out.goal_rad, sizeof prev);
        }
        float md = 0.0f;
        for (int j = 0; j < BRODY_SERVO_COUNT; j++)
            md = fmaxf(md, fabsf(r2.out.goal_rad[j] - rest[j]));
        CHECK(md < 0.02f, "engage: the goals did not reach the rest pose (%g)", (double)md);
        /* a sit during the engage: nothing has moved, back to rest, torque off */
        rig_init(&r2);
        memcpy(r2.in.angle_rad, off, sizeof off);
        send(&r2, BRODY_EV_STAND);
        rig_step(&r2, 2);
        CHECK(r2.out.state == BRODY_STATE_STANDING_UP, "engage: standing up");
        CHECK(send(&r2, BRODY_EV_SIT) == BRODY_EVR_ACCEPTED, "sit during the engage");
        rig_step(&r2, 1);
        CHECK(r2.out.state == BRODY_STATE_REST && !r2.out.torque, "sit during the engage: rest, torque off");
    }

    /* a stand that is ignored while up does not restart anything; stand at rest then sit before the step cancels */
    rig_init(&r);
    send(&r, BRODY_EV_STAND);
    CHECK(send(&r, BRODY_EV_SIT) == BRODY_EVR_IGNORED, "sit before the start");
    rig_step(&r, 3);
    CHECK(r.out.state == BRODY_STATE_REST && !r.out.torque, "sit before the start cancels the stand");

    /* sit while standing up turns back, by the way it came, to rest */
    rig_init(&r);
    send(&r, BRODY_EV_STAND);
    rig_step(&r, 150);
    CHECK(r.out.state == BRODY_STATE_STANDING_UP, "mid standing up");
    CHECK(send(&r, BRODY_EV_SIT) == BRODY_EVR_ACCEPTED, "sit while standing up");
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_SITTING_DOWN && r.out.torque, "turned back");
    settle(&r);
    CHECK(r.out.state == BRODY_STATE_REST && !r.out.torque, "back at rest");

    /* a cause that clears while the body sits down towards the fault: it still ends in fault, and a sit then leads to rest */
    CHECK(go(&r, AT_STANDING) == 0, "setup");
    send(&r, BRODY_EV_SERVO_FAULT);
    rig_step(&r, 10);
    send(&r, BRODY_EV_FAULT_CLEARED);
    settle(&r);
    CHECK(r.out.state == BRODY_STATE_FAULT && !r.out.torque, "fault after the cause cleared mid-way");
    CHECK(send(&r, BRODY_EV_SIT) == BRODY_EVR_ACCEPTED, "sit leaves the fault");
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_REST, "rest");
    /* a fault event in a fault keeps the cause; stand is refused in a fault */
    CHECK(go(&r, AT_FAULT) == 0, "setup");
    CHECK(send(&r, BRODY_EV_STAND) == BRODY_EVR_REFUSED, "stand in a fault");
    send(&r, BRODY_EV_FAULT_CLEARED);
    send(&r, BRODY_EV_BUS_FAULT);
    CHECK(send(&r, BRODY_EV_SIT) == BRODY_EVR_REFUSED, "a new cause in a fault");

    /* stop while walking, a twist of zero, a twist that is not a number */
    CHECK(go(&r, AT_WALKING) == 0, "setup");
    CHECK(send_twist(&r, nanf(""), 0.0f, 0.0f) == BRODY_EVR_REFUSED && r.c.state == BRODY_STATE_WALKING, "NaN twist");
    CHECK(send_twist(&r, 10.0f, 5.0f, 0.2f) == BRODY_EVR_ACCEPTED && r.c.state == BRODY_STATE_WALKING, "new twist");
    CHECK(r.c.twist.vy_mm_s == 5.0f, "twist stored");
    send(&r, BRODY_EV_STOP);
    CHECK(r.c.state == BRODY_STATE_STANDING && r.c.twist.vx_mm_s == 0.0f, "stop clears the twist");
    CHECK(send_twist(&r, 0.0f, 0.0f, 0.0f) == BRODY_EVR_IGNORED && r.c.state == BRODY_STATE_STANDING, "zero twist while standing");
    CHECK(send_twist(&r, -0.0f, 0.0f, 0.0f) == BRODY_EVR_IGNORED, "negative zero");

    /* a sit while walking waits for the feet (here at once), the twist after it is ignored, the body sits */
    CHECK(go(&r, AT_WALKING) == 0, "setup");
    CHECK(send(&r, BRODY_EV_SIT) == BRODY_EVR_ACCEPTED, "sit while walking");
    CHECK(send_twist(&r, 10.0f, 0.0f, 0.0f) == BRODY_EVR_IGNORED, "twist after a sit");
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_WALKING, "sit while walking: the legs finish their steps first");
    for (int i = 0; i < 600 && r.out.state == BRODY_STATE_WALKING; i++)
        rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_SITTING_DOWN, "sit while walking");

    /* sit in the middle of a change of pose: the pose goes back first, then the body sits */
    CHECK(go(&r, AT_STANDING) == 0, "setup");
    send_pose(&r, 75.0f, 0.1f, 0.1f, 0.0f);
    rig_step(&r, 10);
    CHECK(r.out.moving, "pose blend moves");
    send(&r, BRODY_EV_SIT);
    settle(&r);
    CHECK(r.out.state == BRODY_STATE_REST && !r.out.torque, "sit after a pose");

    /* the reports wait their turn, one per step */
    CHECK(go(&r, AT_WALKING) == 0, "setup");
    send(&r, BRODY_EV_EDGE);
    send(&r, BRODY_EV_BATTERY_LOW);
    send(&r, BRODY_EV_TIPPED);
    rig_step(&r, 1);
    CHECK(r.out.report == BRODY_REPORT_EDGE, "first report");
    rig_step(&r, 1);
    CHECK(r.out.report == BRODY_REPORT_BATTERY_LOW, "second report");
    rig_step(&r, 1);
    CHECK(r.out.report == BRODY_REPORT_TIPPED, "third report");
    rig_step(&r, 1);
    CHECK(r.out.report == BRODY_REPORT_NONE, "no more reports");

    /* nonsense in */
    rig_init(&r);
    CHECK(brody_core_event(&r.c, NULL) == BRODY_EVR_REFUSED, "null event");
    CHECK(send(&r, BRODY_EV_NONE) == BRODY_EVR_REFUSED, "event none");
    CHECK(send(&r, (brody_event_kind)99) == BRODY_EVR_REFUSED, "unknown event");
    return 0;
}

/* A fault in the middle of a sitting down, or while a pose is on: the body ends on its belly, in `fault`, with the torque
 * on until then and never off before; the cause gone, `sit` leads to rest and `stand` works from there. */
static int test_fault_paths(void)
{
    rig r;
    for (int k = 0; k < 8; k++) {
        CHECK(go(&r, AT_STANDING) == 0, "fault path setup");
        if (k == 0) {   /* a pose is on: the body goes down from it */
            CHECK(send_pose(&r, 70.0f, 0.1f, -0.1f, 0.1f) == BRODY_EVR_ACCEPTED, "fault path: pose");
            rig_step(&r, 10);
        } else if (k >= 2) {   /* a normal sit is on: the legs go level, then down the sequence, and the fault comes at some moment of it */
            send(&r, BRODY_EV_SIT);
            rig_step(&r, 25 * (k - 1));
            CHECK(r.out.state == BRODY_STATE_SITTING_DOWN, "fault path %d: still sitting", k);
        }
        CHECK(send(&r, k & 1 ? BRODY_EV_BUS_FAULT : BRODY_EV_SERVO_FAULT) == BRODY_EVR_ACCEPTED, "fault path %d: event", k);
        int steps = 0;
        for (; steps < 1000 && r.out.state != BRODY_STATE_FAULT; steps++) {
            rig_step(&r, 1);
            CHECK(r.out.state == BRODY_STATE_FAULT || r.out.torque, "fault path %d: torque off before the end", k);
        }
        CHECK(r.out.state == BRODY_STATE_FAULT && !r.out.torque && !r.out.moving, "fault path %d: no fault at the end", k);
        CHECK(r.out.height_mm == BRODY_REST_FEMUR_AXIS_HEIGHT_MM, "fault path %d: height %g", k, (double)r.out.height_mm);
        CHECK(send(&r, BRODY_EV_FAULT_CLEARED) == BRODY_EVR_ACCEPTED && send(&r, BRODY_EV_SIT) == BRODY_EVR_ACCEPTED,
              "fault path %d: sit after the cause has gone", k);
        rig_step(&r, 1);
        CHECK(r.out.state == BRODY_STATE_REST && !r.out.torque, "fault path %d: rest", k);
        CHECK(send(&r, BRODY_EV_STAND) == BRODY_EVR_ACCEPTED, "fault path %d: stand", k);
        settle(&r);
        CHECK(r.out.state == BRODY_STATE_STANDING && r.out.torque, "fault path %d: standing again", k);
    }
    /* a second fault while it goes down changes nothing; a tipped body is limp at once */
    CHECK(go(&r, AT_STANDING) == 0, "setup");
    send(&r, BRODY_EV_SERVO_FAULT);
    rig_step(&r, 5);
    CHECK(send(&r, BRODY_EV_BUS_FAULT) == BRODY_EVR_ACCEPTED && r.c.state == BRODY_STATE_SITTING_DOWN, "second fault");
    send(&r, BRODY_EV_TIPPED);
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_FAULT && !r.out.torque, "tipped while going down after a fault");
    return 0;
}

static int test_idle(void)
{
    rig r;
    /* the timer of standing still, with a short time */
    CHECK(go(&r, AT_STANDING) == 0, "setup");
    r.c.idle_timeout_s = 1.0f;
    r.c.idle_t = 0.0f;
    rig_step(&r, 45);   /* 0.9 s */
    CHECK(r.out.state == BRODY_STATE_STANDING, "idle: too early");
    CHECK(send_pose(&r, 75.0f, 0.0f, 0.0f, 0.0f) == BRODY_EVR_ACCEPTED, "idle: pose");
    rig_step(&r, 45);   /* a pose is activity: the timer starts again, and runs only when the pose is still */
    CHECK(r.out.state == BRODY_STATE_STANDING, "idle: a pose restarts the timer");
    for (int i = 0; i < 200 && r.out.state != BRODY_STATE_SITTING_DOWN; i++)
        rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_SITTING_DOWN && r.out.report == BRODY_REPORT_IDLE_TIMEOUT, "idle: sits down");
    settle(&r);
    CHECK(r.out.state == BRODY_STATE_REST && !r.out.torque, "idle: rest");

    /* walking is not standing still; after the stop the time starts again */
    CHECK(go(&r, AT_STANDING) == 0, "setup");
    r.c.idle_timeout_s = 1.0f;
    rig_step(&r, 40);
    send_twist(&r, 30.0f, 0.0f, 0.0f);
    rig_step(&r, 200);
    CHECK(r.out.state == BRODY_STATE_WALKING, "idle: walking never times out");
    send(&r, BRODY_EV_STOP);
    rig_step(&r, 40);
    CHECK(r.out.state == BRODY_STATE_STANDING, "idle: starts again after a stop");
    for (int i = 0; i < 300 && r.out.state != BRODY_STATE_SITTING_DOWN; i++)   /* the feet that a stop left away come back first */
        rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_SITTING_DOWN, "idle: then sits");

    /* the real value from the parameter file */
    CHECK(go(&r, AT_STANDING) == 0, "setup");
    CHECK(r.c.idle_timeout_s == BRODY_POSTURE_IDLE_TIMEOUT_S, "default timeout");
    int n = (int)(BRODY_POSTURE_IDLE_TIMEOUT_S / DT);
    rig_step(&r, n - 100);
    CHECK(r.out.state == BRODY_STATE_STANDING, "idle: default, too early");
    rig_step(&r, 200);
    CHECK(r.out.state == BRODY_STATE_SITTING_DOWN, "idle: default, sits");
    return 0;
}

int main(void)
{
    if (test_table() || test_matrix() || test_extras() || test_fault_paths() || test_idle())
        return 1;
    printf("states: PASS\n");
    return 0;
}
