#include <math.h>
#include <stdio.h>
#include <string.h>

#include "brody/core.h"
#include "brody/params.h"

/* The rules that use the senses (task 2.19), with made-up readings: the turned-over fault, the levelling on a slope and the
 * foot that finds no floor. The core has a perfect servo under it. A slope is modelled as the sum of the angles: the
 * sensed attitude is the tilt of the floor plus the pose that the core holds. */

#define CHECK(cond, ...)                                     \
    do {                                                     \
        if (!(cond)) {                                       \
            printf("balance: FAIL (line %d): ", __LINE__);   \
            printf(__VA_ARGS__);                             \
            printf("\n");                                    \
            return 1;                                        \
        }                                                    \
    } while (0)

static const float DT = BRODY_CONTROL_PERIOD_MS / 1000.0f;
#define DEG(x) ((x) * 0.017453292519943295f)
#define TODEG(x) ((double)(x) * 57.29577951308232)

typedef struct {
    brody_core c;
    brody_core_in in;
    brody_core_out out;
    int reports[BRODY_REPORT_LEVEL_LIMIT + 1];   /* how many of each report were seen */
    int last_leg;
    float tilt_roll, tilt_pitch;                 /* the slope, radians */
    int slope;                                   /* the sensed attitude follows the slope and the pose */
} rig;

static void rig_init(rig *r)
{
    memset(r, 0, sizeof *r);
    brody_core_init(&r->c);
    memcpy(r->in.angle_rad, r->c.goal, sizeof r->in.angle_rad);
    r->in.valid = 1;
    r->in.read_mask = BRODY_READ_ALL;
    r->last_leg = -1;
}

static void rig_step(rig *r, int n)
{
    for (int i = 0; i < n; i++) {
        if (r->slope && (r->in.senses.have & BRODY_CORE_SENSE_IMU)) {
            r->in.senses.roll_rad = r->tilt_roll + r->out.pose.roll_rad;
            r->in.senses.pitch_rad = r->tilt_pitch + r->out.pose.pitch_rad;
        }
        brody_core_step(&r->c, DT, &r->in, &r->out);
        memcpy(r->in.angle_rad, r->out.goal_rad, sizeof r->in.angle_rad);
        if (r->out.report != BRODY_REPORT_NONE) {
            r->reports[r->out.report]++;
            if (r->out.report == BRODY_REPORT_FOOT_NO_FLOOR)
                r->last_leg = r->out.report_leg;
        }
    }
}

static void send(rig *r, brody_event_kind k)
{
    brody_event ev;
    memset(&ev, 0, sizeof ev);
    ev.kind = k;
    (void)brody_core_event(&r->c, &ev);
}

/* No senses until the body stands: the core as it was. */
static int stand(rig *r)
{
    rig_init(r);
    send(r, BRODY_EV_STAND);
    for (int i = 0; i < 2000 && r->out.state != BRODY_STATE_STANDING; i++)
        rig_step(r, 1);
    CHECK(r->out.state == BRODY_STATE_STANDING, "the body does not stand");
    return 0;
}

static void imu(rig *r, float roll, float pitch, float age)
{
    r->in.senses.have |= BRODY_CORE_SENSE_IMU;
    r->in.senses.roll_rad = roll;
    r->in.senses.pitch_rad = pitch;
    r->in.senses.imu_age_s = age;
}

static int steps_for(float s)
{
    return (int)lroundf(s / DT);
}

static int test_no_senses(void)
{
    rig r;
    if (stand(&r))
        return 1;
    /* no senses at all: an attitude in the input is ignored */
    r.in.senses.roll_rad = DEG(80.0f);
    rig_step(&r, 100);
    CHECK(r.out.state == BRODY_STATE_STANDING && r.out.torque, "a body with no senses must ignore the attitude (state %d)", r.out.state);
    CHECK(r.out.level_roll_rad == 0.0f && r.out.level_pitch_rad == 0.0f, "levelled with no senses");
    return 0;
}

static int test_tipped(void)
{
    rig r;
    if (stand(&r))
        return 1;
    /* 44 degrees held for 3 s: nothing */
    imu(&r, DEG(44.0f), 0.0f, 0.0f);
    rig_step(&r, steps_for(3.0f));
    CHECK(r.out.state != BRODY_STATE_FAULT && r.out.torque, "44 degrees must not fire the rule (state %d)", r.out.state);
    imu(&r, 0.0f, 0.0f, 0.0f);
    rig_step(&r, steps_for(1.0f));
    /* 60 degrees for 0.1 s, then level: nothing; and the time starts again after it */
    imu(&r, 0.0f, DEG(-60.0f), 0.0f);
    rig_step(&r, steps_for(0.1f));
    imu(&r, 0.0f, 0.0f, 0.0f);
    rig_step(&r, 1);
    imu(&r, 0.0f, DEG(-60.0f), 0.0f);
    rig_step(&r, steps_for(0.1f));
    CHECK(r.out.state != BRODY_STATE_FAULT && r.out.torque, "60 degrees for 0.1 s must not fire the rule");
    imu(&r, 0.0f, 0.0f, 0.0f);
    rig_step(&r, steps_for(1.0f));
    CHECK(r.reports[BRODY_REPORT_TIPPED] == 0, "a report without a fault");
    /* 46 degrees held: the fault comes with the time, the torque is off in that step */
    imu(&r, DEG(46.0f), 0.0f, 0.0f);
    int n = 0;
    while (r.out.state != BRODY_STATE_FAULT && n < 100) {
        rig_step(&r, 1);
        n++;
    }
    CHECK(r.out.state == BRODY_STATE_FAULT && !r.out.torque, "46 degrees held must fire the rule");
    CHECK(n * DT >= BRODY_BALANCE_TIPPED_TIME_S - 1e-3f && n * DT <= BRODY_BALANCE_TIPPED_TIME_S + 2.0f * DT,
          "the fault came after %.3f s, not 0.2 s", (double)(n * DT));
    CHECK(r.reports[BRODY_REPORT_TIPPED] == 1, "the fault is reported once, not %d", r.reports[BRODY_REPORT_TIPPED]);
    /* a sit is refused while it lasts, level or not, until it has been level for the clear time */
    send(&r, BRODY_EV_SIT);
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_FAULT && r.reports[BRODY_REPORT_SIT_REFUSED] == 1, "a sit in the fault must be refused");
    imu(&r, 0.0f, 0.0f, 0.0f);
    rig_step(&r, steps_for(0.3f));
    send(&r, BRODY_EV_SIT);
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_FAULT && r.reports[BRODY_REPORT_SIT_REFUSED] == 2,
          "level for 0.3 s is not enough to clear the fault");
    rig_step(&r, steps_for(0.5f));
    send(&r, BRODY_EV_SIT);
    rig_step(&r, 1);
    CHECK(r.out.state == BRODY_STATE_REST, "level again and told to: the state is %d, not rest", r.out.state);
    send(&r, BRODY_EV_STAND);
    rig_step(&r, steps_for(30.0f));
    CHECK(r.out.state == BRODY_STATE_STANDING, "the body does not stand again (state %d)", r.out.state);
    return 0;
}

static int test_tipped_at_once_and_from_any_state(void)
{
    rig r;
    rig_init(&r);
    send(&r, BRODY_EV_STAND);
    rig_step(&r, steps_for(2.0f));   /* standing up */
    CHECK(r.out.state == BRODY_STATE_STANDING_UP, "state %d", r.out.state);
    imu(&r, 0.0f, DEG(70.0f), 0.0f);
    rig_step(&r, steps_for(0.3f));
    CHECK(r.out.state == BRODY_STATE_FAULT && !r.out.torque, "turned over while standing up");
    return 0;
}

static int test_stale(void)
{
    rig r;
    if (stand(&r))
        return 1;
    /* a sensor that stopped: its last reading is 80 degrees and old. Not a turned-over body: reported once, the rule waits. */
    imu(&r, DEG(80.0f), 0.0f, 0.5f);
    rig_step(&r, steps_for(2.0f));
    CHECK(r.out.state == BRODY_STATE_STANDING && r.out.torque, "old readings must not turn the body over (state %d)", r.out.state);
    CHECK(r.reports[BRODY_REPORT_IMU_STALE] == 1, "the stale sensor is reported once, not %d times", r.reports[BRODY_REPORT_IMU_STALE]);
    CHECK(r.out.level_roll_rad == 0.0f, "the levelling must wait for the sensor");
    /* it comes back, and is stale again: a second occurrence */
    imu(&r, 0.0f, 0.0f, 0.0f);
    rig_step(&r, 5);
    imu(&r, 0.0f, 0.0f, 0.5f);
    rig_step(&r, 5);
    CHECK(r.reports[BRODY_REPORT_IMU_STALE] == 2, "a second occurrence: %d reports", r.reports[BRODY_REPORT_IMU_STALE]);
    /* it comes back with the body turned over: the time counts from now */
    imu(&r, DEG(80.0f), 0.0f, 0.0f);
    rig_step(&r, steps_for(0.1f));
    CHECK(r.out.state == BRODY_STATE_STANDING, "the time counts from the fresh reading");
    rig_step(&r, steps_for(0.2f));
    CHECK(r.out.state == BRODY_STATE_FAULT, "a fresh reading beyond the limit fires the rule");
    return 0;
}

static int level_to(rig *r, float roll_deg, float pitch_deg, float seconds, float *worst_trim)
{
    r->slope = 1;
    r->tilt_roll = DEG(roll_deg);
    r->tilt_pitch = DEG(pitch_deg);
    imu(r, r->tilt_roll, r->tilt_pitch, 0.0f);
    for (int i = 0; i < steps_for(seconds); i++) {
        rig_step(r, 1);
        float q[BRODY_SERVO_COUNT];
        brody_pose p = r->out.pose;
        p.z_mm = brody_pose_standing().z_mm;
        CHECK(brody_posture_check(&p, q) == BRODY_POSTURE_OK, "the pose left the limits of the posture at %.2f s", (double)((float)i * DT));
        float t = fmaxf(fabsf(r->out.level_roll_rad), fabsf(r->out.level_pitch_rad));
        if (t > *worst_trim)
            *worst_trim = t;
        /* no foot moves: the feet of the goals, taken from the body frame to the world with the pose, stand at their places */
        for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
            brody_leg_points pts;
            CHECK(brody_leg_fk(leg, &r->out.goal_rad[3 * leg], &pts) == BRODY_KIN_OK, "fk");
            brody_vec3 want = brody_world_to_body(&r->out.pose, brody_foot_place(leg, BRODY_FOOT_REACH_MM));
            float d = sqrtf((pts.foot.x - want.x) * (pts.foot.x - want.x) + (pts.foot.y - want.y) * (pts.foot.y - want.y) +
                            (pts.foot.z - want.z) * (pts.foot.z - want.z));
            CHECK(d < 0.05f, "a foot moved by %.3f mm (leg %d) at %.2f s", (double)d, leg, (double)((float)i * DT));
        }
    }
    return 0;
}

static int test_level(void)
{
    static const float slopes[][2] = { { 10, 0 }, { -10, 0 }, { 0, 10 }, { 0, -10 }, { 10, 10 }, { -10, 10 }, { 6, -9 } };
    for (unsigned k = 0; k < sizeof slopes / sizeof slopes[0]; k++) {
        rig r;
        float worst = 0.0f;
        if (stand(&r) || level_to(&r, slopes[k][0], slopes[k][1], 5.0f, &worst))
            return 1;
        double er = TODEG(r.in.senses.roll_rad), ep = TODEG(r.in.senses.pitch_rad);
        CHECK(fabs(er) <= 2.0 && fabs(ep) <= 2.0, "slope %.0f %.0f: after 5 s the attitude is %.2f %.2f degrees", (double)slopes[k][0], (double)slopes[k][1], er, ep);
        CHECK(worst <= BRODY_BALANCE_LEVEL_MAX_RAD + 1e-5f, "the trim passed its limit");
        CHECK(r.reports[BRODY_REPORT_LEVEL_LIMIT] == 0, "a slope of 10 degrees is not beyond the legs");
        CHECK(r.out.state == BRODY_STATE_STANDING, "state %d", r.out.state);
        /* it holds: ten more seconds, the attitude stays within 2 degrees and the posture does not drift */
        float before = r.out.level_roll_rad;
        float zero = 0.0f;
        if (level_to(&r, slopes[k][0], slopes[k][1], 10.0f, &zero))
            return 1;
        er = TODEG(r.in.senses.roll_rad);
        ep = TODEG(r.in.senses.pitch_rad);
        CHECK(fabs(er) <= 2.0 && fabs(ep) <= 2.0, "it does not hold: %.2f %.2f", er, ep);
        CHECK(fabsf(r.out.level_roll_rad - before) < DEG(1.0f), "the trim drifts: %.3f degrees", TODEG(r.out.level_roll_rad - before));
        if (k == 0)
            printf("balance: slope 10 degrees: level within %.2f degrees after 5 s, trim %.2f degrees\n", fmax(fabs(er), fabs(ep)),
                   TODEG(r.out.level_roll_rad));
    }
    return 0;
}

static int test_level_rate(void)
{
    rig r;
    float worst = 0.0f;
    if (stand(&r))
        return 1;
    r.slope = 1;
    r.tilt_roll = DEG(10.0f);
    imu(&r, r.tilt_roll, 0.0f, 0.0f);
    float prev = 0.0f, fastest = 0.0f;
    for (int i = 0; i < steps_for(5.0f); i++) {
        rig_step(&r, 1);
        fastest = fmaxf(fastest, fabsf(r.out.level_roll_rad - prev) / DT);
        prev = r.out.level_roll_rad;
    }
    (void)worst;
    CHECK(fastest <= BRODY_BALANCE_LEVEL_RATE_RAD_S * 1.001f, "the posture turns at %.2f degrees a second", TODEG(fastest));
    printf("balance: the levelling turns the posture at most %.2f degrees a second (limit %.2f)\n", TODEG(fastest),
           TODEG(BRODY_BALANCE_LEVEL_RATE_RAD_S));
    return 0;
}

static int test_level_beyond(void)
{
    rig r;
    float worst = 0.0f;
    if (stand(&r) || level_to(&r, 25.0f, 25.0f, 10.0f, &worst))
        return 1;
    CHECK(r.reports[BRODY_REPORT_LEVEL_LIMIT] == 1, "a slope of 25 degrees: %d reports of the limit", r.reports[BRODY_REPORT_LEVEL_LIMIT]);
    CHECK(r.out.state == BRODY_STATE_STANDING && r.out.torque, "the body must stay up");
    CHECK(worst <= BRODY_BALANCE_LEVEL_MAX_RAD + 1e-5f, "the trim passed its limit: %.2f degrees", TODEG(worst));
    printf("balance: slope 25 degrees: gave up once, trim held at %.2f degrees\n", TODEG(worst));
    /* the slope comes down to 8 degrees: the levelling takes it up again, and the next occurrence is reported again */
    float z = 0.0f;
    if (level_to(&r, 8.0f, 8.0f, 8.0f, &z))
        return 1;
    CHECK(fabs(TODEG(r.in.senses.roll_rad)) <= 2.0, "it does not recover from the limit");
    return 0;
}

static int test_level_pose_on_top(void)
{
    rig r;
    float worst = 0.0f;
    if (stand(&r) || level_to(&r, 10.0f, 0.0f, 5.0f, &worst))
        return 1;
    brody_event ev;
    memset(&ev, 0, sizeof ev);
    ev.kind = BRODY_EV_POSE;
    ev.pose = brody_pose_standing();
    ev.pose.roll_rad = DEG(5.0f);
    CHECK(brody_core_event(&r.c, &ev) == BRODY_EVR_ACCEPTED, "the pose is refused");
    if (level_to(&r, 10.0f, 0.0f, 6.0f, &worst))
        return 1;
    double e = TODEG(r.in.senses.roll_rad);
    CHECK(fabs(e - 5.0) <= 2.0, "the body keeps the roll that was asked on top of level: %.2f degrees", e);
    return 0;
}

static int test_level_not_walking(void)
{
    rig r;
    if (stand(&r))
        return 1;
    brody_event ev;
    memset(&ev, 0, sizeof ev);
    ev.kind = BRODY_EV_TWIST;
    ev.twist.vx_mm_s = 30.0f;
    (void)brody_core_event(&r.c, &ev);
    r.slope = 1;
    r.tilt_roll = DEG(10.0f);
    imu(&r, r.tilt_roll, 0.0f, 0.0f);
    rig_step(&r, steps_for(3.0f));
    CHECK(r.out.state == BRODY_STATE_WALKING, "state %d", r.out.state);
    CHECK(r.out.level_roll_rad == 0.0f, "the levelling must not run while walking");
    return 0;
}

static int test_no_floor(void)
{
    rig r;
    if (stand(&r))
        return 1;
    r.in.senses.have |= BRODY_CORE_SENSE_FEET;
    for (int i = 0; i < BRODY_LEG_COUNT; i++) {
        r.in.senses.touch[i] = 1;
        r.in.senses.trusted[i] = 1;
    }
    rig_step(&r, 50);
    CHECK(r.reports[BRODY_REPORT_FOOT_NO_FLOOR] == 0, "no event with every foot touching");
    r.in.senses.touch[3] = 0;
    rig_step(&r, steps_for(0.25f));
    CHECK(r.reports[BRODY_REPORT_FOOT_NO_FLOOR] == 0, "0.25 s of no touch is not enough");
    rig_step(&r, steps_for(0.1f));
    CHECK(r.reports[BRODY_REPORT_FOOT_NO_FLOOR] == 1 && r.last_leg == 3, "one event for leg 3, got %d (leg %d)",
          r.reports[BRODY_REPORT_FOOT_NO_FLOOR], r.last_leg);
    rig_step(&r, steps_for(3.0f));
    CHECK(r.reports[BRODY_REPORT_FOOT_NO_FLOOR] == 1, "one event for one occurrence, got %d", r.reports[BRODY_REPORT_FOOT_NO_FLOOR]);
    r.in.senses.touch[3] = 1;
    rig_step(&r, 5);
    r.in.senses.touch[3] = 0;
    rig_step(&r, steps_for(0.4f));
    CHECK(r.reports[BRODY_REPORT_FOOT_NO_FLOOR] == 2, "the next occurrence is reported: %d", r.reports[BRODY_REPORT_FOOT_NO_FLOOR]);
    /* a sensor that is not trusted says nothing; neither does an old sample */
    r.in.senses.touch[3] = 1;
    rig_step(&r, 5);
    r.in.senses.trusted[5] = 0;
    r.in.senses.touch[5] = 0;
    rig_step(&r, steps_for(2.0f));
    CHECK(r.reports[BRODY_REPORT_FOOT_NO_FLOOR] == 2, "an untrusted sensor gave an event");
    r.in.senses.trusted[5] = 1;
    r.in.senses.feet_age_s = 1.0f;
    rig_step(&r, steps_for(2.0f));
    CHECK(r.reports[BRODY_REPORT_FOOT_NO_FLOOR] == 2, "an old sample gave an event");
    r.in.senses.feet_age_s = 0.0f;
    rig_step(&r, steps_for(0.4f));
    CHECK(r.reports[BRODY_REPORT_FOOT_NO_FLOOR] == 3 && r.last_leg == 5, "leg 5 with a fresh sample: %d", r.reports[BRODY_REPORT_FOOT_NO_FLOOR]);
    return 0;
}

static int test_no_floor_not_when_rest(void)
{
    rig r;
    rig_init(&r);
    r.in.senses.have = BRODY_CORE_SENSE_FEET;
    for (int i = 0; i < BRODY_LEG_COUNT; i++)
        r.in.senses.trusted[i] = 1;   /* nothing touches: the body is on its belly */
    rig_step(&r, steps_for(2.0f));
    CHECK(r.reports[BRODY_REPORT_FOOT_NO_FLOOR] == 0, "a body at rest gave an event");
    return 0;
}

int main(void)
{
    int rc = 0;
    rc |= test_no_senses();
    rc |= rc ? 0 : test_tipped();
    rc |= rc ? 0 : test_tipped_at_once_and_from_any_state();
    rc |= rc ? 0 : test_stale();
    rc |= rc ? 0 : test_level();
    rc |= rc ? 0 : test_level_rate();
    rc |= rc ? 0 : test_level_beyond();
    rc |= rc ? 0 : test_level_pose_on_top();
    rc |= rc ? 0 : test_level_not_walking();
    rc |= rc ? 0 : test_no_floor();
    rc |= rc ? 0 : test_no_floor_not_when_rest();
    if (rc)
        return 1;
    printf("balance: PASS\n");
    return 0;
}
