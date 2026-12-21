/* The link half alone, on a scripted clock: units, the queue, `stop` ahead of it, the watchdogs (0.5 s and
 * 5 s, not before), the messages out. */
#include "harness.h"

typedef struct {
    sim_base base;
    brody_event cmd[64];
    int n_cmd;
} sim;

static void on_command(void *u, const brody_event *ev)
{
    sim *s = u;
    if (s->n_cmd < 64) {
        s->cmd[s->n_cmd++] = *ev;
    }
}

static brody_machine machine(sim *s)
{
    brody_machine m;
    memset(&m, 0, sizeof m);
    m.user = s;
    m.now_us = sim_now;
    m.power = sim_power;
    m.send = sim_send;
    return m;
}

static brody_legs_status status(brody_state st)
{
    brody_legs_status s;
    memset(&s, 0, sizeof s);
    s.state = st;
    s.report_bus = -1;
    return s;
}

static void open_session(brody_link *k, sim *s)
{
    brody_msg_in m = msg(BRODY_MSG_HELLO);
    m.version = 1;
    EQ(brody_link_push(k, &m), 0);
    (void)s;
}

static void test_units(void)
{
    static sim s;
    brody_machine m = machine(&s);
    brody_link k;
    brody_msg_in t = msg(BRODY_MSG_TWIST), p = msg(BRODY_MSG_POSE);
    memset(&s, 0, sizeof s);
    brody_link_init(&k, &m, on_command, &s);
    open_session(&k, &s);
    t.vx_m_s = 0.1f;
    t.vy_m_s = -0.05f;
    t.wz_rad_s = 0.3f;
    p.z_m = 0.085f;
    p.roll_rad = 0.1f;
    p.pitch_rad = -0.05f;
    p.yaw_rad = 0.02f;
    EQ(brody_link_push(&k, &t), 0);
    EQ(brody_link_push(&k, &p), 0);
    (void)brody_link_run(&k, 0);
    EQ(s.n_cmd, 2);
    EQ(s.cmd[0].kind, BRODY_EV_TWIST);
    CHECK(s.cmd[0].twist.vx_mm_s > 99.99f && s.cmd[0].twist.vx_mm_s < 100.01f);
    CHECK(s.cmd[0].twist.vy_mm_s > -50.01f && s.cmd[0].twist.vy_mm_s < -49.99f);
    CHECK(s.cmd[0].twist.wz_rad_s > 0.2999f && s.cmd[0].twist.wz_rad_s < 0.3001f);
    EQ(s.cmd[1].kind, BRODY_EV_POSE);
    CHECK(s.cmd[1].pose.z_mm > 84.99f && s.cmd[1].pose.z_mm < 85.01f);
    CHECK(s.cmd[1].pose.roll_rad > 0.0999f && s.cmd[1].pose.roll_rad < 0.1001f);
    CHECK(s.cmd[1].pose.pitch_rad < -0.0499f && s.cmd[1].pose.pitch_rad > -0.0501f);
    CHECK(s.cmd[1].pose.yaw_rad > 0.0199f && s.cmd[1].pose.yaw_rad < 0.0201f);
}

static void test_no_session(void)
{
    static sim s;
    brody_machine m = machine(&s);
    brody_link k;
    brody_msg_in stand = msg(BRODY_MSG_STAND), stop = msg(BRODY_MSG_STOP);
    memset(&s, 0, sizeof s);
    brody_link_init(&k, &m, on_command, &s);
    EQ(brody_link_push(&k, &stand), BRODY_LINK_NO_SESSION);   /* no hello yet */
    EQ(k.dropped, 1);
    EQ(brody_link_push(&k, &stop), 0);     /* stop is always taken */
    EQ(s.n_cmd, 1);
    EQ(s.cmd[0].kind, BRODY_EV_STOP);
    CHECK(brody_link_run(&k, 0) == UINT64_MAX);   /* nothing to wait for */
}

static void test_stop_passes_the_queue(void)
{
    static sim s;
    brody_machine m = machine(&s);
    brody_link k;
    brody_msg_in tw = msg(BRODY_MSG_TWIST), st = msg(BRODY_MSG_STAND), pose = msg(BRODY_MSG_POSE), stop = msg(BRODY_MSG_STOP);
    memset(&s, 0, sizeof s);
    brody_link_init(&k, &m, on_command, &s);
    open_session(&k, &s);
    tw.vx_m_s = 0.1f;
    EQ(brody_link_push(&k, &st), 0);
    EQ(brody_link_push(&k, &tw), 0);
    EQ(brody_link_push(&k, &pose), 0);
    EQ(s.n_cmd, 0);                        /* all three wait for the run */
    EQ(brody_link_push(&k, &stop), 0);
    EQ(s.n_cmd, 1);                        /* stop is already down, ahead of them */
    EQ(s.cmd[0].kind, BRODY_EV_STOP);
    (void)brody_link_run(&k, 0);
    EQ(s.n_cmd, 3);                        /* stand and pose in order; the queued twist was dropped by the stop */
    EQ(s.cmd[1].kind, BRODY_EV_STAND);
    EQ(s.cmd[2].kind, BRODY_EV_POSE);
}

static void test_queue_full(void)
{
    static sim s;
    brody_machine m = machine(&s);
    brody_link k;
    brody_msg_in st = msg(BRODY_MSG_STAND);
    int i;
    memset(&s, 0, sizeof s);
    brody_link_init(&k, &m, on_command, &s);
    open_session(&k, &s);
    for (i = 0; i < BRODY_LINK_QUEUE; i++) {
        EQ(brody_link_push(&k, &st), 0);
    }
    EQ(brody_link_push(&k, &st), BRODY_LINK_QUEUE_FULL);   /* not the same answer as no session */
    EQ(k.dropped, 1);
    (void)brody_link_run(&k, 0);
    EQ(s.n_cmd, BRODY_LINK_QUEUE);
}

static void test_twist_watchdog(void)
{
    static sim s;
    brody_machine m = machine(&s);
    brody_link k;
    brody_msg_in tw = msg(BRODY_MSG_TWIST);
    uint64_t next;
    memset(&s, 0, sizeof s);
    brody_link_init(&k, &m, on_command, &s);
    s.base.now = 1000000;
    open_session(&k, &s);
    tw.vx_m_s = 0.1f;
    EQ(brody_link_push(&k, &tw), 0);
    next = brody_link_run(&k, s.base.now);
    EQ(s.n_cmd, 1);
    CHECK(next <= 1500000);                /* it wants to be called by the time the twist runs out */
    s.base.now = 1499999;
    (void)brody_link_run(&k, s.base.now);
    EQ(s.n_cmd, 1);                        /* not before */
    s.base.now = 1500000;
    (void)brody_link_run(&k, s.base.now);
    EQ(s.n_cmd, 2);
    EQ(s.cmd[1].kind, BRODY_EV_TWIST_TIMEOUT);
    s.base.now = 1600000;
    (void)brody_link_run(&k, s.base.now);
    EQ(s.n_cmd, 2);                        /* once */

    /* a new twist renews it, counted from its arrival; a zero twist needs no watchdog */
    s.n_cmd = 0;
    s.base.now = 2000000;
    EQ(brody_link_push(&k, &tw), 0);
    (void)brody_link_run(&k, s.base.now);
    s.base.now = 2400000;
    EQ(brody_link_push(&k, &tw), 0);
    (void)brody_link_run(&k, s.base.now);
    s.base.now = 2899999;
    (void)brody_link_run(&k, s.base.now);
    EQ(s.n_cmd, 2);
    s.base.now = 2900000;
    (void)brody_link_run(&k, s.base.now);
    EQ(s.n_cmd, 3);
    EQ(s.cmd[2].kind, BRODY_EV_TWIST_TIMEOUT);
    s.n_cmd = 0;
    tw.vx_m_s = 0.0f;
    s.base.now = 3000000;
    EQ(brody_link_push(&k, &tw), 0);
    (void)brody_link_run(&k, s.base.now);
    s.base.now = 3600000;
    (void)brody_link_run(&k, s.base.now);
    EQ(s.n_cmd, 1);                        /* only the zero twist itself */
}

static void test_link_watchdog(void)
{
    static sim s;
    brody_machine m = machine(&s);
    brody_link k;
    brody_msg_in st = msg(BRODY_MSG_STAND);
    int i, lost = 0;
    memset(&s, 0, sizeof s);
    brody_link_init(&k, &m, on_command, &s);
    s.base.now = 100;
    open_session(&k, &s);
    s.base.now = 2000100;
    EQ(brody_link_push(&k, &st), 0);       /* any message counts */
    (void)brody_link_run(&k, s.base.now);
    s.n_cmd = 0;
    s.base.now = 7000099;
    (void)brody_link_run(&k, s.base.now);
    for (i = 0; i < s.n_cmd; i++) {
        lost += s.cmd[i].kind == BRODY_EV_LINK_LOST;
    }
    EQ(lost, 0);                           /* 4.999999 s after the last message: not yet */
    s.base.now = 7000100;
    (void)brody_link_run(&k, s.base.now);
    lost = 0;
    for (i = 0; i < s.n_cmd; i++) {
        lost += s.cmd[i].kind == BRODY_EV_LINK_LOST;
    }
    EQ(lost, 1);
    s.base.now = 9000000;
    (void)brody_link_run(&k, s.base.now);
    lost = 0;
    for (i = 0; i < s.n_cmd; i++) {
        lost += s.cmd[i].kind == BRODY_EV_LINK_LOST;
    }
    EQ(lost, 1);                           /* the session is closed: once (the events of both runs are in the log) */
    EQ(brody_link_push(&k, &st), BRODY_LINK_NO_SESSION);      /* and needs a new hello */
}

static void test_messages_out(void)
{
    static sim s;
    brody_machine m = machine(&s);
    brody_link k;
    brody_legs_status st = status(BRODY_STATE_REST);
    uint64_t t;
    int n_tel = 0, i;
    memset(&s, 0, sizeof s);
    brody_link_init(&k, &m, on_command, &s);
    brody_link_status(&k, &st);
    EQ(count_out(&s.base, BRODY_MSG_STATE), 1);        /* the first state */
    brody_link_status(&k, &st);
    EQ(count_out(&s.base, BRODY_MSG_STATE), 1);        /* no change, no message */
    open_session(&k, &s);
    EQ(count_out(&s.base, BRODY_MSG_STATE), 2);        /* a new session is told the state */
    open_session(&k, &s);
    EQ(count_out(&s.base, BRODY_MSG_STATE), 2);        /* a hello in a session is only a sign of life */
    st.state = BRODY_STATE_STANDING_UP;
    st.moving = 1;
    brody_link_status(&k, &st);
    EQ(count_out(&s.base, BRODY_MSG_STATE), 3);
    EQ(s.base.out[s.base.n_out - 1].state, BRODY_STATE_STANDING_UP);

    st.report = BRODY_REPORT_BUS_FAULT;
    st.report_seq = 1;
    st.report_servo = 33;
    st.report_bus = 0;
    brody_link_status(&k, &st);
    EQ(count_out(&s.base, BRODY_MSG_EVENT), 1);
    EQ(s.base.out[s.base.n_out - 1].event, BRODY_REPORT_BUS_FAULT);
    EQ(s.base.out[s.base.n_out - 1].servo, 33);
    brody_link_status(&k, &st);
    EQ(count_out(&s.base, BRODY_MSG_EVENT), 1);        /* once for each report */

    /* telemetry: ten times a second, on a grid, none before the first tenth */
    st.voltage_v = 12.1f;
    st.cycle_us[0] = 6600;
    st.overruns = 2;
    brody_link_status(&k, &st);
    for (t = 0; t <= 2000000; t += 5000) {
        s.base.now = t;
        (void)brody_link_run(&k, t);
        if (t == 99999) {
            EQ(count_out(&s.base, BRODY_MSG_TELEMETRY), 0);
        }
        (void)n_tel;
    }
    EQ(count_out(&s.base, BRODY_MSG_TELEMETRY), 20);
    for (i = 0; i < s.base.n_out; i++) {
        if (s.base.out[i].kind == BRODY_MSG_TELEMETRY) {
            CHECK(s.base.out[i].voltage_v > 12.0f);
            EQ(s.base.out[i].cycle_us[0], 6600);
            EQ(s.base.out[i].overruns, 2);
        }
    }
}

int main(void)
{
    test_units();
    test_no_session();
    test_stop_passes_the_queue();
    test_queue_full();
    test_twist_watchdog();
    test_link_watchdog();
    test_messages_out();
    printf("body_link: %s\n", failures ? "FAIL" : "PASS");
    return failures ? 1 : 0;
}
