#ifndef BRODY_CORE_H
#define BRODY_CORE_H

#include "brody/gait.h"
#include "brody/params.h"
#include "brody/posture.h"

/* The core: a pure step function. The caller owns a brody_core, calls brody_core_init once, delivers
 * the events with brody_core_event (between steps) and calls brody_core_step every control period
 * (BRODY_CONTROL_PERIOD_MS). No input or output, no heap, no clock: time is the `dt` of the step.
 * Timers that depend on messages (no twist for 0.5 s, no link for 5 s) live in body/, which only
 * delivers the event. The one timer of the core is standing still for too long.
 * Joint index in the arrays of 24: 3 * leg + joint, as in posture.h. */

const char *brody_core_version(void);

typedef enum {
    BRODY_STATE_REST,
    BRODY_STATE_STANDING_UP,
    BRODY_STATE_STANDING,
    BRODY_STATE_WALKING,
    BRODY_STATE_SITTING_DOWN,
    BRODY_STATE_FAULT
} brody_state;

typedef enum {
    BRODY_EV_NONE = 0,
    /* commands */
    BRODY_EV_STAND,
    BRODY_EV_SIT,
    BRODY_EV_STOP,
    BRODY_EV_TWIST,            /* uses .twist */
    BRODY_EV_POSE,             /* uses .pose */
    /* raised by the watchdogs and the sensors of the body */
    BRODY_EV_TWIST_TIMEOUT,    /* 0.5 s without a new twist */
    BRODY_EV_LINK_LOST,        /* 5 s without a link */
    BRODY_EV_BATTERY_LOW,
    BRODY_EV_EDGE,             /* an edge or an obstacle ahead */
    BRODY_EV_SERVO_FAULT,      /* a servo is hot or overloaded */
    BRODY_EV_BUS_FAULT,        /* a bus does not answer */
    BRODY_EV_TIPPED,           /* the body tipped over */
    BRODY_EV_FAULT_CLEARED     /* the cause of the fault has gone */
} brody_event_kind;

typedef struct {
    brody_event_kind kind;
    brody_twist twist;
    brody_pose pose;
} brody_event;

typedef enum {
    BRODY_EVR_ACCEPTED,   /* it acted: a change of state, of pose, of twist, or a cause noted */
    BRODY_EVR_IGNORED,    /* nothing to do in this state; no change */
    BRODY_EVR_REFUSED     /* it cannot be done (a pose out of range, a start without angles, a sit in a fault that has not cleared); no change of state */
} brody_event_result;

/* The code of the event the core reports to the body (at most one per step; the rest wait). */
typedef enum {
    BRODY_REPORT_NONE = 0,
    BRODY_REPORT_STAND_REFUSED,    /* no valid angles from the servos, or the body is in fault */
    BRODY_REPORT_SIT_REFUSED,      /* in fault, and the cause has not gone */
    BRODY_REPORT_POSE_REFUSED,     /* out of range, or not standing */
    BRODY_REPORT_EDGE,
    BRODY_REPORT_IDLE_TIMEOUT,
    BRODY_REPORT_LINK_LOST,
    BRODY_REPORT_BATTERY_LOW,
    BRODY_REPORT_SERVO_FAULT,
    BRODY_REPORT_BUS_FAULT,
    BRODY_REPORT_TIPPED
} brody_report;

typedef struct {
    float angle_rad[BRODY_SERVO_COUNT];   /* the angles read from the servos */
    int valid;                            /* 0 if they could not be read, or not all of them */
} brody_core_in;

typedef struct {
    float goal_rad[BRODY_SERVO_COUNT];    /* goal angle of each joint */
    int torque;                           /* 1: torque on */
    brody_state state;
    int moving;                           /* the goals are moving: a sequence, a change of pose, or walking */
    brody_report report;                  /* BRODY_REPORT_NONE or one event */
    float height_mm;                      /* height of the femur axes above the floor, as planned */
    brody_pose pose;                      /* the pose being applied (standing, walking) */
} brody_core_out;

typedef struct {
    brody_state state;
    int sub;
    int then_fault, want_stand, pending_sit, cause_active;
    int pending_pose;                     /* a pose waits for the feet to come back to their places */
    brody_pose pose_req;
    brody_gait gait;
    int torque;
    float goal[BRODY_SERVO_COUNT];
    brody_twist twist;
    brody_pose pose, pose_from, pose_to;
    float pose_t, pose_T;
    float seq_u, seq_rate, seq_dir;
    float seq_floor;                      /* the sequence run backwards stops here: 0, or the time at which the body has risen */
    float engage_t, engage_T, engage_from[BRODY_SERVO_COUNT], engage_to[BRODY_SERVO_COUNT];
    float seq_start;                      /* where the sequence begins after the engage: 0, or the time of the rise (feet at the standing reach) */
    float idle_t;
    float height_mm;
    float idle_timeout_s;                 /* default BRODY_POSTURE_IDLE_TIMEOUT_S; a test may change it */
    int reports[4], n_reports;
} brody_core;

/* State `rest`, torque off, goals at the rest pose. */
void brody_core_init(brody_core *core);

/* Choose the gait (BRODY_GAIT_TETRAPOD, the default, or BRODY_GAIT_WAVE). Allowed at rest and while
 * standing; returns 1 if it was taken, 0 if not (the body is walking, rising, sitting or in a fault). */
int brody_core_set_gait(brody_core *core, brody_gait_kind kind);

/* Deliver one event. `ev` null or an unknown kind: BRODY_EVR_REFUSED. */
brody_event_result brody_core_event(brody_core *core, const brody_event *ev);

/* One control period of `dt` seconds. `in` may be null (as angles not valid). */
void brody_core_step(brody_core *core, float dt, const brody_core_in *in, brody_core_out *out);

#endif
