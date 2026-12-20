#ifndef BRODY_CORE_H
#define BRODY_CORE_H

#include <stdint.h>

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
    BRODY_REPORT_TIPPED,           /* the sensed attitude has been beyond the limit long enough (or the event BRODY_EV_TIPPED): a fault */
    BRODY_REPORT_IMU_STALE,        /* the inertial sensor gives no new samples: the turned-over rule and the levelling wait for it */
    BRODY_REPORT_FOOT_NO_FLOOR,    /* a foot held in stance does not touch the floor (`report_leg` says which) */
    BRODY_REPORT_LEVEL_LIMIT       /* the levelling has reached what the legs can do and the body is still not level */
} brody_report;

/* Bit 3 * leg + joint of `read_mask`: the joint was read in this period. */
#define BRODY_READ_ALL ((1u << BRODY_SERVO_COUNT) - 1u)

/* What the body senses (design D13, body/include/brody/senses.h), as it stood at this period. With `have` zero the core ignores
 * all of it and behaves as it did before the senses. */
#define BRODY_CORE_SENSE_FEET 1u
#define BRODY_CORE_SENSE_IMU 2u

typedef struct {
    unsigned have;                        /* BRODY_CORE_SENSE_FEET: the feet have given a sample; BRODY_CORE_SENSE_IMU: the inertial sensor has */
    float roll_rad, pitch_rad;            /* the attitude from the inertial sensor, with the signs of posture.h (positive roll lifts the left side) */
    float imu_age_s;                      /* the age of that reading */
    uint8_t touch[BRODY_LEG_COUNT];       /* the touch of each foot (order of brody_legs[]) */
    uint8_t trusted[BRODY_LEG_COUNT];     /* 1: that touch comes from the pressure sensor of the foot, 0: from the load of its servos */
    float feet_age_s;                     /* the age of the last sample of the feet */
} brody_core_senses;

typedef struct {
    float angle_rad[BRODY_SERVO_COUNT];   /* the angles read from the servos; for a joint that was not read, the last angle that was */
    uint32_t read_mask;                   /* the joints that answered in this period (BRODY_READ_ALL: all); 0 if nothing is known */
    int valid;                            /* 0 if they could not be read, or not all of them */
    brody_core_senses senses;
} brody_core_in;

typedef struct {
    float goal_rad[BRODY_SERVO_COUNT];    /* goal angle of each joint */
    int torque;                           /* 1: torque on */
    brody_state state;
    int moving;                           /* the goals are moving: a sequence, a change of pose, or walking */
    brody_report report;                  /* BRODY_REPORT_NONE or one event */
    int report_leg;                       /* for BRODY_REPORT_FOOT_NO_FLOOR: the leg (order of brody_legs[]); else -1 */
    float level_roll_rad, level_pitch_rad;  /* what the levelling has added to the pose that was asked (zero unless standing on a slope) */
    float height_mm;                      /* height of the femur axes above the floor, as planned */
    brody_pose pose;                      /* the pose being applied (standing, walking) */
    unsigned air_mask;                    /* bit `leg` (order of brody_legs[]) set: the foot carries nothing, as the goals say: in the air (a swing, a landing,
                                           * a foot lifted in the sequence), or the body is on its belly (rest, a fault, the engage). The pressure of the foot may be zeroed */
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
    int reports[4], report_leg[4], n_reports;

    /* The senses (core.c, "What the senses make the core do"). */
    float tip_t, tip_clear_t;             /* how long the attitude has been beyond the limit, and (in a turned-over fault) within the clear limit */
    int tip_active;                       /* the cause of a turned-over fault is there */
    int imu_stale_reported;
    float trim_roll, trim_pitch;          /* the part of `pose` that the levelling has added to the pose asked */
    int level_gave_up;
    float nofloor_t[BRODY_LEG_COUNT];
    int nofloor_reported[BRODY_LEG_COUNT];

    /* The sitting down after a fault: which joints do not answer, and what the legs with a silent joint do. */
    int down_plan;                        /* the plan is made at the first step after the fault, from that step's `in` */
    int clearing;                         /* some foot is being taken off the floor before the body goes down */
    int clear_stage;                      /* 0 the feet in the air land, 1 the body rises a little, 2 the legs open */
    float clear_t, clear_T;
    uint32_t silent;                      /* joints that did not answer when the plan was made (bit 3 * leg + joint) */
    float held[BRODY_SERVO_COUNT];        /* the last angle read of a silent joint: its goal, so that nothing jumps when it answers */
    int leg_mode[BRODY_LEG_COUNT];        /* LEG_PLAIN, LEG_OPEN_TIBIA, LEG_RAISE_FEMUR or LEG_COXA_HELD (core.c) */
    float clear_from[BRODY_LEG_COUNT], clear_to[BRODY_LEG_COUNT];   /* the joint that moves: from the angle read to the one that clears the floor */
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
