#ifndef BRODY_MSG_H
#define BRODY_MSG_H

/* What body/ is made of, in plain structs: the machine under it, the messages with the server, and the
 * status that the legs half gives to the link half. Portable C11, no heap, no input or output. */

#include <stddef.h>
#include <stdint.h>

#include "brody/core.h"
#include "brody/params.h"

/* --- Messages with the server: C structs here; the JSON text of the protocol is a layer above (task 2.8). */

typedef enum {
    BRODY_MSG_NONE = 0,
    BRODY_MSG_HELLO,    /* opens the session (.version) */
    BRODY_MSG_STAND,
    BRODY_MSG_SIT,
    BRODY_MSG_TWIST,    /* .vx_m_s .vy_m_s .wz_rad_s: valid for BRODY_BODYCTL_TWIST_TIMEOUT_S */
    BRODY_MSG_POSE,     /* .z_m .roll_rad .pitch_rad .yaw_rad */
    BRODY_MSG_STOP      /* never queued behind other messages */
} brody_msg_in_kind;

typedef struct {
    int kind;           /* brody_msg_in_kind */
    int version;
    float vx_m_s, vy_m_s, wz_rad_s;
    float z_m, roll_rad, pitch_rad, yaw_rad;
} brody_msg_in;

typedef enum {
    BRODY_MSG_STATE = 1,      /* at every change */
    BRODY_MSG_TELEMETRY,      /* ten times a second */
    BRODY_MSG_EVENT           /* the reports of the core, the faults */
} brody_msg_out_kind;

typedef struct {
    int kind;                 /* brody_msg_out_kind */
    uint64_t time_us;         /* the time of the machine when it was made */
    /* state */
    int state;                /* brody_state */
    int moving;
    int fault;                /* the brody_report that caused the fault, or 0 */
    /* telemetry */
    float voltage_v;          /* lowest voltage of a servo, 0 if not read */
    float hottest_c;          /* hottest servo, 0 if not read */
    int hottest_servo;        /* its number (11 to 83), 0 if none */
    uint8_t contact[BRODY_LEG_COUNT];     /* 1 if the leg carries load (order of brody_legs[]) */
    int16_t load[BRODY_LEG_COUNT];        /* largest load of the three servos of the leg, thousandths of the maximum torque */
    uint32_t cycle_us[BRODY_BUS_COUNT];   /* time of the last control cycle on each bus: first read to last write */
    uint32_t failed_packets[BRODY_BUS_COUNT];  /* answers lost or damaged, since the start */
    uint32_t overruns;        /* control cycles that did not fit in their period, since the start */
    /* event */
    int event;                /* brody_report */
    int servo;                /* the servo number that caused it, 0 if none */
    int bus;                  /* the bus, -1 if none */
} brody_msg_out;

/* --- The machine: the whole border. Nothing else is asked of what the body runs on. ------------------ */

typedef struct {
    void *user;
    /* send bytes on bus 0 (A) or 1 (B); does not wait */
    void (*bus_send)(void *user, int bus, const uint8_t *data, size_t len);
    /* take the bytes that have arrived on the bus, at most `max`; returns how many; does not wait */
    size_t (*bus_recv)(void *user, int bus, uint8_t *out, size_t max);
    /* the time now, microseconds from any start */
    uint64_t (*now_us)(void *user);
    /* the power of the servos, through the leg hub: 1 on, 0 off */
    void (*power)(void *user, int on);
    /* send a message to the server (the machine copies it) */
    void (*send)(void *user, const brody_msg_out *msg);
} brody_machine;

/* --- Between the two halves: commands down, status up. ------------------------------------------------ */

/* Commands down are the events of the core (core.h), in its units (millimetres): the link converts. */

typedef struct {
    brody_state state;
    int moving;
    int torque;               /* the torque is on (as written to the servos) */
    int power;                /* the power of the servos is on */
    int fault;                /* brody_report of the cause while the body is in a fault or sits down for one, else 0 */
    /* the last report of the core, new when report_seq has changed */
    uint32_t report_seq;
    brody_report report;
    int report_servo;         /* servo number for a fault, else 0 */
    int report_bus;           /* bus for a fault, else -1 */
    /* readings of the last cycle */
    float voltage_v;
    float hottest_c;
    int hottest_servo;
    uint8_t contact[BRODY_LEG_COUNT];
    int16_t load[BRODY_LEG_COUNT];
    uint32_t cycle_us[BRODY_BUS_COUNT];
    uint32_t failed_packets[BRODY_BUS_COUNT];
    uint32_t overruns;
    uint32_t cycles;
} brody_legs_status;

#endif
