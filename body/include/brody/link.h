#ifndef BRODY_LINK_H
#define BRODY_LINK_H

/* The link half of the body: the messages of the server and the watchdogs. It converts the units
 * (m/s to mm/s), queues the messages (not `stop`), raises the twist timeout (0.5 s) and the lost
 * link (5 s) on the time given by the machine, and sends `state`, `telemetry` and `event`. It knows
 * nothing of buses or servos: it hands commands down and takes the status up. */

#include "brody/msg.h"

#define BRODY_LINK_QUEUE 8

typedef struct {
    const brody_machine *m;
    void (*command)(void *user, const brody_event *ev);   /* down: to the legs half */
    void *command_user;

    brody_msg_in queue[BRODY_LINK_QUEUE];
    uint64_t arrived_us[BRODY_LINK_QUEUE];   /* when each queued message arrived: the twist watchdog counts from there */
    int head, count;
    uint32_t dropped;             /* messages refused: queue full, or no session */

    int session;
    uint64_t last_rx_us;
    int twist_active;
    uint64_t twist_deadline_us;
    uint64_t telemetry_next_us;

    int have_status;
    brody_legs_status st;         /* the last status from the legs */
    brody_senses_status senses;   /* the last status of the senses (all zero when the machine has none) */
    int sent_state, sent_moving, sent_fault;
    uint32_t seen_report_seq;
} brody_link;

void brody_link_init(brody_link *k, const brody_machine *m, void (*command)(void *user, const brody_event *ev), void *user);
/* A message from the server. `stop` acts at once, ahead of the queue (and drops the queued twists);
 * the rest wait for brody_link_run. Returns 0, or -1 if it was not taken (no session, queue full). */
int brody_link_push(brody_link *k, const brody_msg_in *msg);
/* Status from the legs half, up. */
void brody_link_status(brody_link *k, const brody_legs_status *st);
/* What the body makes of the senses, up: it goes in the telemetry. */
void brody_link_senses(brody_link *k, const brody_senses_status *st);
/* Deliver the queue, run the watchdogs, send what is due. Returns when it wants to be called next. */
uint64_t brody_link_run(brody_link *k, uint64_t now_us);

#endif
