#ifndef BRODY_BODY_H
#define BRODY_BODY_H

/* The body: the program of the robot without the machine under it. Two halves, `legs` (the control
 * loop) and `link` (messages and watchdogs), with the core and the bus driver beneath. The machine
 * (msg.h) gives it five functions: bytes out, bytes in, the time, the power of the servos, a message
 * to the server; and a sixth, optional one, `sense`: the latest readings of the pressure of the feet and of the
 * inertial sensor (null for a machine that has none). The server's messages are pushed in. The machine calls brody_body_run whenever time
 * has passed or bytes have arrived. Portable C11: no input or output, no heap, `float` only. */

#include "brody/legs.h"
#include "brody/link.h"
#include "brody/msg.h"
#include "brody/senses.h"

const char *brody_body_version(void);

typedef struct {
    brody_machine m;
    brody_legs_loop legs;
    brody_link link;
    brody_senses senses;
} brody_body;

/* sizeof(brody_body), for callers that cannot see the header (the emulator, through ctypes). */
size_t brody_body_size(void);
/* The machine is copied. Nothing is sent before the first brody_body_run. */
void brody_body_init(brody_body *b, const brody_machine *m);
/* A message from the server (see brody_link_push). */
int brody_body_push(brody_body *b, const brody_msg_in *msg);
/* Run what can be run now. Returns the time (microseconds of the machine's clock) at which the body
 * wants to be called next, never earlier than the time of this call. Never waits. */
uint64_t brody_body_run(brody_body *b);
/* The status of the legs half, for tests and for the emulator's records. */
const brody_legs_status *brody_body_status(const brody_body *b);
/* What the body makes of the senses, at the last run (all zero if the machine has no `sense`). */
const brody_senses_status *brody_body_senses(const brody_body *b);

#endif
