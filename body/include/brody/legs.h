#ifndef BRODY_LEGS_H
#define BRODY_LEGS_H

/* The legs half of the body: the control loop. Every control period it reads the 12 servos of each
 * bus (both buses at once), turns steps into angles, raises the events that the readings call for,
 * steps the core, and writes goals (and the torque) to both buses. It switches the power of the
 * servos. It never waits: it is called with the time, and says when it wants to be called next. */

#include "brody/bus.h"
#include "brody/core.h"
#include "brody/msg.h"

#define BRODY_LEGS_PER_BUS 12

typedef struct {
    const brody_machine *m;
    brody_core core;
    brody_bus bus[BRODY_BUS_COUNT];
    brody_legs_status st;

    int started;
    uint64_t next_tick_us, cycle_start_us, last_step_us;
    int phase;                    /* 0 idle, 1 reading, 2 writing */
    int overrun_counted;
    int bus_active;               /* this cycle talks on the buses */
    uint8_t busy[BRODY_BUS_COUNT];
    uint8_t todo[BRODY_BUS_COUNT];     /* what is left to write on the bus: bit 0 goals, bit 1 torque */
    uint8_t torque_value;         /* the value of the torque-enable write of this cycle */
    uint64_t end_us[BRODY_BUS_COUNT];
    brody_goal goals[BRODY_BUS_COUNT][BRODY_LEGS_PER_BUS];

    uint8_t ids[BRODY_BUS_COUNT][BRODY_LEGS_PER_BUS];
    uint8_t index[BRODY_BUS_COUNT][BRODY_LEGS_PER_BUS];   /* index of the servo in the arrays of 24 */
    uint8_t n[BRODY_BUS_COUNT];

    int power_on;
    uint64_t power_ready_us;
    int torque_written;           /* what the servos were last told */
    int pending_stand;

    /* the health of the servos */
    float angle[BRODY_SERVO_COUNT];
    uint8_t miss[BRODY_SERVO_COUNT];
    int bus_cause, servo_cause;   /* an event has been raised for a cause that has not been cleared */
    int cause_servo, cause_bus;
    int healthy_cycles;
    int low_cycles, battery_low_raised;

    /* what the body makes of the senses, as of the last time it looked (brody_legs_set_senses) */
    brody_senses_status senses;
    uint64_t senses_us;
} brody_legs_loop;

/* Prepare the half. `m` stays valid. The core starts in `rest`, the power off. */
void brody_legs_init(brody_legs_loop *l, const brody_machine *m);
/* A command from the link. Never waits; a stand while the power is off switches it on and waits for the servos. */
void brody_legs_command(brody_legs_loop *l, const brody_event *ev);
/* Run what can be run at `now_us`. Returns the time at which it wants to be called next (the machine
 * calls it earlier if bytes arrive). */
uint64_t brody_legs_run(brody_legs_loop *l, uint64_t now_us);
const brody_legs_status *brody_legs_status_get(const brody_legs_loop *l);
/* What the body makes of the senses, as of `now_us`: the core is given it, with the ages grown to the time it is stepped.
 * Never called, or called with an all-zero status (no senses), the core behaves as it did before them. */
void brody_legs_set_senses(brody_legs_loop *l, const brody_senses_status *s, uint64_t now_us);

#endif
