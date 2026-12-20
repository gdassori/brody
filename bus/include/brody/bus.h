#ifndef BRODY_BUS_H
#define BRODY_BUS_H

/* The driver of the servo bus: portable C11, no heap, no input or output, and it never waits.
 *
 * One `brody_bus` is one half-duplex bus. The caller owns it and drives it with four things: it
 * starts a transaction, takes the bytes to send, gives the bytes that have arrived, and polls. Every
 * call that can matter for time is given `now_us`, a 64-bit count of microseconds from any start.
 * The driver reads no clock and touches no port: the serial port (the fake wire on the PC, a UART on
 * the controller) is the caller's. See bus/README.md. */

#include <stddef.h>
#include <stdint.h>

#include "brody/sts.h"

#ifdef __cplusplus
extern "C" {
#endif

const char *brody_bus_version(void);

/* Fixed sizes. A packet has at most 250 bytes (as in the maker's library). */
#define BRODY_BUS_MAX_SERVOS 16 /* servos in one sync write or sync read */
#define BRODY_BUS_MAX_DATA 32 /* bytes of one servo in one transaction */
#define BRODY_BUS_TX_CAP 256
#define BRODY_BUS_RX_CAP 640 /* 16 answers of 6 + 32 bytes */

/* Codes: each its own. A servo that answers cleanly has BRODY_BUS_OK. */
typedef enum {
    BRODY_BUS_OK = 0,
    BRODY_BUS_ERR_BUSY, /* a transaction was started while another runs (the running one is not touched) */
    BRODY_BUS_ERR_BAD_ARGS, /* a number above 253, a length of 0 or too long, a duplicate, an empty list */
    BRODY_BUS_ERR_TIMEOUT, /* no byte of the answer arrived in time (or the bytes to send were never taken) */
    BRODY_BUS_ERR_BAD_CHECKSUM, /* the answer is complete and damaged */
    BRODY_BUS_ERR_SHORT, /* the answer began and stopped before its end */
    BRODY_BUS_ERR_WRONG_ID, /* a whole answer, from a number that was not asked */
    BRODY_BUS_ERR_FRAMING, /* bytes arrived, and none of them is the start of an answer */
    BRODY_BUS_ERR_SERVO /* the answer is good and its error byte is not zero (see servo_error) */
} brody_bus_err;

typedef enum {
    BRODY_BUS_IDLE = 0, /* nothing was started yet */
    BRODY_BUS_BUSY,
    BRODY_BUS_DONE, /* every servo of the transaction is OK */
    BRODY_BUS_FAILED /* at least one is not: brody_bus_error(), and the status of each servo */
} brody_bus_state;

typedef struct {
    uint32_t baud; /* bits per second; a byte is 10 bits */
    uint32_t answer_delay_us; /* what a servo waits before it answers */
    uint32_t margin_us; /* what is added to the time an answer should take */
    uint32_t recover_us; /* quiet time before the next request after a damaged or cut answer (0: none): the
                            servos drop the half packet they heard when the line has been silent this long */
    uint8_t echo; /* 1 if the port hears its own bytes: they are skipped. The fake wire's default is 0. */
} brody_bus_config;

typedef struct {
    brody_bus_config cfg;
    uint32_t byte_us;
    uint8_t state; /* brody_bus_state */
    uint8_t kind; /* what the transaction is */
    uint8_t addr;
    uint8_t dlen; /* bytes of data of one servo */
    uint8_t count; /* servos in the transaction (entries of the result) */
    uint8_t reply; /* 1 if answers are expected */
    uint8_t tx_len, tx_taken;
    uint8_t echo_skip;
    uint8_t ids[BRODY_BUS_MAX_SERVOS];
    uint8_t status[BRODY_BUS_MAX_SERVOS]; /* brody_bus_err of each servo */
    uint8_t servo_error[BRODY_BUS_MAX_SERVOS];
    uint8_t data_len[BRODY_BUS_MAX_SERVOS];
    uint8_t rx_dirty;
    uint8_t pad;
    uint16_t rx_len;
    uint64_t tx_ready_us; /* the bytes are not given out before this time (the quiet time after an error) */
    uint64_t quiet_until_us;
    uint64_t tx_end_us; /* when the bytes taken so far have left, at the baud rate */
    uint64_t deadline_us;
    uint32_t reply_us; /* what the answers take, from the end of the request */
    uint8_t tx[BRODY_BUS_TX_CAP];
    uint8_t rx[BRODY_BUS_RX_CAP];
    uint8_t data[BRODY_BUS_MAX_SERVOS][BRODY_BUS_MAX_DATA];
} brody_bus;

/* Prepare the struct (everything is cleared). Returns BRODY_BUS_ERR_BAD_ARGS for a baud rate of 0. */
brody_bus_err brody_bus_init(brody_bus *b, const brody_bus_config *cfg);

/* --- Start a transaction. Each returns BRODY_BUS_OK, BRODY_BUS_ERR_BUSY or BRODY_BUS_ERR_BAD_ARGS.
 * A transaction can be started when the state is not BUSY (idle, done or failed): the bytes left over
 * from the last one are thrown away. */
brody_bus_err brody_bus_ping(brody_bus *b, uint8_t id, uint64_t now_us);
brody_bus_err brody_bus_read(brody_bus *b, uint8_t id, uint8_t addr, uint8_t len, uint64_t now_us);
/* A write to BRODY_BROADCAST_ID has no answer. */
brody_bus_err brody_bus_write(brody_bus *b, uint8_t id, uint8_t addr, const uint8_t *data, uint8_t len,
                              uint64_t now_us);
/* `data` is n rows of `len` bytes, row i for ids[i]. No answer. */
brody_bus_err brody_bus_sync_write(brody_bus *b, uint8_t addr, uint8_t len, const uint8_t *ids,
                                   const uint8_t *data, uint8_t n, uint64_t now_us);
/* One request, one answer from each of `ids`, in this order. */
brody_bus_err brody_bus_sync_read(brody_bus *b, uint8_t addr, uint8_t len, const uint8_t *ids, uint8_t n,
                                  uint64_t now_us);

/* --- The wire. */
/* The bytes to put on the wire: copies up to `max` of what is left, returns how many. It returns 0
 * while the quiet time after a failed transaction has not passed: ask again later. */
size_t brody_bus_tx_take(brody_bus *b, uint8_t *out, size_t max, uint64_t now_us);
/* The bytes that have arrived, in any pieces, also none. What arrives while no transaction runs is dropped. */
void brody_bus_rx(brody_bus *b, const uint8_t *data, size_t len, uint64_t now_us);
/* Where the transaction stands. Call it as often as you like; the answer changes only with the bytes and the time. */
brody_bus_state brody_bus_poll(brody_bus *b, uint64_t now_us);
/* When the running transaction gives up, in the clock of the caller. */
uint64_t brody_bus_deadline(const brody_bus *b);
/* When it is worth polling next if no byte arrives before: the end of the quiet time while the request is
 * waiting for it, the end of the bytes sent for a transaction with no answer, the deadline for the others. A hint for a caller that sleeps between polls. */
uint64_t brody_bus_next_poll(const brody_bus *b);
/* sizeof(brody_bus), for callers that cannot see the header (the emulator, through ctypes). */
size_t brody_bus_size(void);

/* --- The results, valid when the state is DONE or FAILED. */
/* The first servo that is not OK, or BRODY_BUS_OK. */
brody_bus_err brody_bus_error(const brody_bus *b);
/* Entries of the result: 1 for ping, read and write (0 for a write with no answer), n for a sync read. */
size_t brody_bus_result_count(const brody_bus *b);
brody_bus_err brody_bus_result_status(const brody_bus *b, size_t i);
/* The error byte of the servo, with its bits (BRODY_STS_ERR_*); it is set when the status is SERVO. */
uint8_t brody_bus_result_servo_error(const brody_bus *b, size_t i);
/* The bytes read from servo i (valid when its status is OK or SERVO); *len gets their number. */
const uint8_t *brody_bus_result_data(const brody_bus *b, size_t i, size_t *len);

/* --- What the control loop needs, on top of sync write and sync read. */
typedef struct {
    uint8_t acceleration;
    int16_t position; /* steps; the sign goes to bit 15 as the servo has it */
    uint16_t time; /* ms; 0 for none */
    uint16_t speed; /* steps/s */
} brody_goal;

typedef struct {
    int16_t position; /* steps */
    int16_t speed; /* steps/s */
    int16_t load; /* thousandths of the maximum torque, signed */
    uint8_t voltage; /* 0.1 V */
    uint8_t temperature; /* degrees C */
} brody_servo_state;

/* Acceleration, goal position, goal time and goal speed of n servos: one sync write of 7 bytes each. */
brody_bus_err brody_bus_write_goals(brody_bus *b, const uint8_t *ids, const brody_goal *goals, uint8_t n,
                                    uint64_t now_us);
/* Position, speed, load, voltage and temperature of n servos: one sync read of 8 bytes each. */
brody_bus_err brody_bus_read_states(brody_bus *b, const uint8_t *ids, uint8_t n, uint64_t now_us);
/* The state of servo i of the last brody_bus_read_states(). Returns its status; `out` is filled when
 * that is OK or SERVO, and left alone otherwise. */
brody_bus_err brody_bus_get_state(const brody_bus *b, size_t i, brody_servo_state *out);

#ifdef __cplusplus
}
#endif

#endif
