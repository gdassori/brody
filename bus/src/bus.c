#include "brody/bus.h"

#include <string.h>

enum { K_NONE = 0, K_PING, K_READ, K_WRITE, K_SYNC_WRITE, K_SYNC_READ };

const char *brody_bus_version(void)
{
    return "0.0.0";
}

/* --- packets ---------------------------------------------------------------------------------- */

static uint8_t checksum(const uint8_t *p, size_t n)
{
    unsigned sum = 0;
    for (size_t i = 0; i < n; i++)
        sum += p[i];
    return (uint8_t)(~sum & 0xFFu);
}

/* FF FF id length instruction ... checksum; `params` is the number of bytes after the instruction. */
static void packet_head(brody_bus *b, uint8_t id, uint8_t inst, unsigned params)
{
    b->tx[0] = 0xFF;
    b->tx[1] = 0xFF;
    b->tx[2] = id;
    b->tx[3] = (uint8_t)(params + 2);
    b->tx[4] = inst;
    b->tx_len = (uint8_t)(params + 6);
}

static void packet_seal(brody_bus *b)
{
    b->tx[b->tx_len - 1] = checksum(b->tx + 2, (size_t)b->tx_len - 3);
}

/* --- the start of a transaction ---------------------------------------------------------------- */

brody_bus_err brody_bus_init(brody_bus *b, const brody_bus_config *cfg)
{
    if (b == NULL || cfg == NULL || cfg->baud == 0)
        return BRODY_BUS_ERR_BAD_ARGS;
    memset(b, 0, sizeof *b);
    b->cfg = *cfg;
    b->byte_us = (uint32_t)((10000000ull + cfg->baud - 1) / cfg->baud);
    if (b->byte_us == 0)
        b->byte_us = 1;
    b->state = BRODY_BUS_IDLE;
    return BRODY_BUS_OK;
}

/* Clear what is left of the last transaction. Returns BUSY if one runs. */
static brody_bus_err begin(brody_bus *b)
{
    if (b == NULL)
        return BRODY_BUS_ERR_BAD_ARGS;
    if (b->state == BRODY_BUS_BUSY)
        return BRODY_BUS_ERR_BUSY;
    b->kind = K_NONE;
    b->count = 0;
    b->rx_len = 0;
    b->rx_dirty = 0;
    b->tx_len = 0;
    b->tx_taken = 0;
    b->echo_skip = 0;
    memset(b->status, 0, sizeof b->status);
    memset(b->servo_error, 0, sizeof b->servo_error);
    memset(b->data_len, 0, sizeof b->data_len);
    return BRODY_BUS_OK;
}

/* The packet is in b->tx. `servos` answers of 6 + dlen bytes are expected, one after the other. */
static void launch(brody_bus *b, uint8_t kind, uint8_t servos, uint8_t dlen, uint64_t now_us)
{
    b->kind = kind;
    b->dlen = dlen;
    b->count = servos;
    b->reply = servos != 0;
    b->reply_us = (uint32_t)servos * (b->cfg.answer_delay_us + (6u + dlen) * b->byte_us);
    b->echo_skip = b->cfg.echo ? b->tx_len : 0;
    b->tx_ready_us = now_us > b->quiet_until_us ? now_us : b->quiet_until_us;
    b->tx_end_us = b->tx_ready_us;
    b->deadline_us = b->tx_ready_us + (uint64_t)b->tx_len * b->byte_us + b->reply_us + b->cfg.margin_us;
    b->state = BRODY_BUS_BUSY;
}

brody_bus_err brody_bus_ping(brody_bus *b, uint8_t id, uint64_t now_us)
{
    brody_bus_err e = begin(b);
    if (e != BRODY_BUS_OK)
        return e;
    if (id > 0xFD)
        return BRODY_BUS_ERR_BAD_ARGS;
    packet_head(b, id, BRODY_INST_PING, 0);
    packet_seal(b);
    b->ids[0] = id;
    launch(b, K_PING, 1, 0, now_us);
    return BRODY_BUS_OK;
}

brody_bus_err brody_bus_read(brody_bus *b, uint8_t id, uint8_t addr, uint8_t len, uint64_t now_us)
{
    brody_bus_err e = begin(b);
    if (e != BRODY_BUS_OK)
        return e;
    if (id > 0xFD || len == 0 || len > BRODY_BUS_MAX_DATA)
        return BRODY_BUS_ERR_BAD_ARGS;
    packet_head(b, id, BRODY_INST_READ, 2);
    b->tx[5] = addr;
    b->tx[6] = len;
    packet_seal(b);
    b->ids[0] = id;
    b->addr = addr;
    launch(b, K_READ, 1, len, now_us);
    return BRODY_BUS_OK;
}

brody_bus_err brody_bus_write(brody_bus *b, uint8_t id, uint8_t addr, const uint8_t *data, uint8_t len,
                              uint64_t now_us)
{
    brody_bus_err e = begin(b);
    if (e != BRODY_BUS_OK)
        return e;
    if (id > BRODY_BROADCAST_ID || data == NULL || len == 0 || len > BRODY_BUS_MAX_DATA)
        return BRODY_BUS_ERR_BAD_ARGS;
    packet_head(b, id, BRODY_INST_WRITE, 1u + len);
    b->tx[5] = addr;
    memcpy(b->tx + 6, data, len);
    packet_seal(b);
    b->ids[0] = id;
    b->addr = addr;
    launch(b, K_WRITE, id == BRODY_BROADCAST_ID ? 0 : 1, 0, now_us);
    return BRODY_BUS_OK;
}

/* Numbers of a list: not above 253, none twice. */
static int ids_ok(const uint8_t *ids, uint8_t n)
{
    if (ids == NULL || n == 0 || n > BRODY_BUS_MAX_SERVOS)
        return 0;
    for (unsigned i = 0; i < n; i++) {
        if (ids[i] > 0xFD)
            return 0;
        for (unsigned j = 0; j < i; j++)
            if (ids[j] == ids[i])
                return 0;
    }
    return 1;
}

brody_bus_err brody_bus_sync_write(brody_bus *b, uint8_t addr, uint8_t len, const uint8_t *ids,
                                   const uint8_t *data, uint8_t n, uint64_t now_us)
{
    brody_bus_err e = begin(b);
    if (e != BRODY_BUS_OK)
        return e;
    if (!ids_ok(ids, n) || data == NULL || len == 0 || len > BRODY_BUS_MAX_DATA)
        return BRODY_BUS_ERR_BAD_ARGS;
    unsigned params = 2u + (unsigned)n * (1u + len);
    if (params + 6u > 250u) /* the length field and the limit of the maker's library */
        return BRODY_BUS_ERR_BAD_ARGS;
    packet_head(b, BRODY_BROADCAST_ID, BRODY_INST_SYNC_WRITE, params);
    b->tx[5] = addr;
    b->tx[6] = len;
    uint8_t *p = b->tx + 7;
    for (unsigned i = 0; i < n; i++) {
        *p++ = ids[i];
        memcpy(p, data + (size_t)i * len, len);
        p += len;
    }
    packet_seal(b);
    b->addr = addr;
    launch(b, K_SYNC_WRITE, 0, 0, now_us);
    return BRODY_BUS_OK;
}

brody_bus_err brody_bus_sync_read(brody_bus *b, uint8_t addr, uint8_t len, const uint8_t *ids, uint8_t n,
                                  uint64_t now_us)
{
    brody_bus_err e = begin(b);
    if (e != BRODY_BUS_OK)
        return e;
    if (!ids_ok(ids, n) || len == 0 || len > BRODY_BUS_MAX_DATA)
        return BRODY_BUS_ERR_BAD_ARGS;
    packet_head(b, BRODY_BROADCAST_ID, BRODY_INST_SYNC_READ, 2u + n);
    b->tx[5] = addr;
    b->tx[6] = len;
    memcpy(b->tx + 7, ids, n);
    packet_seal(b);
    memcpy(b->ids, ids, n);
    b->addr = addr;
    launch(b, K_SYNC_READ, n, len, now_us);
    return BRODY_BUS_OK;
}

/* --- the wire ---------------------------------------------------------------------------------- */

size_t brody_bus_tx_take(brody_bus *b, uint8_t *out, size_t max, uint64_t now_us)
{
    if (b == NULL || out == NULL || b->state != BRODY_BUS_BUSY || now_us < b->tx_ready_us)
        return 0;
    size_t left = (size_t)b->tx_len - b->tx_taken;
    size_t n = max < left ? max : left;
    if (n == 0)
        return 0;
    memcpy(out, b->tx + b->tx_taken, n);
    b->tx_taken = (uint8_t)(b->tx_taken + n);
    if (now_us > b->tx_end_us)
        b->tx_end_us = now_us;
    b->tx_end_us += (uint64_t)n * b->byte_us;
    if (b->tx_taken == b->tx_len)
        b->deadline_us = b->tx_end_us + b->reply_us + b->cfg.margin_us;
    return n;
}

void brody_bus_rx(brody_bus *b, const uint8_t *data, size_t len, uint64_t now_us)
{
    (void)now_us;
    if (b == NULL || data == NULL || b->state != BRODY_BUS_BUSY)
        return;
    for (size_t i = 0; i < len; i++) {
        if (b->echo_skip > 0) { /* our own byte, heard back */
            b->echo_skip--;
            continue;
        }
        if (!b->reply || b->tx_taken < b->tx_len) /* nobody should speak yet: it is stale */
            continue;
        if (b->rx_len < BRODY_BUS_RX_CAP) {
            b->rx[b->rx_len++] = data[i];
            b->rx_dirty = 1;
        }
    }
}

/* --- reading the answers ----------------------------------------------------------------------- */

/* How much a code tells: the best one found is kept. */
static int rank(brody_bus_err e)
{
    switch (e) {
    case BRODY_BUS_OK:
    case BRODY_BUS_ERR_SERVO:
        return 0;
    case BRODY_BUS_ERR_BAD_CHECKSUM:
        return 1;
    case BRODY_BUS_ERR_SHORT:
        return 2;
    case BRODY_BUS_ERR_WRONG_ID:
        return 3;
    case BRODY_BUS_ERR_FRAMING:
        return 4;
    default:
        return 5;
    }
}

/* Is there, in the bytes received, the answer of servo `id` with `dlen` bytes of data? If any_id,
 * answers of other numbers count as WRONG_ID. On OK or SERVO, *err and *data say what it holds. */
static brody_bus_err scan(const brody_bus *b, uint8_t id, uint8_t dlen, int any_id, uint8_t *err,
                          const uint8_t **data)
{
    brody_bus_err best = b->rx_len == 0 ? BRODY_BUS_ERR_TIMEOUT : BRODY_BUS_ERR_FRAMING;
    const uint8_t *rx = b->rx;
    size_t n = b->rx_len;
    for (size_t pos = 0; pos + 3 <= n; pos++) {
        if (rx[pos] != 0xFF || rx[pos + 1] != 0xFF || rx[pos + 2] > 0xFD)
            continue;
        uint8_t cid = rx[pos + 2];
        brody_bus_err cand;
        if (cid != id) {
            if (!any_id)
                continue;
            cand = BRODY_BUS_ERR_WRONG_ID;
        } else if (pos + 4 > n) {
            cand = BRODY_BUS_ERR_SHORT;
        } else if (rx[pos + 3] != dlen + 2u) {
            cand = BRODY_BUS_ERR_BAD_CHECKSUM; /* a damaged length: the answer cannot be trusted */
        } else if (pos + dlen + 6u > n) {
            cand = BRODY_BUS_ERR_SHORT;
        } else if (checksum(rx + pos + 2, (size_t)dlen + 3) != rx[pos + dlen + 5u]) {
            cand = BRODY_BUS_ERR_BAD_CHECKSUM;
        } else {
            *err = rx[pos + 4];
            *data = rx + pos + 5;
            return *err ? BRODY_BUS_ERR_SERVO : BRODY_BUS_OK;
        }
        if (rank(cand) < rank(best))
            best = cand;
    }
    return best;
}

/* An answer that is final: more bytes will not change it. */
static int definitive(brody_bus_err e)
{
    return e == BRODY_BUS_OK || e == BRODY_BUS_ERR_SERVO || e == BRODY_BUS_ERR_BAD_CHECKSUM;
}

/* Read the answers into the results. Returns how many servos have a final answer. */
static unsigned resolve(brody_bus *b, int at_deadline)
{
    unsigned final = 0;
    int sync = b->kind == K_SYNC_READ;
    for (unsigned i = 0; i < b->count; i++) {
        uint8_t err = 0;
        const uint8_t *data = NULL;
        brody_bus_err e = scan(b, b->ids[i], b->dlen, !sync, &err, &data);
        if (sync && e == BRODY_BUS_ERR_FRAMING)
            e = BRODY_BUS_ERR_TIMEOUT; /* nothing of this servo could be told in the bytes */
        if (definitive(e)) {
            final++;
        } else if (!at_deadline) {
            continue;
        }
        b->status[i] = (uint8_t)e;
        b->servo_error[i] = e == BRODY_BUS_ERR_SERVO ? err : 0;
        if (e == BRODY_BUS_OK || e == BRODY_BUS_ERR_SERVO) {
            memcpy(b->data[i], data, b->dlen);
            b->data_len[i] = b->dlen;
        }
    }
    return final;
}

static brody_bus_state finish(brody_bus *b, uint64_t now_us)
{
    b->state = BRODY_BUS_DONE;
    for (unsigned i = 0; i < b->count; i++) {
        uint8_t st = b->status[i];
        if (st != BRODY_BUS_OK)
            b->state = BRODY_BUS_FAILED;
        /* a half packet may be on the line: the servos drop it after a silence, so leave one */
        if (st == BRODY_BUS_ERR_BAD_CHECKSUM || st == BRODY_BUS_ERR_SHORT || st == BRODY_BUS_ERR_WRONG_ID ||
            st == BRODY_BUS_ERR_FRAMING)
            b->quiet_until_us = b->cfg.recover_us ? now_us + b->cfg.recover_us : 0;
    }
    return (brody_bus_state)b->state;
}

brody_bus_state brody_bus_poll(brody_bus *b, uint64_t now_us)
{
    if (b == NULL)
        return BRODY_BUS_IDLE;
    if (b->state != BRODY_BUS_BUSY)
        return (brody_bus_state)b->state;
    int all_taken = b->tx_taken == b->tx_len;
    int late = now_us >= b->deadline_us;
    if (!b->reply) { /* a write for everybody: done when the bytes have left */
        if (all_taken && now_us >= b->tx_end_us)
            return finish(b, now_us);
        if (late) { /* the bytes were never taken */
            b->count = 1;
            b->status[0] = BRODY_BUS_ERR_TIMEOUT;
            return finish(b, now_us);
        }
        return BRODY_BUS_BUSY;
    }
    if (b->rx_dirty && all_taken) {
        b->rx_dirty = 0;
        if (resolve(b, 0) == b->count)
            return finish(b, now_us);
    }
    if (late) {
        resolve(b, 1);
        return finish(b, now_us);
    }
    return BRODY_BUS_BUSY;
}

uint64_t brody_bus_deadline(const brody_bus *b)
{
    return b->deadline_us;
}

uint64_t brody_bus_next_poll(const brody_bus *b)
{
    if (b->state == BRODY_BUS_BUSY && b->tx_taken == 0)
        return b->tx_ready_us;
    if (b->state == BRODY_BUS_BUSY && !b->reply && b->tx_taken == b->tx_len)
        return b->tx_end_us;
    return b->deadline_us;
}

size_t brody_bus_size(void)
{
    return sizeof(brody_bus);
}

/* --- the results ------------------------------------------------------------------------------- */

brody_bus_err brody_bus_error(const brody_bus *b)
{
    if (b == NULL)
        return BRODY_BUS_ERR_BAD_ARGS;
    for (unsigned i = 0; i < b->count; i++)
        if (b->status[i] != BRODY_BUS_OK)
            return (brody_bus_err)b->status[i];
    return BRODY_BUS_OK;
}

size_t brody_bus_result_count(const brody_bus *b)
{
    return b->state == BRODY_BUS_DONE || b->state == BRODY_BUS_FAILED ? b->count : 0;
}

brody_bus_err brody_bus_result_status(const brody_bus *b, size_t i)
{
    return i < brody_bus_result_count(b) ? (brody_bus_err)b->status[i] : BRODY_BUS_ERR_BAD_ARGS;
}

uint8_t brody_bus_result_servo_error(const brody_bus *b, size_t i)
{
    return i < brody_bus_result_count(b) ? b->servo_error[i] : 0;
}

const uint8_t *brody_bus_result_data(const brody_bus *b, size_t i, size_t *len)
{
    if (i >= brody_bus_result_count(b) || b->data_len[i] == 0) {
        if (len != NULL)
            *len = 0;
        return NULL;
    }
    if (len != NULL)
        *len = b->data_len[i];
    return b->data[i];
}

/* --- what the control loop needs, on top of sync write and sync read ----------------------------- */
static void put16(uint8_t *p, unsigned v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

/* Sign and size, with the sign in `bit` (the maker's library: scs_toscs, scs_tohost). */
static unsigned sm_encode(int v, unsigned bit)
{
    return v < 0 ? ((unsigned)-v | (1u << bit)) & 0xFFFFu : (unsigned)v & 0xFFFFu;
}

static int sm_decode(unsigned raw, unsigned bit)
{
    int mag = (int)(raw & ((1u << bit) - 1u));
    return (raw & (1u << bit)) ? -mag : mag;
}

brody_bus_err brody_bus_write_goals(brody_bus *b, const uint8_t *ids, const brody_goal *goals, uint8_t n,
                                    uint64_t now_us)
{
    uint8_t rows[BRODY_BUS_MAX_SERVOS][BRODY_STS_GOAL_BLOCK_LEN];
    if (goals == NULL || n > BRODY_BUS_MAX_SERVOS)
        return BRODY_BUS_ERR_BAD_ARGS;
    for (unsigned i = 0; i < n; i++) {
        rows[i][0] = goals[i].acceleration;
        put16(rows[i] + 1, sm_encode(goals[i].position, 15));
        put16(rows[i] + 3, goals[i].time);
        put16(rows[i] + 5, goals[i].speed);
    }
    return brody_bus_sync_write(b, BRODY_STS_ACCELERATION, BRODY_STS_GOAL_BLOCK_LEN, ids, &rows[0][0], n,
                                now_us);
}

brody_bus_err brody_bus_read_states(brody_bus *b, const uint8_t *ids, uint8_t n, uint64_t now_us)
{
    return brody_bus_sync_read(b, BRODY_STS_PRESENT_POSITION, BRODY_STS_STATE_BLOCK_LEN, ids, n, now_us);
}

brody_bus_err brody_bus_get_state(const brody_bus *b, size_t i, brody_servo_state *out)
{
    brody_bus_err e = brody_bus_result_status(b, i);
    size_t len = 0;
    const uint8_t *d = brody_bus_result_data(b, i, &len);
    if ((e != BRODY_BUS_OK && e != BRODY_BUS_ERR_SERVO) || d == NULL || len < BRODY_STS_STATE_BLOCK_LEN ||
        out == NULL)
        return e == BRODY_BUS_OK ? BRODY_BUS_ERR_BAD_ARGS : e;
    /* the block starts at the present position: 56 57 position, 58 59 speed, 60 61 load, 62, 63 */
    out->position = (int16_t)sm_decode((unsigned)d[0] | (unsigned)d[1] << 8, 15);
    out->speed = (int16_t)sm_decode((unsigned)d[2] | (unsigned)d[3] << 8, 15);
    out->load = (int16_t)sm_decode((unsigned)d[4] | (unsigned)d[5] << 8, 10);
    out->voltage = d[6];
    out->temperature = d[7];
    return e;
}
