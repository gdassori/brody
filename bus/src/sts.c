#include "brody/bus.h"

/* What the control loop needs, on top of sync write and sync read. */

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
