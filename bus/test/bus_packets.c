/* The packets built by the driver equal fixed byte vectors, which are those the maker's library sends. */
#include "harness.h"

static void same(const char *what, const uint8_t *got, size_t n, const uint8_t *want, size_t m)
{
    if (n != m || memcmp(got, want, m) != 0) {
        printf("%s differs (%zu bytes, want %zu)\n", what, n, m);
        failures++;
    }
}

int main(void)
{
    static const uint8_t PING[] = {0xFF, 0xFF, 0x05, 0x02, 0x01, 0xF7};
    static const uint8_t READ[] = {0xFF, 0xFF, 0x05, 0x04, 0x02, 0x38, 0x08, 0xB4};
    static const uint8_t WRITE[] = {0xFF, 0xFF, 0x05, 0x0A, 0x03, 0x29, 0x0A, 0xDC, 0x05, 0x00, 0x00, 0xE8, 0x03, 0xEE};
    static const uint8_t SYNCW[] = {0xFF, 0xFF, 0xFE, 0x14, 0x83, 0x29, 0x07, 0x0B, 0x05, 0xDC, 0x05, 0x00,
                                    0x00, 0x20, 0x03, 0x0C, 0x0A, 0x64, 0x80, 0x00, 0x00, 0xE8, 0x03, 0x41};
    static const uint8_t SYNCR[] = {0xFF, 0xFF, 0xFE, 0x07, 0x82, 0x38, 0x08, 0x0B, 0x0C, 0x0D, 0x14};
    brody_bus b;
    uint8_t out[512];
    size_t n;

    new_bus(&b);
    EQ(brody_bus_ping(&b, 5, 0), BRODY_BUS_OK);
    n = take_all(&b, out, 0);
    same("ping", out, n, PING, sizeof PING);

    EQ(brody_bus_poll(&b, 10000), BRODY_BUS_FAILED); /* nobody answered */
    EQ(brody_bus_read(&b, 5, BRODY_STS_PRESENT_POSITION, 8, 20000), BRODY_BUS_OK);
    n = take_all(&b, out, 20000);
    same("read", out, n, READ, sizeof READ);

    EQ(brody_bus_poll(&b, 40000), BRODY_BUS_FAILED);
    static const uint8_t blk[7] = {10, 0xDC, 0x05, 0, 0, 0xE8, 0x03};
    EQ(brody_bus_write(&b, 5, BRODY_STS_ACCELERATION, blk, 7, 50000), BRODY_BUS_OK);
    n = take_all(&b, out, 50000);
    same("write", out, n, WRITE, sizeof WRITE);

    EQ(brody_bus_poll(&b, 90000), BRODY_BUS_FAILED);
    static const uint8_t ids2[2] = {11, 12};
    static const brody_goal goals[2] = {{5, 1500, 0, 800}, {10, -100, 0, 1000}};
    EQ(brody_bus_write_goals(&b, ids2, goals, 2, 100000), BRODY_BUS_OK);
    n = take_all(&b, out, 100000);
    same("sync write of goals", out, n, SYNCW, sizeof SYNCW);
    EQ(brody_bus_poll(&b, 100000), BRODY_BUS_BUSY); /* the bytes have not left yet */
    EQ(brody_bus_poll(&b, 100000 + 24 * 10), BRODY_BUS_DONE);
    EQ(brody_bus_result_count(&b), 0);

    /* the same packet, from the generic call */
    static const uint8_t rows[14] = {5, 0xDC, 0x05, 0, 0, 0x20, 0x03, 10, 0x64, 0x80, 0, 0, 0xE8, 0x03};
    EQ(brody_bus_sync_write(&b, 41, 7, ids2, rows, 2, 200000), BRODY_BUS_OK);
    n = take_all(&b, out, 200000);
    same("sync write", out, n, SYNCW, sizeof SYNCW);
    (void)brody_bus_poll(&b, 300000);

    static const uint8_t ids3[3] = {11, 12, 13};
    EQ(brody_bus_read_states(&b, ids3, 3, 400000), BRODY_BUS_OK);
    n = take_all(&b, out, 400000);
    same("sync read", out, n, SYNCR, sizeof SYNCR);

    /* the bytes can be taken in pieces of any size, and then there is nothing left */
    (void)brody_bus_poll(&b, 500000);
    EQ(brody_bus_read_states(&b, ids3, 3, 600000), BRODY_BUS_OK);
    size_t total = 0;
    uint8_t piece[3];
    uint8_t joined[64];
    size_t got;
    while ((got = brody_bus_tx_take(&b, piece, sizeof piece, 600000)) > 0) {
        memcpy(joined + total, piece, got);
        total += got;
    }
    same("sync read in pieces", joined, total, SYNCR, sizeof SYNCR);
    EQ(brody_bus_tx_take(&b, piece, sizeof piece, 600000), 0);

    /* a write to the broadcast number: no answer, done when the bytes have left */
    (void)brody_bus_poll(&b, 700000);
    EQ(brody_bus_write(&b, BRODY_BROADCAST_ID, BRODY_STS_LOCK, blk, 1, 800000), BRODY_BUS_OK);
    n = take_all(&b, out, 800000);
    EQ(n, 8);
    EQ(brody_bus_poll(&b, 800079), BRODY_BUS_BUSY);
    EQ(brody_bus_poll(&b, 800080), BRODY_BUS_DONE);

    /* busy: a second start is refused and the first one is not touched */
    EQ(brody_bus_ping(&b, 5, 900000), BRODY_BUS_OK);
    EQ(brody_bus_ping(&b, 6, 900001), BRODY_BUS_ERR_BUSY);
    EQ(brody_bus_read(&b, 6, 0, 1, 900001), BRODY_BUS_ERR_BUSY);
    EQ(brody_bus_sync_read(&b, 0, 1, ids3, 3, 900001), BRODY_BUS_ERR_BUSY);
    n = take_all(&b, out, 900002);
    same("ping after a refused start", out, n, PING, sizeof PING);

    /* bad arguments: nothing starts and the state is left as it was */
    (void)brody_bus_poll(&b, 2000000);
    static const uint8_t dup[2] = {11, 11};
    static const uint8_t high[2] = {11, 254};
    EQ(brody_bus_ping(&b, 254, 3000000), BRODY_BUS_ERR_BAD_ARGS);
    EQ(brody_bus_read(&b, 5, 0, 0, 3000000), BRODY_BUS_ERR_BAD_ARGS);
    EQ(brody_bus_read(&b, 5, 0, BRODY_BUS_MAX_DATA + 1, 3000000), BRODY_BUS_ERR_BAD_ARGS);
    EQ(brody_bus_write(&b, 5, 0, NULL, 1, 3000000), BRODY_BUS_ERR_BAD_ARGS);
    EQ(brody_bus_write(&b, 255, 0, blk, 1, 3000000), BRODY_BUS_ERR_BAD_ARGS);
    EQ(brody_bus_sync_read(&b, 0, 1, dup, 2, 3000000), BRODY_BUS_ERR_BAD_ARGS);
    EQ(brody_bus_sync_read(&b, 0, 1, high, 2, 3000000), BRODY_BUS_ERR_BAD_ARGS);
    EQ(brody_bus_sync_read(&b, 0, 1, ids3, 0, 3000000), BRODY_BUS_ERR_BAD_ARGS);
    EQ(brody_bus_sync_read(&b, 0, 1, ids3, BRODY_BUS_MAX_SERVOS + 1, 3000000), BRODY_BUS_ERR_BAD_ARGS);
    EQ(brody_bus_sync_write(&b, 0, 1, NULL, rows, 2, 3000000), BRODY_BUS_ERR_BAD_ARGS);
    EQ(brody_bus_write_goals(&b, ids2, NULL, 2, 3000000), BRODY_BUS_ERR_BAD_ARGS);
    EQ(brody_bus_poll(&b, 3000000), BRODY_BUS_FAILED); /* the ping above: nobody answered */
    brody_bus_config bad = CFG;
    bad.baud = 0;
    EQ(brody_bus_init(&b, &bad), BRODY_BUS_ERR_BAD_ARGS);

    /* the largest sync write that fits in 250 bytes: 16 servos of 14 bytes is 8 + 16 * 15 = 248 */
    new_bus(&b);
    uint8_t ids16[16], big[16 * 14];
    for (unsigned i = 0; i < 16; i++)
        ids16[i] = (uint8_t)(i + 1);
    memset(big, 0x5A, sizeof big);
    EQ(brody_bus_sync_write(&b, 0, 14, ids16, big, 16, 0), BRODY_BUS_OK);
    EQ(take_all(&b, out, 0), 248);
    EQ(out[3], 244);
    (void)brody_bus_poll(&b, 1000000);
    EQ(brody_bus_sync_write(&b, 0, 15, ids16, big, 16, 0), BRODY_BUS_ERR_BAD_ARGS); /* 8 + 16 * 16 > 250 */

    return finish_test("bus_packets");
}
