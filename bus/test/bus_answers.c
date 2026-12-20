/* The answers of the servos, fed in pieces, damaged, cut, late: the right code each time, and a clean
 * transaction after. Times are in microseconds. A read of 8 bytes: request 8 bytes, answer 14 bytes,
 * so the deadline is 80 + 300 + 140 + 500 = 1020 after the start. */
#include "harness.h"

#define T0 1000000ull
#define DEADLINE (T0 + 80 + 300 + 140 + 500)

static const uint8_t DATA[8] = {0x00, 0x08, 0x05, 0x80, 0x0A, 0x04, 0x78, 0x19};

static void start_read(brody_bus *b, uint8_t id, uint64_t now)
{
    uint8_t out[16];
    EQ(brody_bus_read(b, id, BRODY_STS_PRESENT_POSITION, 8, now), BRODY_BUS_OK);
    EQ(take_all(b, out, now), 8);
}

static void check_data(brody_bus *b)
{
    size_t len = 0;
    const uint8_t *d = brody_bus_result_data(b, 0, &len);
    CHECK(d != NULL && len == 8 && memcmp(d, DATA, 8) == 0);
}

/* A clean transaction after whatever came before. */
static void clean_after(brody_bus *b, uint64_t now)
{
    uint8_t ans[32];
    size_t n = status_packet(ans, 5, 0, DATA, 8);
    start_read(b, 5, now);
    brody_bus_rx(b, ans, n, now + 900);
    EQ(brody_bus_poll(b, now + 900), BRODY_BUS_DONE);
    EQ(brody_bus_error(b), BRODY_BUS_OK);
    check_data(b);
}

static void test_pieces_and_garbage(void)
{
    static const uint8_t garbage[][5] = {{0}, {0xFF}, {0xFF, 0xFF}, {0xFF, 0xFF, 0xFF}, {0x12, 0xFF, 0x00, 0xFF, 0xFF}};
    static const size_t glen[] = {0, 1, 2, 3, 5};
    uint8_t ans[64], all[80];
    size_t n = status_packet(ans, 5, 0, DATA, 8);
    for (unsigned g = 0; g < 5; g++) {
        for (size_t piece = 1; piece <= 20; piece++) {
            brody_bus b;
            new_bus(&b);
            start_read(&b, 5, T0);
            memcpy(all, garbage[g], glen[g]);
            memcpy(all + glen[g], ans, n);
            feed(&b, all, glen[g] + n, piece, T0 + 900);
            EQ(brody_bus_poll(&b, T0 + 900), BRODY_BUS_DONE);
            EQ(brody_bus_result_status(&b, 0), BRODY_BUS_OK);
            check_data(&b);
        }
    }
}

static void test_one_transaction_of_each_kind(void)
{
    brody_bus b;
    uint8_t ans[32], out[16];
    size_t n;
    new_bus(&b);
    EQ(brody_bus_ping(&b, 5, T0), BRODY_BUS_OK);
    (void)take_all(&b, out, T0);
    n = status_packet(ans, 5, 0, NULL, 0);
    feed(&b, ans, n, 1, T0 + 500);
    EQ(brody_bus_poll(&b, T0 + 500), BRODY_BUS_DONE);
    EQ(brody_bus_result_count(&b), 1);

    static const uint8_t v[2] = {1, 2};
    EQ(brody_bus_write(&b, 5, 41, v, 2, T0 + 1000), BRODY_BUS_OK);
    (void)take_all(&b, out, T0 + 1000);
    feed(&b, ans, n, 3, T0 + 1500);
    EQ(brody_bus_poll(&b, T0 + 1500), BRODY_BUS_DONE);
}

static void test_errors_single(void)
{
    brody_bus b;
    uint8_t ans[32];
    size_t n = status_packet(ans, 5, 0, DATA, 8);
    new_bus(&b);

    /* no answer: busy until the deadline, then TIMEOUT */
    start_read(&b, 5, T0);
    EQ(brody_bus_deadline(&b), DEADLINE);
    EQ(brody_bus_poll(&b, DEADLINE - 1), BRODY_BUS_BUSY);
    EQ(brody_bus_poll(&b, DEADLINE), BRODY_BUS_FAILED);
    EQ(brody_bus_error(&b), BRODY_BUS_ERR_TIMEOUT);
    clean_after(&b, T0 + 100000);

    /* a wrong checksum: at once */
    uint8_t bad[32];
    memcpy(bad, ans, n);
    bad[n - 1] ^= 1;
    start_read(&b, 5, T0 + 200000);
    feed(&b, bad, n, 5, T0 + 200900);
    EQ(brody_bus_poll(&b, T0 + 200900), BRODY_BUS_FAILED);
    EQ(brody_bus_error(&b), BRODY_BUS_ERR_BAD_CHECKSUM);
    clean_after(&b, T0 + 300000);

    /* a damaged byte of data, and a damaged length */
    memcpy(bad, ans, n);
    bad[7] ^= 0x40;
    start_read(&b, 5, T0 + 400000);
    feed(&b, bad, n, 14, T0 + 400900);
    EQ(brody_bus_poll(&b, T0 + 400900), BRODY_BUS_FAILED);
    EQ(brody_bus_error(&b), BRODY_BUS_ERR_BAD_CHECKSUM);
    memcpy(bad, ans, n);
    bad[3] ^= 0x08;
    start_read(&b, 5, T0 + 500000);
    feed(&b, bad, n, 14, T0 + 500900);
    EQ(brody_bus_poll(&b, T0 + 500900), BRODY_BUS_FAILED);
    EQ(brody_bus_error(&b), BRODY_BUS_ERR_BAD_CHECKSUM);
    clean_after(&b, T0 + 600000);

    /* short: the answer stops, at every length from the header to the last byte but one */
    for (size_t cut = 3; cut < n; cut++) {
        start_read(&b, 5, T0 + 700000);
        feed(&b, ans, cut, 7, T0 + 700500);
        EQ(brody_bus_poll(&b, T0 + 700500), BRODY_BUS_BUSY); /* it may still come */
        EQ(brody_bus_poll(&b, T0 + 700000 + (DEADLINE - T0)), BRODY_BUS_FAILED);
        EQ(brody_bus_error(&b), BRODY_BUS_ERR_SHORT);
    }
    clean_after(&b, T0 + 800000);

    /* an answer from the wrong number: a whole one, after the deadline of the right one */
    uint8_t other[32];
    size_t m = status_packet(other, 6, 0, DATA, 8);
    start_read(&b, 5, T0 + 900000);
    feed(&b, other, m, 14, T0 + 900900);
    EQ(brody_bus_poll(&b, T0 + 900900), BRODY_BUS_BUSY);
    EQ(brody_bus_poll(&b, T0 + 900000 + (DEADLINE - T0)), BRODY_BUS_FAILED);
    EQ(brody_bus_error(&b), BRODY_BUS_ERR_WRONG_ID);
    clean_after(&b, T0 + 1000000);

    /* ... and the right one after it is taken */
    start_read(&b, 5, T0 + 1100000);
    feed(&b, other, m, 14, T0 + 1100500);
    feed(&b, ans, n, 14, T0 + 1100900);
    EQ(brody_bus_poll(&b, T0 + 1100900), BRODY_BUS_DONE);

    /* bytes with no header: FRAMING */
    static const uint8_t noise[10] = {1, 2, 3, 0xFF, 5, 6, 0xFF, 8, 9, 10};
    start_read(&b, 5, T0 + 1200000);
    feed(&b, noise, sizeof noise, 4, T0 + 1200500);
    EQ(brody_bus_poll(&b, T0 + 1200000 + (DEADLINE - T0)), BRODY_BUS_FAILED);
    EQ(brody_bus_error(&b), BRODY_BUS_ERR_FRAMING);
    clean_after(&b, T0 + 1300000);

    /* the error byte of the servo: the data is there, the bits are returned */
    n = status_packet(ans, 5, BRODY_STS_ERR_OVERHEAT | BRODY_STS_ERR_VOLTAGE, DATA, 8);
    start_read(&b, 5, T0 + 1400000);
    feed(&b, ans, n, 14, T0 + 1400900);
    EQ(brody_bus_poll(&b, T0 + 1400900), BRODY_BUS_FAILED);
    EQ(brody_bus_error(&b), BRODY_BUS_ERR_SERVO);
    EQ(brody_bus_result_servo_error(&b, 0), 5);
    check_data(&b);
    clean_after(&b, T0 + 1500000);
}

static void test_stale_bytes_are_thrown_away(void)
{
    brody_bus b;
    uint8_t ans[32];
    size_t n = status_packet(ans, 5, 0, DATA, 8);
    new_bus(&b);
    start_read(&b, 5, T0);
    feed(&b, ans, 6, 6, T0 + 500); /* the first half of an answer ... */
    EQ(brody_bus_poll(&b, T0 + 5000), BRODY_BUS_FAILED); /* ... which never ends */
    feed(&b, ans + 6, n - 6, 4, T0 + 5100); /* the rest arrives while nothing runs: dropped */
    start_read(&b, 5, T0 + 6000);
    EQ(brody_bus_poll(&b, T0 + 6500), BRODY_BUS_BUSY); /* it did not complete the new answer */
    feed(&b, ans, n, 14, T0 + 6900);
    EQ(brody_bus_poll(&b, T0 + 6900), BRODY_BUS_DONE);
    /* bytes that arrive before the request has been taken are stale too */
    uint8_t out[16];
    EQ(brody_bus_read(&b, 5, BRODY_STS_PRESENT_POSITION, 8, T0 + 10000), BRODY_BUS_OK);
    feed(&b, ans, n, 14, T0 + 10000);
    (void)take_all(&b, out, T0 + 10000);
    EQ(brody_bus_poll(&b, T0 + 10100), BRODY_BUS_BUSY);
    /* a request that is never taken gives up */
    new_bus(&b);
    EQ(brody_bus_read(&b, 5, BRODY_STS_PRESENT_POSITION, 8, T0), BRODY_BUS_OK);
    EQ(brody_bus_poll(&b, T0 + 100000), BRODY_BUS_FAILED);
    EQ(brody_bus_error(&b), BRODY_BUS_ERR_TIMEOUT);
}

static void test_echo(void)
{
    brody_bus b;
    brody_bus_config c = CFG;
    c.echo = 1;
    EQ(brody_bus_init(&b, &c), BRODY_BUS_OK);
    uint8_t req[16], ans[32];
    size_t n = status_packet(ans, 5, 0, DATA, 8);
    EQ(brody_bus_read(&b, 5, BRODY_STS_PRESENT_POSITION, 8, T0), BRODY_BUS_OK);
    EQ(take_all(&b, req, T0), 8);
    feed(&b, req, 8, 3, T0 + 80); /* what we sent, heard back */
    EQ(brody_bus_poll(&b, T0 + 80), BRODY_BUS_BUSY);
    feed(&b, ans, n, 14, T0 + 900);
    EQ(brody_bus_poll(&b, T0 + 900), BRODY_BUS_DONE);
    check_data(&b);
    /* the echo of a broadcast write is skipped too, and the next transaction has its own */
    static const uint8_t one[1] = {0};
    EQ(brody_bus_write(&b, BRODY_BROADCAST_ID, BRODY_STS_LOCK, one, 1, T0 + 2000), BRODY_BUS_OK);
    (void)take_all(&b, req, T0 + 2000);
    feed(&b, req, 8, 8, T0 + 2080);
    EQ(brody_bus_poll(&b, T0 + 2080), BRODY_BUS_DONE);
}

/* Sync read of 12: answers as the fake bus gives them, with a different fate for some. */
static void test_sync_read(void)
{
    brody_bus b;
    uint8_t ids[12], req[64], stream[12 * 14], len[12];
    uint8_t d[12][8];
    size_t pos = 0;
    for (unsigned i = 0; i < 12; i++) {
        ids[i] = (uint8_t)(11 + i);
        for (unsigned k = 0; k < 8; k++)
            d[i][k] = (uint8_t)(i * 16 + k);
    }
    new_bus(&b);
    EQ(brody_bus_read_states(&b, ids, 12, T0), BRODY_BUS_OK);
    EQ(take_all(&b, req, T0), 20);
    /* 20 bytes, then 12 slots of 300 + 140: the deadline is 200 + 12 * 440 + 500 */
    EQ(brody_bus_deadline(&b), T0 + 200 + 12 * 440 + 500);
    EQ(brody_bus_poll(&b, brody_bus_deadline(&b)), BRODY_BUS_FAILED);

    for (unsigned i = 0; i < 12; i++) {
        uint8_t err = i == 9 ? BRODY_STS_ERR_OVERLOAD : 0;
        len[i] = (uint8_t)status_packet(stream + pos, ids[i], err, d[i], 8);
        if (i == 3) { /* silent: nothing */
            continue;
        }
        if (i == 5) /* a wrong checksum */
            stream[pos + 13] ^= 0xFF;
        if (i == 11) /* short: the last 5 bytes of the last answer never come */
            len[i] = 9;
        pos += len[i];
    }
    /* servo 3 (number 14) is silent, 5 (16) damaged, 11 (22) short at the end; 9 (20) has its error byte set */
    static const size_t pieces[] = {1, 5, 13, 30, 1000};
    for (unsigned k = 0; k < 5; k++) {
        size_t piece = pieces[k];
        EQ(brody_bus_read_states(&b, ids, 12, T0 + 100000), BRODY_BUS_OK);
        (void)take_all(&b, req, T0 + 100000);
        feed(&b, stream, pos, piece, T0 + 100000 + 3000);
        EQ(brody_bus_poll(&b, T0 + 100000 + 3000), BRODY_BUS_BUSY);
        EQ(brody_bus_poll(&b, brody_bus_deadline(&b)), BRODY_BUS_FAILED);
        EQ(brody_bus_result_count(&b), 12);
        for (unsigned i = 0; i < 12; i++) {
            brody_bus_err want = BRODY_BUS_OK;
            if (i == 3)
                want = BRODY_BUS_ERR_TIMEOUT;
            else if (i == 5)
                want = BRODY_BUS_ERR_BAD_CHECKSUM;
            else if (i == 11)
                want = BRODY_BUS_ERR_SHORT;
            else if (i == 9)
                want = BRODY_BUS_ERR_SERVO;
            EQ(brody_bus_result_status(&b, i), want);
            size_t dl = 0;
            const uint8_t *p = brody_bus_result_data(&b, i, &dl);
            if (want == BRODY_BUS_OK || want == BRODY_BUS_ERR_SERVO)
                CHECK(p != NULL && dl == 8 && memcmp(p, d[i], 8) == 0);
            else
                CHECK(p == NULL && dl == 0);
        }
        EQ(brody_bus_result_servo_error(&b, 9), BRODY_STS_ERR_OVERLOAD);
        EQ(brody_bus_error(&b), BRODY_BUS_ERR_TIMEOUT); /* the first that is not OK */
    }

    /* every servo answers: done as soon as the last byte is in, before the deadline */
    pos = 0;
    for (unsigned i = 0; i < 12; i++)
        pos += status_packet(stream + pos, ids[i], 0, d[i], 8);
    EQ(brody_bus_read_states(&b, ids, 12, T0 + 300000), BRODY_BUS_OK);
    (void)take_all(&b, req, T0 + 300000);
    feed(&b, stream, pos, 13, T0 + 305000);
    EQ(brody_bus_poll(&b, T0 + 305000), BRODY_BUS_DONE);
    EQ(brody_bus_error(&b), BRODY_BUS_OK);
    for (unsigned i = 0; i < 12; i++) {
        brody_servo_state s;
        EQ(brody_bus_get_state(&b, i, &s), BRODY_BUS_OK);
        EQ(s.temperature, d[i][7]);
        EQ(s.voltage, d[i][6]);
    }

    /* nobody answers at all */
    EQ(brody_bus_read_states(&b, ids, 12, T0 + 400000), BRODY_BUS_OK);
    (void)take_all(&b, req, T0 + 400000);
    EQ(brody_bus_poll(&b, brody_bus_deadline(&b)), BRODY_BUS_FAILED);
    for (unsigned i = 0; i < 12; i++)
        EQ(brody_bus_result_status(&b, i), BRODY_BUS_ERR_TIMEOUT);
    EQ(brody_bus_result_status(&b, 12), BRODY_BUS_ERR_BAD_ARGS);
}

static void test_state_decode(void)
{
    brody_bus b;
    uint8_t ids[1] = {7}, req[16], ans[32];
    /* position -10 (bit 15 and 10), speed 1000, load -250 (bit 10 and 250), 12.0 V, 31 C */
    static const uint8_t blk[8] = {0x0A, 0x80, 0xE8, 0x03, 0xFA, 0x04, 120, 31};
    size_t n = status_packet(ans, 7, 0, blk, 8);
    new_bus(&b);
    EQ(brody_bus_read_states(&b, ids, 1, T0), BRODY_BUS_OK);
    (void)take_all(&b, req, T0);
    feed(&b, ans, n, 14, T0 + 900);
    EQ(brody_bus_poll(&b, T0 + 900), BRODY_BUS_DONE);
    brody_servo_state s = {0};
    EQ(brody_bus_get_state(&b, 0, &s), BRODY_BUS_OK);
    EQ(s.position, -10);
    EQ(s.speed, 1000);
    EQ(s.load, -250);
    EQ(s.voltage, 120);
    EQ(s.temperature, 31);
}

/* After a cut or damaged answer a half packet may be on the line: the next request waits for a silence. */
static void test_quiet_time_after_an_error(void)
{
    brody_bus b;
    brody_bus_config c = CFG;
    uint8_t ans[32], out[16];
    size_t n = status_packet(ans, 5, 0, DATA, 8);
    c.recover_us = 1200;
    EQ(brody_bus_init(&b, &c), BRODY_BUS_OK);
    start_read(&b, 5, T0);
    feed(&b, ans, 9, 9, T0 + 600); /* cut */
    EQ(brody_bus_poll(&b, DEADLINE), BRODY_BUS_FAILED);
    EQ(brody_bus_error(&b), BRODY_BUS_ERR_SHORT);
    /* the next request is held back until DEADLINE + 1200 */
    EQ(brody_bus_read(&b, 5, BRODY_STS_PRESENT_POSITION, 8, DEADLINE + 100), BRODY_BUS_OK);
    EQ(brody_bus_next_poll(&b), DEADLINE + 1200);
    EQ(brody_bus_tx_take(&b, out, sizeof out, DEADLINE + 100), 0);
    EQ(brody_bus_tx_take(&b, out, sizeof out, DEADLINE + 1199), 0);
    EQ(brody_bus_tx_take(&b, out, sizeof out, DEADLINE + 1200), 8);
    EQ(brody_bus_deadline(&b), DEADLINE + 1200 + 80 + 300 + 140 + 500); /* counted from the moment it left */
    feed(&b, ans, n, 14, DEADLINE + 2400);
    EQ(brody_bus_poll(&b, DEADLINE + 2400), BRODY_BUS_DONE);
    /* a silent servo leaves nothing on the line: no wait */
    start_read(&b, 5, DEADLINE + 10000);
    EQ(brody_bus_poll(&b, brody_bus_deadline(&b)), BRODY_BUS_FAILED);
    EQ(brody_bus_error(&b), BRODY_BUS_ERR_TIMEOUT);
    EQ(brody_bus_read(&b, 5, BRODY_STS_PRESENT_POSITION, 8, DEADLINE + 20000), BRODY_BUS_OK);
    EQ(brody_bus_tx_take(&b, out, sizeof out, DEADLINE + 20000), 8);
    /* a request whose bytes are never taken, in the quiet time, gives up */
    (void)brody_bus_poll(&b, DEADLINE + 30000);
}

int main(void)
{
    test_pieces_and_garbage();
    test_one_transaction_of_each_kind();
    test_errors_single();
    test_stale_bytes_are_thrown_away();
    test_echo();
    test_sync_read();
    test_state_decode();
    test_quiet_time_after_an_error();
    return finish_test("bus_answers");
}
