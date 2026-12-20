/* Random requests, random streams and random times: no byte is read or written out of bounds (the
 * sanitizers judge), and every transaction ends: after its deadline the state is never BUSY. */
#include "harness.h"

static uint64_t rng_state = 0x9E3779B97F4A7C15ull;

static uint32_t rnd(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return (uint32_t)(rng_state >> 16);
}

static uint32_t below(uint32_t n)
{
    return rnd() % n;
}

/* A genuine answer to the request in tx, or what looks like one. */
static size_t genuine(const uint8_t *tx, size_t txn, uint8_t *out)
{
    size_t n = 0;
    uint8_t data[BRODY_BUS_MAX_DATA];
    for (unsigned i = 0; i < sizeof data; i++)
        data[i] = (uint8_t)rnd();
    if (txn < 6)
        return 0;
    if (tx[4] == BRODY_INST_PING || tx[4] == BRODY_INST_WRITE) {
        n += status_packet(out + n, tx[2], (uint8_t)(below(4) == 0 ? rnd() & 0x3F : 0), NULL, 0);
    } else if (tx[4] == BRODY_INST_READ && txn >= 8 && tx[6] <= BRODY_BUS_MAX_DATA) {
        n += status_packet(out + n, tx[2], 0, data, tx[6]);
    } else if (tx[4] == BRODY_INST_SYNC_READ && txn >= 8 && tx[6] <= BRODY_BUS_MAX_DATA) {
        for (size_t i = 7; i + 1 < txn && n + 40 < 700; i++)
            if (below(8))
                n += status_packet(out + n, tx[i], 0, data, tx[6]);
    }
    return n;
}

static void damage(uint8_t *p, size_t *n)
{
    unsigned flips = below(4);
    for (unsigned i = 0; i < flips && *n; i++)
        p[below((uint32_t)*n)] ^= (uint8_t)(1u << below(8));
    if (*n && below(4) == 0)
        *n = below((uint32_t)*n + 1);
}

int main(void)
{
    enum { ITER = 300000 };
    brody_bus b[2];
    brody_bus_config c0 = CFG, c1 = CFG;
    c1.echo = 1;
    c1.baud = 115200;
    c1.recover_us = 1200;
    CHECK(brody_bus_init(&b[0], &c0) == BRODY_BUS_OK);
    CHECK(brody_bus_init(&b[1], &c1) == BRODY_BUS_OK);
    uint64_t now = 0;
    unsigned done = 0, failed = 0, refused = 0;

    for (unsigned it = 0; it < ITER; it++) {
        brody_bus *bus = &b[it & 1];
        uint8_t ids[BRODY_BUS_MAX_SERVOS + 2], data[BRODY_BUS_MAX_SERVOS * BRODY_BUS_MAX_DATA + 64];
        uint8_t tx[300], ans[800], junk[1300];
        size_t txn = 0;
        for (unsigned i = 0; i < sizeof ids; i++)
            ids[i] = below(10) == 0 ? (uint8_t)rnd() : (uint8_t)(i + 1 + below(2) * 0);
        for (unsigned i = 0; i < sizeof data; i++)
            data[i] = (uint8_t)rnd();
        uint8_t n = (uint8_t)below(BRODY_BUS_MAX_SERVOS + 3), len = (uint8_t)below(BRODY_BUS_MAX_DATA + 3);
        uint8_t id = below(8) == 0 ? (uint8_t)rnd() : (uint8_t)(1 + below(30));
        now += below(3000);
        brody_bus_err e;
        switch (below(7)) {
        case 0:
            e = brody_bus_ping(bus, id, now);
            break;
        case 1:
            e = brody_bus_read(bus, id, (uint8_t)rnd(), len, now);
            break;
        case 2:
            e = brody_bus_write(bus, id, (uint8_t)rnd(), data, len, now);
            break;
        case 3:
            e = brody_bus_sync_write(bus, (uint8_t)rnd(), len, ids, data, n, now);
            break;
        case 4:
            e = brody_bus_sync_read(bus, (uint8_t)rnd(), len, ids, n, now);
            break;
        case 5:
            e = brody_bus_read_states(bus, ids, n, now);
            break;
        default: {
            brody_goal g[BRODY_BUS_MAX_SERVOS + 3];
            for (unsigned i = 0; i < sizeof g / sizeof g[0]; i++) {
                g[i].acceleration = (uint8_t)rnd();
                g[i].position = (int16_t)rnd();
                g[i].time = (uint16_t)rnd();
                g[i].speed = (uint16_t)rnd();
            }
            e = brody_bus_write_goals(bus, ids, g, n, now);
        }
        }
        if (e != BRODY_BUS_OK)
            refused++;

        /* a few random steps: take, hear, poll, start again, with the time moving (and sometimes back) */
        unsigned steps = below(8);
        for (unsigned s = 0; s < steps; s++) {
            switch (below(6)) {
            case 0:
                txn += brody_bus_tx_take(bus, tx + txn, below(40) + 1 < sizeof tx - txn ? below(40) + 1 : sizeof tx - txn,
                                         now);
                break;
            case 1: {
                size_t k = below(8) == 0 ? below(sizeof junk) : below(64);
                for (size_t i = 0; i < k; i++)
                    junk[i] = below(3) == 0 ? 0xFF : (uint8_t)rnd();
                brody_bus_rx(bus, junk, k, now);
                break;
            }
            case 2: {
                size_t k = genuine(tx, txn, ans);
                damage(ans, &k);
                feed(bus, ans, k, 1 + below(20), now);
                break;
            }
            case 3:
                (void)brody_bus_poll(bus, now);
                break;
            case 4:
                (void)brody_bus_ping(bus, id, now);
                break;
            default:
                now += below(2500);
                if (below(20) == 0 && now > 5000)
                    now -= below(5000);
            }
        }
        /* it ends: take what is left, hear a last answer, and pass the deadline */
        txn += brody_bus_tx_take(bus, tx + txn, sizeof tx - txn, now);
        if (below(2)) {
            size_t k = genuine(tx, txn, ans);
            if (below(3) == 0)
                damage(ans, &k);
            feed(bus, ans, k, 1 + below(60), now);
        }
        uint64_t t = brody_bus_deadline(bus);
        if (now > t)
            t = now;
        brody_bus_state st = brody_bus_poll(bus, t + 1);
        if (e == BRODY_BUS_OK && st == BRODY_BUS_BUSY) {
            printf("still busy after the deadline\n");
            failures++;
            break;
        }
        if (st == BRODY_BUS_BUSY) { /* a refused start left an older transaction running: end it */
            st = brody_bus_poll(bus, brody_bus_deadline(bus) + 1000000);
            CHECK(st != BRODY_BUS_BUSY);
        }
        now = t + 1;
        if (st == BRODY_BUS_DONE)
            done++;
        else if (st == BRODY_BUS_FAILED)
            failed++;
        /* what the results show is within bounds */
        size_t cnt = brody_bus_result_count(bus);
        CHECK(cnt <= BRODY_BUS_MAX_SERVOS);
        for (size_t i = 0; i < cnt; i++) {
            size_t dl;
            const uint8_t *d = brody_bus_result_data(bus, i, &dl);
            brody_bus_err ei = brody_bus_result_status(bus, i);
            CHECK(ei <= BRODY_BUS_ERR_SERVO);
            CHECK(dl <= BRODY_BUS_MAX_DATA);
            if (d != NULL)
                CHECK(d[dl - 1] == d[dl - 1]);
            brody_servo_state ss;
            (void)brody_bus_get_state(bus, i, &ss);
        }
        CHECK(brody_bus_result_status(bus, cnt) == BRODY_BUS_ERR_BAD_ARGS);
        if (failures)
            break;
    }
    printf("fuzz: %u done, %u failed, %u refused starts\n", done, failed, refused);
    CHECK(done > 1000 && failed > 1000);
    return finish_test("bus_fuzz");
}
