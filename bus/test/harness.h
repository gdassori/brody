/* A few helpers for the tests of the driver: a bus at 1 Mbit/s, the answers of fake servos by hand. */
#ifndef BRODY_BUS_TEST_HARNESS_H
#define BRODY_BUS_TEST_HARNESS_H

#include <stdio.h>
#include <string.h>

#include "brody/bus.h"

static int failures;

#define CHECK(cond)                                                                                  \
    do {                                                                                             \
        if (!(cond)) {                                                                               \
            printf("%s:%d: check failed: %s\n", __FILE__, __LINE__, #cond);                          \
            failures++;                                                                              \
        }                                                                                            \
    } while (0)

#define EQ(a, b) CHECK((long long)(a) == (long long)(b))

static const brody_bus_config CFG = {1000000u, 300u, 500u, 0u, 0u};

static inline void new_bus(brody_bus *b)
{
    CHECK(brody_bus_init(b, &CFG) == BRODY_BUS_OK);
}

/* FF FF id len err data... checksum */
static inline size_t status_packet(uint8_t *out, uint8_t id, uint8_t err, const uint8_t *data, size_t n)
{
    unsigned sum = 0;
    out[0] = out[1] = 0xFF;
    out[2] = id;
    out[3] = (uint8_t)(n + 2);
    out[4] = err;
    if (n)
        memcpy(out + 5, data, n);
    for (size_t i = 2; i < n + 5; i++)
        sum += out[i];
    out[n + 5] = (uint8_t)(~sum & 0xFFu);
    return n + 6;
}

/* Feed bytes in pieces of `piece` bytes. */
static inline void feed(brody_bus *b, const uint8_t *p, size_t n, size_t piece, uint64_t now)
{
    for (size_t i = 0; i < n; i += piece)
        brody_bus_rx(b, p + i, n - i < piece ? n - i : piece, now);
}

/* Take all the bytes to send at once; returns how many. */
static inline size_t take_all(brody_bus *b, uint8_t *out, uint64_t now)
{
    return brody_bus_tx_take(b, out, 512, now);
}

static inline int finish_test(const char *name)
{
    if (failures) {
        printf("%s: FAIL (%d)\n", name, failures);
        return 1;
    }
    printf("%s: PASS\n", name);
    return 0;
}

#endif
