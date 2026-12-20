/* A few helpers for the tests of the body: checks, and a scripted machine (a clock that the test moves,
 * and a log of what the body sent). */
#ifndef BRODY_BODY_TEST_HARNESS_H
#define BRODY_BODY_TEST_HARNESS_H

#include <stdio.h>
#include <string.h>

#include "brody/body.h"

static int failures;

#define CHECK(cond)                                                                                  \
    do {                                                                                             \
        if (!(cond)) {                                                                               \
            printf("%s:%d: check failed: %s\n", __FILE__, __LINE__, #cond);                          \
            failures++;                                                                              \
        }                                                                                            \
    } while (0)

#define EQ(a, b) CHECK((long long)(a) == (long long)(b))

#define MAX_OUT 4096

typedef struct {
    uint64_t now;
    brody_msg_out out[MAX_OUT];
    int n_out;
    int power_log[64];      /* 1 or 0, in order */
    uint64_t power_at[64];
    int n_power;
} sim_base;

static uint64_t sim_now(void *u)
{
    return ((sim_base *)u)->now;
}

static void sim_power(void *u, int on)
{
    sim_base *s = u;
    if (s->n_power < 64) {
        s->power_log[s->n_power] = on;
        s->power_at[s->n_power] = s->now;
        s->n_power++;
    }
}

static void sim_send(void *u, const brody_msg_out *m)
{
    sim_base *s = u;
    if (s->n_out < MAX_OUT) {
        s->out[s->n_out++] = *m;
    }
}

static int count_out(const sim_base *s, int kind)
{
    int i, n = 0;
    for (i = 0; i < s->n_out; i++) {
        n += s->out[i].kind == kind;
    }
    return n;
}

static brody_msg_in msg(int kind)
{
    brody_msg_in m;
    memset(&m, 0, sizeof m);
    m.kind = kind;
    return m;
}

#endif
