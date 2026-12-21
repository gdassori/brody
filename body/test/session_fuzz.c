/* Random sequences of connections, texts (good, damaged and random), binary frames, departures, messages out, slow
 * clients and answers of the link, against the session layer, under the sanitizers. The invariants, judged after every
 * step (and, for the texts, at the moment they are sent: see session_check.h): at most one commander, and it has said
 * hello; a text goes only to a client that said hello, except the answer to the frame that is being handled; nothing
 * goes to a client that is closing or gone; only the commander reaches the body; a client is closed only when the
 * transport could not take its text. */
#include <stdlib.h>

#include "session_check.h"

static uint64_t rng_state = 0x243F6A8885A308D3ull;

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

static const char *const seeds[] = {
    "{\"t\":\"hello\",\"v\":1,\"token\":\"emu\"}",
    "{\"t\":\"hello\",\"v\":1,\"token\":\"emu\",\"role\":\"watch\"}",
    "{\"t\":\"hello\",\"v\":1,\"token\":\"emu\",\"role\":\"command\"}",
    "{\"t\":\"hello\",\"v\":1,\"token\":\"wrong\"}",
    "{\"t\":\"hello\",\"v\":1}",
    "{\"t\":\"stand\",\"v\":1}",
    "{\"t\":\"sit\",\"v\":1}",
    "{\"t\":\"stop\",\"v\":1}",
    "{\"t\":\"twist\",\"v\":1,\"vx\":0.05,\"vy\":-0.02,\"wz\":0.1}",
    "{\"t\":\"twist\",\"v\":1,\"vx\":9,\"vy\":0,\"wz\":0}",
    "{\"t\":\"pose\",\"v\":1,\"z\":0.1,\"roll\":0,\"pitch\":0.1,\"yaw\":0}",
    "{\"t\":\"dance\",\"v\":1}",
    "not json at all",
    "",
    "{}",
};
#define N_SEEDS ((int)(sizeof seeds / sizeof seeds[0]))

static fake F;
static brody_session S;

static void check_state(long step)
{
    int cmd = brody_session_commander(&S), i;
    if (cmd < -1 || cmd >= BRODY_SESSION_MAX_CLIENTS) {
        printf("step %ld: commander %d out of range\n", step, cmd);
        F.violations++;
        return;
    }
    if (cmd >= 0 && brody_session_client_state(&S, cmd) != BRODY_CLIENT_ACTIVE) {
        printf("step %ld: the commander %d has not said hello or is closing\n", step, cmd);
        F.violations++;
    }
    for (i = 0; i < BRODY_SESSION_MAX_CLIENTS; i++) {
        if (F.c[i].closed && brody_session_client_state(&S, i) == BRODY_CLIENT_ACTIVE) {
            printf("step %ld: client %d asked to close but still active\n", step, i);
            F.violations++;
        }
    }
}

static void damage(char *t, size_t *len)
{
    int k = (int)below(4), i;
    if (*len == 0) {
        return;
    }
    for (i = 0; i < 1 + k; i++) {
        t[below((uint32_t)*len)] = (char)below(256);
    }
    if (below(3) == 0) {
        *len = below((uint32_t)*len + 1);
    }
}

int main(void)
{
    brody_session_ops o;
    long step, texts = 0, outs = 0, refused = 0, closed = 0;
    int i;
    memset(&F, 0, sizeof F);
    o = fake_ops(&F);
    if (brody_session_init(&S, &o, "emu", "emu") != 0) {
        return 1;
    }
    F.session = &S;
    F.current = -1;
    for (step = 0; step < 600000 && F.violations == 0; step++) {
        int c = (int)below(BRODY_SESSION_MAX_CLIENTS + 1);   /* sometimes a client that does not exist */
        switch (below(12)) {
        case 0:
        case 1: {
            int n = brody_session_connect(&S);
            if (n < 0) {
                refused++;
            } else {
                F.c[n].closed = 0;
                F.c[n].full = 0;
            }
            break;
        }
        case 2:
            brody_session_left(&S, c);
            break;
        case 3:
            F.current = c;
            brody_session_binary(&S, c);
            F.current = -1;
            break;
        case 4:
            F.c[c % BRODY_SESSION_MAX_CLIENTS].full = (int)below(2);
            break;
        case 5:
        case 6: {
            brody_msg_out m;
            memset(&m, 0, sizeof m);
            m.kind = BRODY_MSG_STATE + (int)below(3);
            m.time_us = rnd();
            m.bus = -1;
            brody_session_out(&S, &m);
            outs++;
            break;
        }
        case 7:
            F.link_answer = (int)below(4) == 0 ? -(int)(1 + below(3)) : 0;
            break;
        default: {
            char t[1200];
            size_t len;
            if (below(10) == 0) {
                len = below(1100);
                for (i = 0; i < (int)len; i++) {
                    t[i] = (char)below(256);
                }
            } else {
                const char *seed = seeds[below(N_SEEDS)];
                len = strlen(seed);
                memcpy(t, seed, len);
                if (below(4) == 0) {
                    damage(t, &len);
                }
            }
            {
                char *block = malloc(len + 1);       /* exactly its length: the sanitizers see a read past the end */
                memcpy(block, t, len);
                F.current = c;
                brody_session_text(&S, c, block, len);
                F.current = -1;
                free(block);
            }
            texts++;
            break;
        }
        }
        check_state(step);
        for (i = 0; i < BRODY_SESSION_MAX_CLIENTS; i++) {
            if (F.c[i].closed && brody_session_client_state(&S, i) != BRODY_CLIENT_ACTIVE) {
                closed++;
                F.c[i].closed = 0;       /* the transport has seen it; it may leave now or later */
            }
        }
    }
    printf("body_session_fuzz: %s (%ld steps, %ld texts, %ld messages out, %ld clients refused, %ld closed)\n",
           F.violations ? "FAIL" : "PASS", step, texts, outs, refused, closed);
    return F.violations ? 1 : 0;
}
