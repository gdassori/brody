/* A scripted transport and link for the tests of the session layer: what each client was sent, which clients were
 * asked to close, what reached the link and what the link answers. */
#ifndef BRODY_SESSION_CHECK_H
#define BRODY_SESSION_CHECK_H

#include <stdio.h>
#include <string.h>

#include "brody/session.h"

#define LOG_N 64        /* texts kept for each client (the last ones) */
#define LOG_LEN 2048

typedef struct {
    char text[LOG_N][LOG_LEN];
    int count;          /* texts sent since the last clear (may be above LOG_N: the last LOG_N are kept) */
    int full;           /* the transport cannot take a text for this client now */
    int closed;         /* the layer asked to close it */
} fake_client;

typedef struct {
    fake_client c[BRODY_SESSION_MAX_CLIENTS];
    uint64_t now;
    int link_answer;            /* what the fake link answers to the next messages */
    int pushed;                 /* messages that reached the link */
    brody_msg_in last_push;
    int pushes_of_kind[8];
    /* what the fuzz test judges: the session under test, and the client whose frame is being handled (-1: none) */
    const brody_session *session;
    int current;
    int violations;
} fake;

#define BREAK(f, what)                                                                               \
    do {                                                                                             \
        printf("%s:%d: broken: %s\n", __FILE__, __LINE__, what);                                     \
        (f)->violations++;                                                                           \
    } while (0)

static uint64_t fake_now(void *u)
{
    return ((fake *)u)->now;
}

static int fake_send(void *u, int client, const char *text, size_t len)
{
    fake *f = u;
    fake_client *c;
    if (client < 0 || client >= BRODY_SESSION_MAX_CLIENTS || len >= LOG_LEN) {
        return BRODY_SESSION_FULL;
    }
    c = &f->c[client];
    if (f->session != NULL) {
        int st = brody_session_client_state(f->session, client);
        if (st == BRODY_CLIENT_FREE || st == BRODY_CLIENT_CLOSING) {
            BREAK(f, "a text to a client that is gone or closing");
        } else if (st == BRODY_CLIENT_NEW && client != f->current) {
            BREAK(f, "a text to a client that has not said hello, and is not the one that wrote");
        }
    }
    if (c->full) {
        return BRODY_SESSION_FULL;
    }
    memcpy(c->text[c->count % LOG_N], text, len);
    c->text[c->count % LOG_N][len] = '\0';
    c->count++;
    return BRODY_SESSION_SENT;
}

static int fake_push(void *u, const brody_msg_in *msg)
{
    fake *f = u;
    if (f->session != NULL && (f->current < 0 || brody_session_commander(f->session) != f->current)) {
        BREAK(f, "a message to the body that is not from the commander");
    }
    if (f->link_answer == BRODY_LINK_OK) {
        f->pushed++;
        f->last_push = *msg;
        if (msg->kind >= 0 && msg->kind < 8) {
            f->pushes_of_kind[msg->kind]++;
        }
    }
    return f->link_answer;
}

static void fake_close(void *u, int client)
{
    fake *f = u;
    if (!f->c[client].full) {
        BREAK(f, "a client was closed that could take its text");
    }
    f->c[client].closed = 1;
}

static brody_session_ops fake_ops(fake *f)
{
    brody_session_ops o;
    o.user = f;
    o.now_us = fake_now;
    o.send = fake_send;
    o.push = fake_push;
    o.close = fake_close;
    return o;
}

#endif
