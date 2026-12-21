#include "brody/session.h"

#include <string.h>

size_t brody_session_size(void)
{
    return sizeof(brody_session);
}

int brody_session_init(brody_session *s, const brody_session_ops *ops, const char *token, const char *name)
{
    size_t n;
    if (ops == NULL || ops->now_us == NULL || ops->send == NULL || ops->push == NULL || ops->close == NULL || token == NULL) {
        return -1;
    }
    n = strlen(token);
    if (n > BRODY_CODEC_TOKEN_MAX) {
        return -1;
    }
    memset(s, 0, sizeof *s);
    s->ops = *ops;
    memcpy(s->token, token, n);
    if (name != NULL) {
        n = strlen(name);
        if (n > BRODY_SESSION_NAME_MAX) {
            n = BRODY_SESSION_NAME_MAX;
        }
        memcpy(s->name, name, n);
    }
    s->commander = -1;
    return 0;
}

static int valid(const brody_session *s, int client)
{
    return client >= 0 && client < BRODY_SESSION_MAX_CLIENTS && s->client[client].state != BRODY_CLIENT_FREE;
}

/* Take a client out of the game: it gets nothing more, and it does not command. The transport closes the connection. */
static void close_client(brody_session *s, int client)
{
    s->client[client].state = BRODY_CLIENT_CLOSING;
    if (s->commander == client) {
        s->commander = -1;
    }
    s->ops.close(s->ops.user, client);
}

/* The text in s->text, to one client. A client that cannot take it is closed: a reply may not be lost. */
static void reply(brody_session *s, int client, size_t len)
{
    if (len == 0) {
        return;
    }
    if (s->ops.send(s->ops.user, client, s->text, len) != BRODY_SESSION_SENT) {
        close_client(s, client);
    }
}

static void reply_error(brody_session *s, int client, int code, const char *field)
{
    reply(s, client, brody_codec_encode_error(code, field, s->text, sizeof s->text));
}

/* The token is compared over its whole length of either side, so the time does not say how many characters were right. */
static int same_token(const char *want, const char *got)
{
    unsigned diff = (unsigned)(strlen(want) ^ strlen(got));
    size_t i;
    for (i = 0; i <= BRODY_CODEC_TOKEN_MAX; i++) {
        diff |= (unsigned)((unsigned char)want[i] ^ (unsigned char)got[i]);
    }
    return diff == 0;
}

static void to_body(brody_session *s, int client, const brody_msg_in *msg)
{
    switch (s->ops.push(s->ops.user, msg)) {
    case BRODY_LINK_OK:
        break;
    case BRODY_LINK_NO_SESSION:
        reply_error(s, client, BRODY_CODEC_NO_SESSION, NULL);   /* the body closed the session (5 s of silence): a hello opens it again */
        break;
    case BRODY_LINK_QUEUE_FULL:
        reply_error(s, client, BRODY_CODEC_QUEUE_FULL, NULL);
        break;
    default:
        reply_error(s, client, BRODY_CODEC_BAD_VALUE, NULL);
        break;
    }
}

static void on_hello(brody_session *s, int client, const brody_msg_in *msg, const brody_codec_hello *hello)
{
    if (!same_token(s->token, hello->token)) {
        reply_error(s, client, BRODY_CODEC_BAD_TOKEN, "token");
        return;
    }
    s->client[client].state = BRODY_CLIENT_ACTIVE;
    if (s->commander < 0 && !hello->watch) {
        s->commander = client;
    }
    /* every hello is answered, with the clock of the body and the role the client has */
    reply(s, client, brody_codec_encode_hello(s->commander != client, s->name, s->ops.now_us(s->ops.user), s->text, sizeof s->text));
    if (s->commander == client && s->client[client].state == BRODY_CLIENT_ACTIVE) {
        to_body(s, client, msg);
    }
}

int brody_session_connect(brody_session *s)
{
    int i;
    for (i = 0; i < BRODY_SESSION_MAX_CLIENTS; i++) {
        if (s->client[i].state == BRODY_CLIENT_FREE) {
            s->client[i].state = BRODY_CLIENT_NEW;
            return i;
        }
    }
    return -1;
}

void brody_session_text(brody_session *s, int client, const char *text, size_t len)
{
    brody_msg_in msg;
    brody_codec_hello hello;
    brody_codec_error err;
    int rc;
    if (!valid(s, client) || s->client[client].state == BRODY_CLIENT_CLOSING) {
        return;
    }
    rc = brody_codec_decode(text, len, &msg, &hello, &err);
    if (rc != BRODY_CODEC_OK) {
        reply_error(s, client, rc, err.field[0] != '\0' ? err.field : NULL);
        return;
    }
    if (msg.kind == BRODY_MSG_HELLO) {
        on_hello(s, client, &msg, &hello);
        return;
    }
    if (s->client[client].state != BRODY_CLIENT_ACTIVE) {
        reply_error(s, client, BRODY_CODEC_NO_SESSION, NULL);
        return;
    }
    if (s->commander != client) {
        reply_error(s, client, BRODY_CODEC_NOT_COMMANDER, NULL);
        return;
    }
    to_body(s, client, &msg);
}

void brody_session_binary(brody_session *s, int client)
{
    if (valid(s, client) && s->client[client].state != BRODY_CLIENT_CLOSING) {
        reply_error(s, client, BRODY_CODEC_BAD_JSON, NULL);
    }
}

void brody_session_left(brody_session *s, int client)
{
    if (!valid(s, client)) {
        return;
    }
    if (s->commander == client) {
        s->commander = -1;
    }
    s->client[client].state = BRODY_CLIENT_FREE;
}

void brody_session_out(brody_session *s, const brody_msg_out *msg)
{
    size_t n = brody_codec_encode(msg, s->text, sizeof s->text);
    int droppable = msg->kind == BRODY_MSG_TELEMETRY;
    int i;
    if (n == 0) {
        return;
    }
    for (i = 0; i < BRODY_SESSION_MAX_CLIENTS; i++) {
        if (s->client[i].state != BRODY_CLIENT_ACTIVE) {
            continue;
        }
        if (s->ops.send(s->ops.user, i, s->text, n) != BRODY_SESSION_SENT && !droppable) {
            close_client(s, i);
        }
    }
}

int brody_session_commander(const brody_session *s)
{
    return s->commander;
}

int brody_session_client_state(const brody_session *s, int client)
{
    return client >= 0 && client < BRODY_SESSION_MAX_CLIENTS ? s->client[client].state : BRODY_CLIENT_FREE;
}
