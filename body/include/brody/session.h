#ifndef BRODY_SESSION_H
#define BRODY_SESSION_H

/* The rules of the connections of the body protocol (docs/campaign/body-protocol.md, "Opening the session" and
 * "Error"), written once, for the emulator and for the firmware. The codec (codec.h) reads and writes the texts; the
 * link (link.h) keeps the one session of the body and its watchdogs; this layer stands between them and the
 * transport (the WebSocket, which is not here): it knows up to BRODY_SESSION_MAX_CLIENTS connections, decides what
 * each text means, and says what goes to whom. No input or output, no heap, no clock of its own; portable C11.
 *
 *  - The first message of a client must be a `hello` with the token (compared in constant time); before it every
 *    command is `no_session`. A `hello` is answered every time, with the clock of the body and the role given.
 *  - The first client that says hello without asking to watch commands; the others only read. A command from a
 *    reader is `not_commander`. When the commander leaves (or is closed), the role is free: the next hello that does
 *    not ask to watch takes it. A reader that said hello is never promoted by itself.
 *  - A command goes to the link of the body; if the link refuses it the client gets `no_session` (the session of the
 *    link is closed: a hello opens it again) or `queue_full` (try again), from what the link answered, not from a guess.
 *  - What the body sends (`state`, `telemetry`, `event`) goes to every client that said hello. A client that cannot
 *    take a text now (the transport says FULL) loses telemetry, which is only the latest reading; but a `state`, an
 *    `event`, an error or a hello answer may not be lost, so that client, and only it, is closed.
 *  - A text or a binary frame that is not a message gets its error (`bad_json` for a binary frame, the codes of the
 *    codec for the rest) whatever the state of the client.
 *
 * The shape: a table of callbacks that the transport fills in (`brody_session_ops`), and calls that the transport
 * makes. The layer calls `send` at once, inside the call that caused it, with a text that lives in the state of the layer
 * and is valid only until `send` returns (the transport copies it or writes it); there is no output buffer to drain
 * and no queue in the layer, because the transport already has a queue for each connection and is the one that knows
 * when it is full. A callback keeps the layer free of sockets, tasks and clocks, and of the sizes of every
 * possible buffer.
 *
 * What may be called from where (the firmware has a task that receives frames and a task that runs the body every
 * 20 ms): the state of the layer has no lock, so ALL calls below, and all its callbacks, must come from ONE task (the
 * transport's), and they are not re-entrant (a callback must not call the layer). The body task does not call the layer:
 * the `send` of its machine puts each message in a small queue of the firmware, and the transport task takes them out and
 * calls brody_session_out. The `push` callback, called from the transport task, is the one place where the two tasks
 * meet: the firmware makes it safe against brody_body_run (a mutex around both, or a queue). The emulator is one thread
 * and calls the layer between two steps of the body. */

#include <stddef.h>
#include <stdint.h>

#include "brody/codec.h"
#include "brody/link.h"
#include "brody/msg.h"

#define BRODY_SESSION_MAX_CLIENTS 4
#define BRODY_SESSION_NAME_MAX 16      /* the name of the body in the hello answer, without the end of string */

/* The answer of the `send` callback. */
#define BRODY_SESSION_SENT 0
#define BRODY_SESSION_FULL 1           /* the connection cannot take it now (its queue is full) */

typedef struct {
    void *user;
    /* the clock of the body, microseconds: it goes in the hello answer */
    uint64_t (*now_us)(void *user);
    /* one text to one client (not NUL-terminated; valid until it returns): BRODY_SESSION_SENT or BRODY_SESSION_FULL */
    int (*send)(void *user, int client, const char *text, size_t len);
    /* a message to the link of the body: what brody_link_push answers (BRODY_LINK_*). It may be called while the
     * body runs on another task, and `state` sent by a new session may come out of it: see the notes above. */
    int (*push)(void *user, const brody_msg_in *msg);
    /* ask the transport to close the connection of this client (too slow: WebSocket 1013). The transport still tells
     * brody_session_left when it is closed; until then the layer ignores the client. */
    void (*close)(void *user, int client);
} brody_session_ops;

typedef enum {
    BRODY_CLIENT_FREE = 0,
    BRODY_CLIENT_NEW,        /* connected, no hello yet */
    BRODY_CLIENT_ACTIVE,     /* said hello: gets the messages of the body */
    BRODY_CLIENT_CLOSING     /* the layer asked to close it: it gets and says nothing */
} brody_client_state;

typedef struct {
    uint8_t state;           /* brody_client_state */
} brody_session_client;

typedef struct {
    brody_session_ops ops;
    char token[BRODY_CODEC_TOKEN_MAX + 1];
    char name[BRODY_SESSION_NAME_MAX + 1];
    int commander;                                   /* index of the client that commands, -1 if none */
    brody_session_client client[BRODY_SESSION_MAX_CLIENTS];
    char text[BRODY_CODEC_MAX_OUT];                  /* where every text out is written (not on the stack) */
} brody_session;

/* sizeof(brody_session), for callers that cannot see the header (the emulator, through ctypes). */
size_t brody_session_size(void);
/* The token (at most BRODY_CODEC_TOKEN_MAX characters) and the name of the body (cut at BRODY_SESSION_NAME_MAX).
 * Returns 0, or -1 if the token is too long, or a callback is missing. The ops are copied. */
int brody_session_init(brody_session *s, const brody_session_ops *ops, const char *token, const char *name);

/* A connection arrived. Returns its number (0 to BRODY_SESSION_MAX_CLIENTS - 1), or -1 if all the places are taken: the
 * transport then refuses it itself (WebSocket 1013). */
int brody_session_connect(brody_session *s);
/* A text frame, whole, of `len` bytes (it need not end in NUL). */
void brody_session_text(brody_session *s, int client, const char *text, size_t len);
/* A binary frame: `bad_json`. */
void brody_session_binary(brody_session *s, int client);
/* The connection is gone (closed by the peer, by the transport, or after the `close` callback). Frees the place; if the
 * client commanded, the role is free. Nothing is sent to anyone. */
void brody_session_left(brody_session *s, int client);
/* A message of the body: to every client that said hello. A telemetry may be lost for a client that is full, the rest
 * closes it (and only it). */
void brody_session_out(brody_session *s, const brody_msg_out *msg);

/* For tests and for the transport's records. */
int brody_session_commander(const brody_session *s);              /* the client that commands, or -1 */
int brody_session_client_state(const brody_session *s, int client);   /* brody_client_state; FREE outside the range */

#endif
