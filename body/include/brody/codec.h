#ifndef BRODY_CODEC_H
#define BRODY_CODEC_H

/* The JSON text of the body protocol (docs/campaign/body-protocol.md, version 1) and the message structs of
 * msg.h, both ways. One text is one message; the WebSocket that carries the texts is not here. Portable C11,
 * single precision, no heap, no input or output, no recursion deeper than BRODY_CODEC_MAX_DEPTH. The same
 * file runs in the firmware and in the emulator. Whatever the text is, nothing is read or written out of
 * the bounds given, and a text that is not a message of the contract is refused with a code. */

#include <stddef.h>

#include "brody/msg.h"

#define BRODY_PROTOCOL_VERSION 1

#define BRODY_CODEC_MAX_TEXT 1024    /* the longest text taken in (a longer one is refused: too_long) */
#define BRODY_CODEC_MAX_OUT 2048     /* a buffer of this size holds any message the body sends */
#define BRODY_CODEC_MAX_DEPTH 8      /* nesting of the values that are skipped (unknown fields) */
#define BRODY_CODEC_TOKEN_MAX 64     /* longest token of a hello (without the end of string) */
#define BRODY_CODEC_FIELD_MAX 24     /* a field name in an error, with the end of string */

/* The range of the values the server may send. A value outside is refused (out_of_range); inside it, the body may
 * still limit it to what the legs can do (the gait clamps a twist; a pose that cannot be made is refused by the
 * core with an event). */
#define BRODY_CODEC_MAX_SPEED_M_S 1.0f
#define BRODY_CODEC_MAX_TURN_RAD_S 3.0f
#define BRODY_CODEC_MAX_Z_M 0.3f
#define BRODY_CODEC_MAX_ANGLE_RAD 1.0f

typedef enum {
    BRODY_CODEC_OK = 0,
    BRODY_CODEC_BAD_JSON,           /* not one JSON object, or a duplicate member */
    BRODY_CODEC_TOO_LONG,           /* longer than BRODY_CODEC_MAX_TEXT */
    BRODY_CODEC_TOO_DEEP,           /* nested deeper than BRODY_CODEC_MAX_DEPTH */
    BRODY_CODEC_UNKNOWN_MESSAGE,    /* "t" is not a message the server may send */
    BRODY_CODEC_UNKNOWN_VERSION,    /* "v" is not BRODY_PROTOCOL_VERSION */
    BRODY_CODEC_MISSING_FIELD,
    BRODY_CODEC_BAD_VALUE,          /* a field of the wrong type, or not a number the format allows */
    BRODY_CODEC_OUT_OF_RANGE,
    /* the codes below are not found by the codec: the layer that carries the texts raises them */
    BRODY_CODEC_NO_SESSION,         /* a command before the hello */
    BRODY_CODEC_QUEUE_FULL,         /* the body could not take the message now */
    BRODY_CODEC_NOT_COMMANDER,      /* a client that may only read sent a command */
    BRODY_CODEC_BAD_TOKEN,
    BRODY_CODEC_CODE_COUNT
} brody_codec_code;

typedef struct {
    int code;                       /* brody_codec_code */
    char field[BRODY_CODEC_FIELD_MAX];   /* the member the code is about, "" if none; only letters, digits and _ */
} brody_codec_error;

/* What a hello carries besides its version. */
typedef struct {
    char token[BRODY_CODEC_TOKEN_MAX + 1];
    int watch;                      /* 1 if it asked only to read ("role":"watch") */
} brody_codec_hello;

/* The name of a code ("bad_json", ...); "unknown" outside the range. */
const char *brody_codec_code_name(int code);

/* One text of the server into a message. Returns 0 (BRODY_CODEC_OK) and fills `msg`, or the code and leaves `msg`
 * zero. `hello` (may be null) is filled for a hello; `err` (may be null) names the field. */
int brody_codec_decode(const char *text, size_t len, brody_msg_in *msg, brody_codec_hello *hello, brody_codec_error *err);

/* A message of the body as one text, ending in a NUL that is not counted. Returns the length, or 0 if it does not
 * fit in `cap` bytes (then buf[0] is a NUL if cap > 0) or the kind is unknown. */
size_t brody_codec_encode(const brody_msg_out *msg, char *buf, size_t cap);

/* An error message for the server; `field` may be null. */
size_t brody_codec_encode_error(int code, const char *field, char *buf, size_t cap);

/* The answer to a hello: the role that was given (watch = 1 may only read), the name of this body and the clock of the
 * body when it was made (`time_us`): a client that reads on until a message with a later time knows that the body has taken
 * everything it sent before the hello. */
size_t brody_codec_encode_hello(int watch, const char *body, uint64_t time_us, char *buf, size_t cap);

#endif
