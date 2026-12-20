#include "brody/codec.h"

#include <math.h>
#include <string.h>

/* No snprintf and no strtod here (the libraries may not call them: tools/check-symbols.py): the numbers are read and
 * written by hand, in single precision. */

/* --- the code names ------------------------------------------------------------------------------------ */

static const char *const code_names[BRODY_CODEC_CODE_COUNT] = {
    "ok", "bad_json", "too_long", "too_deep", "unknown_message", "unknown_version", "missing_field", "bad_value",
    "out_of_range", "no_session", "queue_full", "not_commander", "bad_token"
};

const char *brody_codec_code_name(int code)
{
    return (code >= 0 && code < BRODY_CODEC_CODE_COUNT) ? code_names[code] : "unknown";
}

static const char *const state_names[] = { "rest", "standing up", "standing", "walking", "sitting down", "fault" };
static const char *const report_names[] = {
    "none", "stand_refused", "sit_refused", "pose_refused", "edge", "idle_timeout", "link_lost", "battery_low",
    "servo_fault", "bus_fault", "tipped", "imu_stale", "foot_no_floor", "level_limit"
};
_Static_assert(sizeof state_names / sizeof state_names[0] == BRODY_STATE_FAULT + 1, "a state without a name");
_Static_assert(sizeof report_names / sizeof report_names[0] == BRODY_REPORT_LEVEL_LIMIT + 1, "a report without a name");

/* --- reading ------------------------------------------------------------------------------------------- */

typedef struct {
    const char *p, *end;
} cur;

static const float pow10_f[11] = { 1.0f, 1e1f, 1e2f, 1e3f, 1e4f, 1e5f, 1e6f, 1e7f, 1e8f, 1e9f, 1e10f };

static void skip_ws(cur *c)
{
    while (c->p < c->end && (*c->p == ' ' || *c->p == '\t' || *c->p == '\n' || *c->p == '\r')) {
        c->p++;
    }
}

static int is_digit(char ch)
{
    return ch >= '0' && ch <= '9';
}

static int hex4(cur *c, unsigned *out)
{
    unsigned v = 0;
    int i;
    if (c->end - c->p < 4) {
        return 0;
    }
    for (i = 0; i < 4; i++) {
        char ch = *c->p++;
        unsigned d;
        if (ch >= '0' && ch <= '9') {
            d = (unsigned)(ch - '0');
        } else if (ch >= 'a' && ch <= 'f') {
            d = (unsigned)(ch - 'a') + 10u;
        } else if (ch >= 'A' && ch <= 'F') {
            d = (unsigned)(ch - 'A') + 10u;
        } else {
            return 0;
        }
        v = v * 16u + d;
    }
    *out = v;
    return 1;
}

/* A string at c->p (a quote). The decoded bytes go to `out` (may be null) up to cap-1, then a NUL; `*n` is how many
 * were stored and `*trunc` is set if it did not all fit. An escape that is not a plain ASCII character is stored as
 * '?': the strings of the contract are plain. */
static int read_string(cur *c, char *out, size_t cap, size_t *n, int *trunc)
{
    size_t k = 0;
    int cut = 0;
    if (c->p >= c->end || *c->p != '"') {
        return BRODY_CODEC_BAD_JSON;
    }
    c->p++;
    for (;;) {
        unsigned char ch;
        char put;
        if (c->p >= c->end) {
            return BRODY_CODEC_BAD_JSON;
        }
        ch = (unsigned char)*c->p++;
        if (ch == '"') {
            break;
        }
        if (ch < 0x20) {
            return BRODY_CODEC_BAD_JSON;
        }
        put = (char)ch;
        if (ch == '\\') {
            if (c->p >= c->end) {
                return BRODY_CODEC_BAD_JSON;
            }
            switch (*c->p++) {
            case '"': put = '"'; break;
            case '\\': put = '\\'; break;
            case '/': put = '/'; break;
            case 'b': put = '\b'; break;
            case 'f': put = '\f'; break;
            case 'n': put = '\n'; break;
            case 'r': put = '\r'; break;
            case 't': put = '\t'; break;
            case 'u': {
                unsigned v;
                if (!hex4(c, &v)) {
                    return BRODY_CODEC_BAD_JSON;
                }
                put = (v >= 1u && v < 0x80u) ? (char)v : '?';
                break;
            }
            default:
                return BRODY_CODEC_BAD_JSON;
            }
        }
        if (out != NULL && k + 1 < cap) {
            out[k++] = put;
        } else {
            cut = 1;
        }
    }
    if (out != NULL && cap > 0) {
        out[k] = '\0';
    }
    if (n != NULL) {
        *n = k;
    }
    if (trunc != NULL) {
        *trunc = cut;
    }
    return BRODY_CODEC_OK;
}

/* A number of the JSON grammar, in single precision. Too large a number is an infinity, too small a zero: the
 * ranges are checked by the caller. */
static int read_number(cur *c, float *out)
{
    int neg = 0, digits = 0, e10 = 0, eneg = 0, ex = 0;
    uint64_t mant = 0;
    float f;
    if (c->p < c->end && *c->p == '-') {
        neg = 1;
        c->p++;
    }
    if (c->p >= c->end || !is_digit(*c->p)) {
        return BRODY_CODEC_BAD_JSON;
    }
    if (*c->p == '0') {
        c->p++;
    } else {
        while (c->p < c->end && is_digit(*c->p)) {
            if (digits < 18) {
                mant = mant * 10u + (uint64_t)(*c->p - '0');
                if (mant != 0) {
                    digits++;
                }
            } else {
                e10++;
            }
            c->p++;
        }
    }
    if (c->p < c->end && *c->p == '.') {
        c->p++;
        if (c->p >= c->end || !is_digit(*c->p)) {
            return BRODY_CODEC_BAD_JSON;
        }
        while (c->p < c->end && is_digit(*c->p)) {
            if (digits < 18) {
                mant = mant * 10u + (uint64_t)(*c->p - '0');
                if (mant != 0) {
                    digits++;
                }
                e10--;
            }
            c->p++;
        }
    }
    if (c->p < c->end && (*c->p == 'e' || *c->p == 'E')) {
        c->p++;
        if (c->p < c->end && (*c->p == '+' || *c->p == '-')) {
            eneg = *c->p == '-';
            c->p++;
        }
        if (c->p >= c->end || !is_digit(*c->p)) {
            return BRODY_CODEC_BAD_JSON;
        }
        while (c->p < c->end && is_digit(*c->p)) {
            if (ex < 100000) {
                ex = ex * 10 + (*c->p - '0');
            }
            c->p++;
        }
        e10 += eneg ? -ex : ex;
    }
    if (mant == 0 || e10 < -120) {
        f = 0.0f;
    } else if (e10 > 120) {
        f = INFINITY;
    } else {
        f = (float)mant;
        while (e10 > 0 && !isinf(f)) {
            int s = e10 > 10 ? 10 : e10;
            f *= pow10_f[s];
            e10 -= s;
        }
        while (e10 < 0 && f != 0.0f) {
            int s = -e10 > 10 ? 10 : -e10;
            f /= pow10_f[s];
            e10 += s;
        }
    }
    *out = neg ? -f : f;
    return BRODY_CODEC_OK;
}

static int literal(cur *c, const char *word)
{
    size_t n = strlen(word);
    if ((size_t)(c->end - c->p) < n || memcmp(c->p, word, n) != 0) {
        return BRODY_CODEC_BAD_JSON;
    }
    c->p += n;
    return BRODY_CODEC_OK;
}

/* Any value, read and thrown away. `depth` is the nesting of the container that holds it. */
static int skip_value(cur *c, int depth)
{
    int rc;
    skip_ws(c);
    if (c->p >= c->end) {
        return BRODY_CODEC_BAD_JSON;
    }
    switch (*c->p) {
    case '"':
        return read_string(c, NULL, 0, NULL, NULL);
    case 't':
        return literal(c, "true");
    case 'f':
        return literal(c, "false");
    case 'n':
        return literal(c, "null");
    case '{':
    case '[': {
        char close = *c->p == '{' ? '}' : ']';
        int object = *c->p == '{';
        if (depth + 1 > BRODY_CODEC_MAX_DEPTH) {
            return BRODY_CODEC_TOO_DEEP;
        }
        c->p++;
        skip_ws(c);
        if (c->p < c->end && *c->p == close) {
            c->p++;
            return BRODY_CODEC_OK;
        }
        for (;;) {
            if (object) {
                skip_ws(c);
                rc = read_string(c, NULL, 0, NULL, NULL);
                if (rc != BRODY_CODEC_OK) {
                    return rc;
                }
                skip_ws(c);
                if (c->p >= c->end || *c->p != ':') {
                    return BRODY_CODEC_BAD_JSON;
                }
                c->p++;
            }
            rc = skip_value(c, depth + 1);
            if (rc != BRODY_CODEC_OK) {
                return rc;
            }
            skip_ws(c);
            if (c->p >= c->end) {
                return BRODY_CODEC_BAD_JSON;
            }
            if (*c->p == ',') {
                c->p++;
                continue;
            }
            if (*c->p == close) {
                c->p++;
                return BRODY_CODEC_OK;
            }
            return BRODY_CODEC_BAD_JSON;
        }
    }
    default: {
        float dummy;
        return read_number(c, &dummy);
    }
    }
}

/* The members of the contract that the server may send. */
enum { K_T, K_V, K_TOKEN, K_ROLE, K_VX, K_VY, K_WZ, K_Z, K_ROLL, K_PITCH, K_YAW, K_COUNT };
static const char *const key_names[K_COUNT] = { "t", "v", "token", "role", "vx", "vy", "wz", "z", "roll", "pitch", "yaw" };

static int key_index(const char *key, size_t n)
{
    int i;
    for (i = 0; i < K_COUNT; i++) {
        if (n == strlen(key_names[i]) && memcmp(key, key_names[i], n) == 0) {
            return i;
        }
    }
    return -1;
}

static int is_string_key(int k)
{
    return k == K_T || k == K_TOKEN || k == K_ROLE;
}

static int fail(brody_codec_error *err, int code, const char *field)
{
    if (err != NULL) {
        size_t i = 0;
        err->code = code;
        for (; field != NULL && field[i] != '\0' && i + 1 < BRODY_CODEC_FIELD_MAX; i++) {
            err->field[i] = field[i];
        }
        err->field[i] = '\0';
    }
    return code;
}

static int is(const char *s, const char *word)
{
    size_t n = strlen(word);
    return strlen(s) == n && memcmp(s, word, n) == 0;
}

static int in_range(float x, float lo, float hi)
{
    return x >= lo && x <= hi;   /* false for NaN */
}

int brody_codec_decode(const char *text, size_t len, brody_msg_in *msg, brody_codec_hello *hello, brody_codec_error *err)
{
    cur c;
    char tname[16], role[12];
    float num[K_COUNT];
    unsigned have = 0, bad = 0;
    int rc, kind;
    brody_msg_in r;

    memset(msg, 0, sizeof *msg);
    if (hello != NULL) {
        memset(hello, 0, sizeof *hello);
    }
    (void)fail(err, BRODY_CODEC_OK, NULL);
    memset(num, 0, sizeof num);
    tname[0] = role[0] = '\0';
    if (text == NULL) {
        return fail(err, BRODY_CODEC_BAD_JSON, NULL);
    }
    if (len > BRODY_CODEC_MAX_TEXT) {
        return fail(err, BRODY_CODEC_TOO_LONG, NULL);
    }
    c.p = text;
    c.end = text + len;
    skip_ws(&c);
    if (c.p >= c.end || *c.p != '{') {
        return fail(err, BRODY_CODEC_BAD_JSON, NULL);
    }
    c.p++;
    skip_ws(&c);
    if (c.p < c.end && *c.p == '}') {
        c.p++;
    } else {
        for (;;) {
            char key[16];
            size_t kn = 0;
            int ktrunc = 0, k;
            skip_ws(&c);
            rc = read_string(&c, key, sizeof key, &kn, &ktrunc);
            if (rc != BRODY_CODEC_OK) {
                return fail(err, rc, NULL);
            }
            skip_ws(&c);
            if (c.p >= c.end || *c.p != ':') {
                return fail(err, BRODY_CODEC_BAD_JSON, NULL);
            }
            c.p++;
            skip_ws(&c);
            k = ktrunc ? -1 : key_index(key, kn);
            if (k < 0) {
                rc = skip_value(&c, 1);
                if (rc != BRODY_CODEC_OK) {
                    return fail(err, rc, NULL);
                }
            } else {
                if (have & (1u << k)) {
                    return fail(err, BRODY_CODEC_BAD_JSON, key_names[k]);
                }
                have |= 1u << k;
                if (c.p >= c.end) {
                    return fail(err, BRODY_CODEC_BAD_JSON, NULL);
                }
                if (is_string_key(k)) {
                    if (*c.p != '"') {
                        bad |= 1u << k;
                        rc = skip_value(&c, 1);
                    } else {
                        int trunc = 0;
                        char *dst = k == K_T ? tname : k == K_ROLE ? role : hello != NULL ? hello->token : NULL;
                        size_t cap = k == K_T ? sizeof tname : k == K_ROLE ? sizeof role : BRODY_CODEC_TOKEN_MAX + 1;
                        rc = read_string(&c, dst, cap, NULL, &trunc);
                        if (trunc && dst != NULL) {
                            bad |= 1u << k;
                        }
                    }
                } else if (*c.p == '-' || is_digit(*c.p)) {
                    rc = read_number(&c, &num[k]);
                } else {
                    bad |= 1u << k;
                    rc = skip_value(&c, 1);
                }
                if (rc != BRODY_CODEC_OK) {
                    return fail(err, rc, NULL);
                }
            }
            skip_ws(&c);
            if (c.p >= c.end) {
                return fail(err, BRODY_CODEC_BAD_JSON, NULL);
            }
            if (*c.p == ',') {
                c.p++;
                continue;
            }
            if (*c.p == '}') {
                c.p++;
                break;
            }
            return fail(err, BRODY_CODEC_BAD_JSON, NULL);
        }
    }
    skip_ws(&c);
    if (c.p != c.end) {
        return fail(err, BRODY_CODEC_BAD_JSON, NULL);   /* more than one value */
    }

#define NEED(k)                                                                                      \
    do {                                                                                             \
        if (!(have & (1u << (k)))) {                                                                 \
            return fail(err, BRODY_CODEC_MISSING_FIELD, key_names[k]);                               \
        }                                                                                            \
        if (bad & (1u << (k))) {                                                                     \
            return fail(err, BRODY_CODEC_BAD_VALUE, key_names[k]);                                   \
        }                                                                                            \
    } while (0)

    NEED(K_T);
    NEED(K_V);
    if (num[K_V] != floorf(num[K_V]) || !in_range(num[K_V], -1e6f, 1e6f)) {
        return fail(err, BRODY_CODEC_BAD_VALUE, "v");
    }
    if ((int)num[K_V] != BRODY_PROTOCOL_VERSION) {
        return fail(err, BRODY_CODEC_UNKNOWN_VERSION, "v");
    }
    if (is(tname, "hello")) {
        kind = BRODY_MSG_HELLO;
    } else if (is(tname, "stand")) {
        kind = BRODY_MSG_STAND;
    } else if (is(tname, "sit")) {
        kind = BRODY_MSG_SIT;
    } else if (is(tname, "twist")) {
        kind = BRODY_MSG_TWIST;
    } else if (is(tname, "pose")) {
        kind = BRODY_MSG_POSE;
    } else if (is(tname, "stop")) {
        kind = BRODY_MSG_STOP;
    } else {
        return fail(err, BRODY_CODEC_UNKNOWN_MESSAGE, "t");
    }

    memset(&r, 0, sizeof r);
    r.kind = kind;
    r.version = BRODY_PROTOCOL_VERSION;
    if (kind == BRODY_MSG_TWIST) {
        NEED(K_VX);
        NEED(K_VY);
        NEED(K_WZ);
        if (!in_range(num[K_VX], -BRODY_CODEC_MAX_SPEED_M_S, BRODY_CODEC_MAX_SPEED_M_S)) {
            return fail(err, BRODY_CODEC_OUT_OF_RANGE, "vx");
        }
        if (!in_range(num[K_VY], -BRODY_CODEC_MAX_SPEED_M_S, BRODY_CODEC_MAX_SPEED_M_S)) {
            return fail(err, BRODY_CODEC_OUT_OF_RANGE, "vy");
        }
        if (!in_range(num[K_WZ], -BRODY_CODEC_MAX_TURN_RAD_S, BRODY_CODEC_MAX_TURN_RAD_S)) {
            return fail(err, BRODY_CODEC_OUT_OF_RANGE, "wz");
        }
        r.vx_m_s = num[K_VX];
        r.vy_m_s = num[K_VY];
        r.wz_rad_s = num[K_WZ];
    } else if (kind == BRODY_MSG_POSE) {
        NEED(K_Z);
        NEED(K_ROLL);
        NEED(K_PITCH);
        NEED(K_YAW);
        if (!in_range(num[K_Z], 0.0f, BRODY_CODEC_MAX_Z_M)) {
            return fail(err, BRODY_CODEC_OUT_OF_RANGE, "z");
        }
        if (!in_range(num[K_ROLL], -BRODY_CODEC_MAX_ANGLE_RAD, BRODY_CODEC_MAX_ANGLE_RAD)) {
            return fail(err, BRODY_CODEC_OUT_OF_RANGE, "roll");
        }
        if (!in_range(num[K_PITCH], -BRODY_CODEC_MAX_ANGLE_RAD, BRODY_CODEC_MAX_ANGLE_RAD)) {
            return fail(err, BRODY_CODEC_OUT_OF_RANGE, "pitch");
        }
        if (!in_range(num[K_YAW], -BRODY_CODEC_MAX_ANGLE_RAD, BRODY_CODEC_MAX_ANGLE_RAD)) {
            return fail(err, BRODY_CODEC_OUT_OF_RANGE, "yaw");
        }
        r.z_m = num[K_Z];
        r.roll_rad = num[K_ROLL];
        r.pitch_rad = num[K_PITCH];
        r.yaw_rad = num[K_YAW];
    } else if (kind == BRODY_MSG_HELLO) {
        int watch = 0;
        if (have & (1u << K_ROLE)) {
            if (bad & (1u << K_ROLE)) {
                return fail(err, BRODY_CODEC_BAD_VALUE, "role");
            }
            if (is(role, "watch")) {
                watch = 1;
            } else if (!is(role, "command")) {
                return fail(err, BRODY_CODEC_BAD_VALUE, "role");
            }
        }
        if ((have & (1u << K_TOKEN)) && (bad & (1u << K_TOKEN))) {
            return fail(err, BRODY_CODEC_BAD_VALUE, "token");
        }
        if (hello != NULL) {
            hello->watch = watch;
            if (!(have & (1u << K_TOKEN))) {
                hello->token[0] = '\0';
            }
        }
    }
#undef NEED
    *msg = r;
    return BRODY_CODEC_OK;
}

/* --- writing ------------------------------------------------------------------------------------------- */

typedef struct {
    char *p;
    size_t cap, n;
    int over;
} out;

static void put_c(out *o, char ch)
{
    if (o->n + 1 < o->cap) {
        o->p[o->n] = ch;
    } else {
        o->over = 1;
    }
    o->n++;
}

static void put_s(out *o, const char *s)
{
    while (*s != '\0') {
        put_c(o, *s++);
    }
}

static void put_u(out *o, uint64_t v)
{
    char tmp[20];
    int i = 0;
    do {
        tmp[i++] = (char)('0' + (int)(v % 10u));
        v /= 10u;
    } while (v != 0);
    while (i > 0) {
        put_c(o, tmp[--i]);
    }
}

static void put_i(out *o, int64_t v)
{
    if (v < 0) {
        put_c(o, '-');
        put_u(o, (uint64_t)(-(v + 1)) + 1u);
    } else {
        put_u(o, (uint64_t)v);
    }
}

/* A float with `dec` decimals (at least one digit after the point); null for what JSON cannot say. */
static void put_f(out *o, float v, int dec)
{
    float scaled;
    uint64_t x, unit = 1, frac;
    int i;
    if (!isfinite(v) || fabsf(v) >= 1e9f) {
        put_s(o, "null");
        return;
    }
    for (i = 0; i < dec; i++) {
        unit *= 10u;
    }
    scaled = fabsf(v) * (float)unit;
    x = (uint64_t)(scaled + 0.5f);
    if (v < 0.0f && x != 0) {
        put_c(o, '-');
    }
    put_u(o, x / unit);
    put_c(o, '.');
    frac = x % unit;
    for (i = 0; i < dec; i++) {
        unit /= 10u;
        put_c(o, (char)('0' + (int)((frac / unit) % 10u)));
    }
}

static void key(out *o, const char *name)
{
    put_c(o, '"');
    put_s(o, name);
    put_s(o, "\":");
}

static void put_str(out *o, const char *s)
{
    put_c(o, '"');
    put_s(o, s);
    put_c(o, '"');
}

static void head(out *o, const char *t)
{
    put_s(o, "{\"t\":\"");
    put_s(o, t);
    put_s(o, "\",\"v\":");
    put_u(o, BRODY_PROTOCOL_VERSION);
}

static void put_fault(out *o, int fault)
{
    key(o, "fault");
    if (fault > 0 && fault <= BRODY_REPORT_LEVEL_LIMIT) {
        put_str(o, report_names[fault]);
    } else {
        put_s(o, "null");
    }
}

static void arr_u8(out *o, const char *name, const uint8_t *a, int n)
{
    int i;
    put_c(o, ',');
    key(o, name);
    put_c(o, '[');
    for (i = 0; i < n; i++) {
        if (i > 0) {
            put_c(o, ',');
        }
        put_u(o, a[i]);
    }
    put_c(o, ']');
}

static void arr_i16(out *o, const char *name, const int16_t *a, int n)
{
    int i;
    put_c(o, ',');
    key(o, name);
    put_c(o, '[');
    for (i = 0; i < n; i++) {
        if (i > 0) {
            put_c(o, ',');
        }
        put_i(o, a[i]);
    }
    put_c(o, ']');
}

static void arr_u32(out *o, const char *name, const uint32_t *a, int n)
{
    int i;
    put_c(o, ',');
    key(o, name);
    put_c(o, '[');
    for (i = 0; i < n; i++) {
        if (i > 0) {
            put_c(o, ',');
        }
        put_u(o, a[i]);
    }
    put_c(o, ']');
}

static void arr_f(out *o, const char *name, const float *a, int n, int dec)
{
    int i;
    put_c(o, ',');
    key(o, name);
    put_c(o, '[');
    for (i = 0; i < n; i++) {
        if (i > 0) {
            put_c(o, ',');
        }
        put_f(o, a[i], dec);
    }
    put_c(o, ']');
}

static void num_f(out *o, const char *name, float v, int dec)
{
    put_c(o, ',');
    key(o, name);
    put_f(o, v, dec);
}

static void num_age(out *o, const char *name, uint32_t us)
{
    put_c(o, ',');
    key(o, name);
    if (us == 0xFFFFFFFFu) {
        put_s(o, "null");
    } else {
        put_u(o, us);
    }
}

static size_t finish(out *o)
{
    if (o->cap > 0) {
        o->p[o->over ? 0 : o->n] = '\0';
    }
    return o->over ? 0 : o->n;
}

size_t brody_codec_encode(const brody_msg_out *m, char *buf, size_t cap)
{
    out o;
    int state_ok;
    o.p = buf;
    o.cap = cap;
    o.n = 0;
    o.over = 0;
    if (m == NULL || buf == NULL || cap == 0) {
        return 0;
    }
    state_ok = m->state >= 0 && m->state <= BRODY_STATE_FAULT;
    switch (m->kind) {
    case BRODY_MSG_STATE:
    case BRODY_MSG_TELEMETRY:
        head(&o, m->kind == BRODY_MSG_STATE ? "state" : "telemetry");
        put_s(&o, ",\"time_us\":");
        put_u(&o, m->time_us);
        put_c(&o, ',');
        key(&o, "state");
        put_str(&o, state_ok ? state_names[m->state] : "fault");
        put_s(&o, m->moving ? ",\"moving\":true," : ",\"moving\":false,");
        put_fault(&o, m->fault);
        if (m->kind == BRODY_MSG_TELEMETRY) {
            num_f(&o, "voltage_v", m->voltage_v, 2);
            num_f(&o, "hottest_c", m->hottest_c, 1);
            put_s(&o, ",\"hottest_servo\":");
            put_i(&o, m->hottest_servo);
            arr_u8(&o, "contact", m->contact, BRODY_LEG_COUNT);
            arr_i16(&o, "load", m->load, BRODY_LEG_COUNT);
            arr_u32(&o, "cycle_us", m->cycle_us, BRODY_BUS_COUNT);
            arr_u32(&o, "failed_packets", m->failed_packets, BRODY_BUS_COUNT);
            put_s(&o, ",\"overruns\":");
            put_u(&o, m->overruns);
            put_s(&o, ",\"sensors\":");
            put_u(&o, m->sensors);
            arr_f(&o, "pressure_kpa", m->pressure_kpa, BRODY_LEG_COUNT, 3);
            arr_u8(&o, "foot_touch", m->foot_touch, BRODY_LEG_COUNT);
            arr_u8(&o, "foot_trusted", m->foot_trusted, BRODY_LEG_COUNT);
            arr_u8(&o, "foot_saturated", m->foot_saturated, BRODY_LEG_COUNT);
            put_s(&o, ",\"cop_mm\":");
            if (m->cop_valid) {
                put_c(&o, '[');
                put_f(&o, m->cop_x_mm, 2);
                put_c(&o, ',');
                put_f(&o, m->cop_y_mm, 2);
                put_c(&o, ']');
            } else {
                put_s(&o, "null");
            }
            num_f(&o, "roll_sensed_rad", m->roll_sensed_rad, 5);
            num_f(&o, "pitch_sensed_rad", m->pitch_sensed_rad, 5);
            num_age(&o, "feet_age_us", m->feet_age_us);
            num_age(&o, "imu_age_us", m->imu_age_us);
        }
        put_c(&o, '}');
        break;
    case BRODY_MSG_EVENT:
        head(&o, "event");
        put_s(&o, ",\"time_us\":");
        put_u(&o, m->time_us);
        put_c(&o, ',');
        key(&o, "event");
        put_str(&o, (m->event > 0 && m->event <= BRODY_REPORT_LEVEL_LIMIT) ? report_names[m->event] : "none");
        put_s(&o, ",\"servo\":");
        if (m->servo > 0) {
            put_i(&o, m->servo);
        } else {
            put_s(&o, "null");
        }
        put_s(&o, ",\"bus\":");
        if (m->bus >= 0) {
            put_i(&o, m->bus);
        } else {
            put_s(&o, "null");
        }
        put_c(&o, ',');
        key(&o, "state");
        put_str(&o, state_ok ? state_names[m->state] : "fault");
        put_c(&o, '}');
        break;
    default:
        buf[0] = '\0';
        return 0;
    }
    return finish(&o);
}

size_t brody_codec_encode_error(int code, const char *field, char *buf, size_t cap)
{
    out o;
    o.p = buf;
    o.cap = cap;
    o.n = 0;
    o.over = 0;
    if (buf == NULL || cap == 0) {
        return 0;
    }
    head(&o, "error");
    put_c(&o, ',');
    key(&o, "code");
    put_str(&o, brody_codec_code_name(code));
    if (field != NULL && field[0] != '\0') {
        size_t i;
        put_s(&o, ",\"field\":\"");
        for (i = 0; field[i] != '\0' && i + 1 < BRODY_CODEC_FIELD_MAX; i++) {
            char ch = field[i];
            int plain = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') || ch == '_';
            put_c(&o, plain ? ch : '_');
        }
        put_c(&o, '"');
    }
    put_c(&o, '}');
    return finish(&o);
}

size_t brody_codec_encode_hello(int watch, const char *body, uint64_t time_us, char *buf, size_t cap)
{
    out o;
    size_t i;
    o.p = buf;
    o.cap = cap;
    o.n = 0;
    o.over = 0;
    if (buf == NULL || cap == 0) {
        return 0;
    }
    head(&o, "hello");
    put_s(&o, ",\"time_us\":");
    put_u(&o, time_us);
    put_s(&o, ",\"role\":");
    put_str(&o, watch ? "watch" : "command");
    put_s(&o, ",\"body\":\"");
    for (i = 0; body != NULL && body[i] != '\0' && i < 32; i++) {
        char ch = body[i];
        int plain = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') || ch == '_' || ch == '-' || ch == '.';
        put_c(&o, plain ? ch : '_');
    }
    put_s(&o, "\"}");
    return finish(&o);
}
