/* Random texts, damaged messages and random messages out, against the codec: no byte is read or written out of
 * bounds (the text is given in a block of exactly its length; the sanitizers judge), and whatever it takes in
 * is inside the ranges of the contract; whatever it writes is JSON that it reads back as a well-formed object. */
#include <math.h>
#include <stdlib.h>

#include "brody/codec.h"
#include "codec_check.h"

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

static const char *const seeds[] = {
    "{\"t\":\"hello\",\"v\":1,\"token\":\"emu\",\"role\":\"watch\"}",
    "{\"t\":\"stand\",\"v\":1}",
    "{\"t\":\"sit\",\"v\":1}",
    "{\"t\":\"stop\",\"v\":1}",
    "{\"t\":\"twist\",\"v\":1,\"vx\":0.05,\"vy\":-0.02,\"wz\":0.1}",
    "{\"t\":\"pose\",\"v\":1,\"z\":0.06,\"roll\":0.1,\"pitch\":-0.1,\"yaw\":0.0}",
    "{\"t\":\"twist\",\"v\":1,\"x\":[1,{\"a\":[true,false,null,\"s\\n\\u00e9\"]},-1.5e3],\"vx\":1e-3,\"vy\":0,\"wz\":0}",
};
static const char alphabet[] = "{}[]\",:.-+eE0123456789 \t\n\\/utrfalsn\"vtxzwyroll";

static size_t make_text(char *out, size_t cap)
{
    const char *seed = seeds[below(sizeof seeds / sizeof seeds[0])];
    size_t n = strlen(seed), i;
    unsigned how = below(6);
    if (how == 0) {                                   /* pure noise, bytes of any value */
        n = below((uint32_t)cap);
        for (i = 0; i < n; i++) {
            out[i] = (char)rnd();
        }
        return n;
    }
    if (how == 1) {                                   /* noise of the characters JSON uses */
        n = below(200);
        for (i = 0; i < n; i++) {
            out[i] = alphabet[below(sizeof alphabet - 1)];
        }
        return n;
    }
    memcpy(out, seed, n);
    if (how == 2) {                                   /* cut short */
        return below((uint32_t)n + 1);
    }
    if (how == 3 && n + 600 < cap) {                  /* long: padding, many members, deep nesting */
        unsigned k = below(3);
        size_t pad = below(500);
        if (k == 0) {
            memmove(out + pad, out, n);
            memset(out, ' ', pad);
            return n + pad;
        }
        if (k == 1) {
            memmove(out + 1 + pad, out + 1, n - 1);
            memset(out + 1, '[', pad);                 /* garbage that opens containers and never closes them */
            return n + pad;
        }
        n--;                                          /* drop the closing brace, open a deep member */
        memcpy(out + n, ",\"d\":", 5);
        n += 5;
        for (i = 0; i < pad; i++) {
            out[n++] = below(2) ? '[' : '{';
        }
        return n;
    }
    for (i = 0, how = 1 + below(4); i < how; i++) {   /* a few bytes damaged */
        size_t at = n ? below((uint32_t)n) : 0;
        if (n == 0) {
            break;
        }
        if (below(2)) {
            out[at] = alphabet[below(sizeof alphabet - 1)];
        } else {
            out[at] ^= (char)(1u << below(8));
        }
    }
    return n;
}

static float wild_float(void)
{
    switch (below(8)) {
    case 0: return NAN;
    case 1: return INFINITY;
    case 2: return -INFINITY;
    case 3: return 3.4e38f;
    case 4: return -1.0e-30f;
    case 5: return (float)(int32_t)rnd();
    default: return ((float)rnd() / 4294967296.0f - 0.5f) * 20.0f;
    }
}

int main(void)
{
    enum { ITER = 400000, OUT_ITER = 100000 };
    unsigned taken = 0, refused = 0, written = 0, tight = 0;
    unsigned it;
    char scratch[BRODY_CODEC_MAX_TEXT + 1200];

    for (it = 0; it < ITER; it++) {
        size_t n = make_text(scratch, sizeof scratch);
        char *text = malloc(n ? n : 1);               /* exactly n bytes: a read past it is caught */
        brody_msg_in m;
        brody_codec_hello h;
        brody_codec_error e;
        int rc;
        if (text == NULL) {
            return 1;
        }
        memcpy(text, scratch, n);
        rc = brody_codec_decode(text, n, &m, &h, &e);
        free(text);
        CHECK(rc == e.code);
        CHECK(rc >= 0 && rc < BRODY_CODEC_CODE_COUNT);
        CHECK(strlen(e.field) < BRODY_CODEC_FIELD_MAX);
        CHECK(strlen(h.token) <= BRODY_CODEC_TOKEN_MAX);
        if (rc == 0) {
            taken++;
            CHECK(m.kind >= BRODY_MSG_HELLO && m.kind <= BRODY_MSG_STOP);
            CHECK(m.version == BRODY_PROTOCOL_VERSION);
            CHECK(n <= BRODY_CODEC_MAX_TEXT);
            CHECK(fabsf(m.vx_m_s) <= BRODY_CODEC_MAX_SPEED_M_S && fabsf(m.vy_m_s) <= BRODY_CODEC_MAX_SPEED_M_S);
            CHECK(fabsf(m.wz_rad_s) <= BRODY_CODEC_MAX_TURN_RAD_S);
            CHECK(m.z_m >= 0.0f && m.z_m <= BRODY_CODEC_MAX_Z_M);
            CHECK(fabsf(m.roll_rad) <= BRODY_CODEC_MAX_ANGLE_RAD && fabsf(m.pitch_rad) <= BRODY_CODEC_MAX_ANGLE_RAD);
            CHECK(fabsf(m.yaw_rad) <= BRODY_CODEC_MAX_ANGLE_RAD);
        } else {
            refused++;
            CHECK(m.kind == 0 && m.vx_m_s == 0.0f && m.z_m == 0.0f);
            if (n > BRODY_CODEC_MAX_TEXT) {
                CHECK(rc == BRODY_CODEC_TOO_LONG);
            }
        }
    }

    for (it = 0; it < OUT_ITER; it++) {
        brody_msg_out o;
        char *buf;
        char full[BRODY_CODEC_MAX_OUT];
        size_t cap = it % 3 == 0 ? below(BRODY_CODEC_MAX_OUT + 1) : BRODY_CODEC_MAX_OUT, n, i;
        memset(&o, 0, sizeof o);
        o.kind = (int)below(6);
        o.time_us = ((uint64_t)rnd() << 32) | rnd();
        o.state = (int)below(10) - 2;
        o.moving = (int)rnd();
        o.fault = (int)below(20) - 3;
        o.voltage_v = wild_float();
        o.hottest_c = wild_float();
        o.hottest_servo = (int)rnd();
        for (i = 0; i < BRODY_LEG_COUNT; i++) {
            o.contact[i] = (uint8_t)rnd();
            o.load[i] = (int16_t)rnd();
            o.pressure_kpa[i] = wild_float();
            o.foot_touch[i] = (uint8_t)rnd();
            o.foot_trusted[i] = (uint8_t)rnd();
            o.foot_saturated[i] = (uint8_t)rnd();
        }
        for (i = 0; i < BRODY_BUS_COUNT; i++) {
            o.cycle_us[i] = rnd();
            o.failed_packets[i] = rnd();
        }
        o.overruns = rnd();
        o.sensors = (uint8_t)rnd();
        o.cop_x_mm = wild_float();
        o.cop_y_mm = wild_float();
        o.cop_valid = (int)rnd();
        o.roll_sensed_rad = wild_float();
        o.pitch_sensed_rad = wild_float();
        o.feet_age_us = rnd();
        o.imu_age_us = below(2) ? 0xFFFFFFFFu : rnd();
        o.event = (int)below(20) - 3;
        o.servo = (int)rnd();
        o.bus = (int)below(5) - 2;
        buf = malloc(cap ? cap : 1);                  /* exactly cap bytes */
        if (buf == NULL) {
            return 1;
        }
        n = brody_codec_encode(&o, buf, cap);
        if (n > 0) {
            brody_msg_in m;
            written++;
            CHECK(n < cap && buf[n] == '\0' && strlen(buf) == n);
            CHECK(brody_codec_decode(buf, n, &m, NULL, NULL) == BRODY_CODEC_UNKNOWN_MESSAGE);
            CHECK(n <= BRODY_CODEC_MAX_TEXT + 1200);
            n = brody_codec_encode(&o, full, sizeof full);
            CHECK(n > 0 && memcmp(full, buf, n) == 0);   /* the same text whatever the room (there is enough) */
        } else {
            tight++;
            CHECK(cap == 0 || buf[0] == '\0');
        }
        free(buf);
        /* the longest text the body writes fits the buffer that the header promises */
        n = brody_codec_encode(&o, full, sizeof full);
        CHECK(n > 0 || o.kind < BRODY_MSG_STATE || o.kind > BRODY_MSG_EVENT);
    }

    CHECK(taken > 1000 && refused > 1000 && written > 1000 && tight > 100);   /* the fuzz reached all sides */
    if (failures) {
        printf("body_codec_fuzz: %d failures\n", failures);
        return 1;
    }
    printf("body_codec_fuzz: PASS (%u texts taken, %u refused, %u messages written, %u too small)\n", taken, refused, written, tight);
    return 0;
}
