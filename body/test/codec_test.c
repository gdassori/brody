/* The JSON text of the protocol (codec.c): every message of the server read, every message of the body written,
 * the refusals with their codes, the bounds of the numbers, of the text and of the buffer. The examples of the
 * contract page are checked against the same code by emu/tests/test_protocol_doc.py. */
#include <math.h>
#include <stdlib.h>

#include "brody/codec.h"
#include "codec_check.h"

static int dec(const char *text, brody_msg_in *m, brody_codec_hello *h, brody_codec_error *e)
{
    return brody_codec_decode(text, strlen(text), m, h, e);
}

static void refused(const char *text, int code, const char *field)
{
    brody_msg_in m;
    brody_codec_error e;
    int rc = dec(text, &m, NULL, &e);
    if (rc != code || strcmp(e.field, field) != 0 || e.code != rc) {
        printf("%s:%d: %s -> %s/%s, wanted %s/%s\n", __FILE__, __LINE__, text, brody_codec_code_name(rc), e.field,
               brody_codec_code_name(code), field);
        failures++;
    }
    EQ(m.kind, 0);
}

static int near(float a, float b)
{
    return fabsf(a - b) <= 1e-6f * (1.0f + fabsf(b));
}

static void test_in(void)
{
    brody_msg_in m;
    brody_codec_hello h;
    brody_codec_error e;

    EQ(dec("{\"t\":\"hello\",\"v\":1,\"token\":\"emu\",\"role\":\"watch\"}", &m, &h, &e), 0);
    EQ(m.kind, BRODY_MSG_HELLO);
    EQ(m.version, 1);
    CHECK(strcmp(h.token, "emu") == 0);
    EQ(h.watch, 1);
    EQ(dec("{\"v\":1,\"t\":\"hello\"}", &m, &h, &e), 0);
    CHECK(h.token[0] == '\0' && h.watch == 0);
    EQ(dec("{\"t\":\"hello\",\"v\":1,\"role\":\"command\"}", &m, &h, &e), 0);
    EQ(h.watch, 0);

    EQ(dec("{\"t\":\"stand\",\"v\":1}", &m, NULL, NULL), 0);
    EQ(m.kind, BRODY_MSG_STAND);
    EQ(dec(" \t\r\n{ \"t\" : \"sit\" , \"v\" : 1 } \n", &m, NULL, NULL), 0);
    EQ(m.kind, BRODY_MSG_SIT);
    EQ(dec("{\"t\":\"stop\",\"v\":1}", &m, NULL, NULL), 0);
    EQ(m.kind, BRODY_MSG_STOP);

    EQ(dec("{\"t\":\"twist\",\"v\":1,\"vx\":0.05,\"vy\":-0.02,\"wz\":0.1}", &m, NULL, NULL), 0);
    EQ(m.kind, BRODY_MSG_TWIST);
    CHECK(m.vx_m_s == 0.05f && m.vy_m_s == -0.02f && m.wz_rad_s == 0.1f);   /* the nearest single, as the compiler reads it */
    EQ(dec("{\"t\":\"twist\",\"v\":1,\"vx\":5e-2,\"vy\":-2E-2,\"wz\":1e0}", &m, NULL, NULL), 0);
    CHECK(near(m.vx_m_s, 0.05f) && near(m.vy_m_s, -0.02f) && m.wz_rad_s == 1.0f);
    EQ(dec("{\"t\":\"twist\",\"v\":1,\"vx\":-0,\"vy\":0.00000000000000000000001,\"wz\":1e-999}", &m, NULL, NULL), 0);
    CHECK(m.vx_m_s == 0.0f && m.wz_rad_s == 0.0f && m.vy_m_s < 1e-20f);
    EQ(dec("{\"t\":\"twist\",\"v\":1,\"vx\":1.0000000000000000000000000000,\"vy\":1,\"wz\":3}", &m, NULL, NULL), 0);
    CHECK(m.vx_m_s == 1.0f && m.wz_rad_s == 3.0f);   /* the ends of the ranges are inside */
    EQ(dec("{\"t\":\"twist\",\"v\":1,\"vx\":0.0000000000000000000000000000000000001e36,\"vy\":0,\"wz\":0}", &m, NULL, NULL), 0);
    CHECK(near(m.vx_m_s, 0.1f));

    EQ(dec("{\"t\":\"pose\",\"v\":1,\"z\":0.06,\"roll\":0.1,\"pitch\":-0.1,\"yaw\":1}", &m, NULL, NULL), 0);
    EQ(m.kind, BRODY_MSG_POSE);
    CHECK(m.z_m == 0.06f && m.roll_rad == 0.1f && m.pitch_rad == -0.1f && m.yaw_rad == 1.0f);

    /* what is not listed is read past, and may be any value up to the depth */
    EQ(dec("{\"x\":[1,{\"a\":[true,false,null,\"s\\n\"]},-1.5e3],\"t\":\"stand\",\"v\":1,\"vx\":\"a\"}", &m, NULL, NULL), 0);
    EQ(m.kind, BRODY_MSG_STAND);
    EQ(dec("{\"t\":\"s\\u0074and\",\"v\":1}", &m, NULL, NULL), 0);   /* an escape is the character */
    EQ(m.kind, BRODY_MSG_STAND);
    EQ(dec("{\"t\":\"stand\",\"v\":1.0}", &m, NULL, NULL), 0);
    EQ(dec("{\"t\":\"stand\",\"v\":1e0}", &m, NULL, NULL), 0);
}

static void test_refused(void)
{
    char big[BRODY_CODEC_MAX_TEXT + 64], deep[200];
    brody_msg_in m;
    int i;

    refused("", BRODY_CODEC_BAD_JSON, "");
    refused("   ", BRODY_CODEC_BAD_JSON, "");
    refused("[]", BRODY_CODEC_BAD_JSON, "");
    refused("{", BRODY_CODEC_BAD_JSON, "");
    refused("{}", BRODY_CODEC_MISSING_FIELD, "t");
    refused("{\"t\":\"stand\"}", BRODY_CODEC_MISSING_FIELD, "v");
    refused("{\"v\":1}", BRODY_CODEC_MISSING_FIELD, "t");
    refused("{\"t\":\"stand\",\"v\":1}x", BRODY_CODEC_BAD_JSON, "");
    refused("{\"t\":\"stand\",\"v\":1}{}", BRODY_CODEC_BAD_JSON, "");
    refused("{\"t\":\"stand\",\"v\":1,}", BRODY_CODEC_BAD_JSON, "");
    refused("{\"t\":\"stand\" \"v\":1}", BRODY_CODEC_BAD_JSON, "");
    refused("{\"t\":\"stand\",\"v\":1,\"t\":\"sit\"}", BRODY_CODEC_BAD_JSON, "t");
    refused("{\"t\":\"stand\",\"v\":1,\"v\":1}", BRODY_CODEC_BAD_JSON, "v");
    refused("{'t':'stand','v':1}", BRODY_CODEC_BAD_JSON, "");
    refused("{\"t\":\"sta\nnd\",\"v\":1}", BRODY_CODEC_BAD_JSON, "");
    refused("{\"t\":\"stand\\x\",\"v\":1}", BRODY_CODEC_BAD_JSON, "");
    refused("{\"t\":\"stand\\u12\",\"v\":1}", BRODY_CODEC_BAD_JSON, "");
    refused("{\"t\":\"stand", BRODY_CODEC_BAD_JSON, "");
    refused("{\"t\":\"stand\",\"v\":01}", BRODY_CODEC_BAD_JSON, "");
    refused("{\"t\":\"stand\",\"v\":1.}", BRODY_CODEC_BAD_JSON, "");
    refused("{\"t\":\"stand\",\"v\":1e}", BRODY_CODEC_BAD_JSON, "");
    refused("{\"t\":\"stand\",\"v\":+1}", BRODY_CODEC_BAD_JSON, "");
    refused("{\"t\":\"stand\",\"v\":NaN}", BRODY_CODEC_BAD_JSON, "");
    refused("{\"t\":\"stand\",\"v\":1,\"x\":Infinity}", BRODY_CODEC_BAD_JSON, "");
    refused("{\"t\":\"stand\",\"v\":1,\"x\":tru}", BRODY_CODEC_BAD_JSON, "");

    refused("{\"t\":\"stand\",\"v\":2}", BRODY_CODEC_UNKNOWN_VERSION, "v");
    refused("{\"t\":\"stand\",\"v\":0}", BRODY_CODEC_UNKNOWN_VERSION, "v");
    refused("{\"t\":\"dance\",\"v\":2}", BRODY_CODEC_UNKNOWN_VERSION, "v");
    refused("{\"t\":\"stand\",\"v\":1.5}", BRODY_CODEC_BAD_VALUE, "v");
    refused("{\"t\":\"stand\",\"v\":\"1\"}", BRODY_CODEC_BAD_VALUE, "v");
    refused("{\"t\":\"stand\",\"v\":1e999}", BRODY_CODEC_BAD_VALUE, "v");
    refused("{\"t\":7,\"v\":1}", BRODY_CODEC_BAD_VALUE, "t");
    refused("{\"t\":\"dance\",\"v\":1}", BRODY_CODEC_UNKNOWN_MESSAGE, "t");
    refused("{\"t\":\"state\",\"v\":1}", BRODY_CODEC_UNKNOWN_MESSAGE, "t");   /* a message of the body */
    refused("{\"t\":\"\",\"v\":1}", BRODY_CODEC_UNKNOWN_MESSAGE, "t");
    refused("{\"t\":\"standing up long name here\",\"v\":1}", BRODY_CODEC_BAD_VALUE, "t");
    refused("{\"t\":\"Stand\",\"v\":1}", BRODY_CODEC_UNKNOWN_MESSAGE, "t");

    refused("{\"t\":\"twist\",\"v\":1,\"vx\":0.05,\"vy\":0}", BRODY_CODEC_MISSING_FIELD, "wz");
    refused("{\"t\":\"twist\",\"v\":1}", BRODY_CODEC_MISSING_FIELD, "vx");
    refused("{\"t\":\"twist\",\"v\":1,\"vx\":\"fast\",\"vy\":0,\"wz\":0}", BRODY_CODEC_BAD_VALUE, "vx");
    refused("{\"t\":\"twist\",\"v\":1,\"vx\":null,\"vy\":0,\"wz\":0}", BRODY_CODEC_BAD_VALUE, "vx");
    refused("{\"t\":\"twist\",\"v\":1,\"vx\":[0],\"vy\":0,\"wz\":0}", BRODY_CODEC_BAD_VALUE, "vx");
    refused("{\"t\":\"twist\",\"v\":1,\"vx\":1.0001,\"vy\":0,\"wz\":0}", BRODY_CODEC_OUT_OF_RANGE, "vx");
    refused("{\"t\":\"twist\",\"v\":1,\"vx\":-1.0001,\"vy\":0,\"wz\":0}", BRODY_CODEC_OUT_OF_RANGE, "vx");
    refused("{\"t\":\"twist\",\"v\":1,\"vx\":0,\"vy\":9,\"wz\":0}", BRODY_CODEC_OUT_OF_RANGE, "vy");
    refused("{\"t\":\"twist\",\"v\":1,\"vx\":0,\"vy\":0,\"wz\":3.01}", BRODY_CODEC_OUT_OF_RANGE, "wz");
    refused("{\"t\":\"twist\",\"v\":1,\"vx\":1e999,\"vy\":0,\"wz\":0}", BRODY_CODEC_OUT_OF_RANGE, "vx");
    refused("{\"t\":\"twist\",\"v\":1,\"vx\":-1e999,\"vy\":0,\"wz\":0}", BRODY_CODEC_OUT_OF_RANGE, "vx");
    refused("{\"t\":\"twist\",\"v\":1,\"vx\":1e38,\"vy\":0,\"wz\":0}", BRODY_CODEC_OUT_OF_RANGE, "vx");
    refused("{\"t\":\"pose\",\"v\":1,\"z\":0.31,\"roll\":0,\"pitch\":0,\"yaw\":0}", BRODY_CODEC_OUT_OF_RANGE, "z");
    refused("{\"t\":\"pose\",\"v\":1,\"z\":-0.01,\"roll\":0,\"pitch\":0,\"yaw\":0}", BRODY_CODEC_OUT_OF_RANGE, "z");
    refused("{\"t\":\"pose\",\"v\":1,\"z\":0.06,\"roll\":1.1,\"pitch\":0,\"yaw\":0}", BRODY_CODEC_OUT_OF_RANGE, "roll");
    refused("{\"t\":\"pose\",\"v\":1,\"z\":0.06,\"roll\":0,\"pitch\":-1.1,\"yaw\":0}", BRODY_CODEC_OUT_OF_RANGE, "pitch");
    refused("{\"t\":\"pose\",\"v\":1,\"z\":0.06,\"roll\":0,\"pitch\":0,\"yaw\":4}", BRODY_CODEC_OUT_OF_RANGE, "yaw");
    refused("{\"t\":\"pose\",\"v\":1,\"z\":0.06,\"roll\":0,\"pitch\":0}", BRODY_CODEC_MISSING_FIELD, "yaw");
    refused("{\"t\":\"hello\",\"v\":1,\"role\":\"boss\"}", BRODY_CODEC_BAD_VALUE, "role");
    refused("{\"t\":\"hello\",\"v\":1,\"role\":3}", BRODY_CODEC_BAD_VALUE, "role");
    refused("{\"t\":\"hello\",\"v\":1,\"token\":3}", BRODY_CODEC_BAD_VALUE, "token");

    /* the length of the text: 1024 bytes are taken, 1025 are not, whatever they hold */
    memset(big, ' ', sizeof big);
    memcpy(big, "{\"t\":\"stand\",\"v\":1}", 19);
    EQ(brody_codec_decode(big, BRODY_CODEC_MAX_TEXT, &m, NULL, NULL), 0);
    EQ(brody_codec_decode(big, BRODY_CODEC_MAX_TEXT + 1, &m, NULL, NULL), BRODY_CODEC_TOO_LONG);
    EQ(brody_codec_decode(big, sizeof big, &m, NULL, NULL), BRODY_CODEC_TOO_LONG);
    EQ(brody_codec_decode(NULL, 0, &m, NULL, NULL), BRODY_CODEC_BAD_JSON);

    /* the token: 64 characters are taken, 65 are not; an escape that is not plain ASCII is a '?' */
    {
        char t[200] = { 0 };
        brody_codec_hello h;
        strcpy(t, "{\"t\":\"hello\",\"v\":1,\"token\":\"");
        memset(t + strlen(t), 'a', 64);
        strcpy(t + strlen(t), "\"}");
        EQ(dec(t, &m, &h, NULL), 0);
        EQ(strlen(h.token), 64);
        strcpy(t, "{\"t\":\"hello\",\"v\":1,\"token\":\"");
        memset(t + strlen(t), 'a', 65);
        strcpy(t + strlen(t), "\"}");
        EQ(dec(t, &m, &h, NULL), BRODY_CODEC_BAD_VALUE);
        EQ(dec("{\"t\":\"hello\",\"v\":1,\"token\":\"a\\u0000b\\u00e9\"}", &m, &h, NULL), 0);
        CHECK(strcmp(h.token, "a?b?") == 0);
    }

    /* the depth of what is read past: 8 levels in all (the message is the first) are taken, 9 are not */
    strcpy(deep, "{\"t\":\"stand\",\"v\":1,\"x\":");
    for (i = 0; i < 6; i++) {
        strcat(deep, "[");
    }
    strcat(deep, "[]");
    for (i = 0; i < 6; i++) {
        strcat(deep, "]");
    }
    strcat(deep, "}");
    EQ(dec(deep, &m, NULL, NULL), 0);
    strcpy(deep, "{\"t\":\"stand\",\"v\":1,\"x\":");
    for (i = 0; i < 7; i++) {
        strcat(deep, "[");
    }
    strcat(deep, "[]");
    for (i = 0; i < 7; i++) {
        strcat(deep, "]");
    }
    strcat(deep, "}");
    EQ(dec(deep, &m, NULL, NULL), BRODY_CODEC_TOO_DEEP);
    strcpy(deep, "{\"t\":\"stand\",\"v\":1,\"x\":{\"a\":{\"b\":{\"c\":{\"d\":{\"e\":{\"f\":{\"g\":{}}}}}}}}}");
    EQ(dec(deep, &m, NULL, NULL), BRODY_CODEC_TOO_DEEP);
    memset(deep, '[', 150);
    EQ(brody_codec_decode(deep, 150, &m, NULL, NULL), BRODY_CODEC_BAD_JSON);   /* not an object at all */

    /* the error names the field, and a null error pointer is allowed */
    EQ(dec("{\"t\":\"dance\",\"v\":1}", &m, NULL, NULL), BRODY_CODEC_UNKNOWN_MESSAGE);
}

/* The messages of the body, as text; checked here as text, and as JSON by the examples of the contract. */
static void test_out(void)
{
    brody_msg_out o;
    char buf[BRODY_CODEC_MAX_OUT];
    size_t n;
    int i;

    memset(&o, 0, sizeof o);
    o.kind = BRODY_MSG_STATE;
    o.time_us = 3200000;
    o.state = BRODY_STATE_STANDING;
    n = brody_codec_encode(&o, buf, sizeof buf);
    CHECK(strcmp(buf, "{\"t\":\"state\",\"v\":1,\"time_us\":3200000,\"state\":\"standing\",\"moving\":false,\"fault\":null}") == 0);
    EQ(n, strlen(buf));
    o.state = BRODY_STATE_SITTING_DOWN;
    o.moving = 1;
    o.fault = BRODY_REPORT_BUS_FAULT;
    o.time_us = UINT64_MAX;
    n = brody_codec_encode(&o, buf, sizeof buf);
    CHECK(strcmp(buf, "{\"t\":\"state\",\"v\":1,\"time_us\":18446744073709551615,\"state\":\"sitting down\",\"moving\":true,\"fault\":\"bus_fault\"}") == 0);
    EQ(n, strlen(buf));

    memset(&o, 0, sizeof o);
    o.kind = BRODY_MSG_EVENT;
    o.time_us = 9100000;
    o.event = BRODY_REPORT_SERVO_FAULT;
    o.servo = 42;
    o.bus = 0;
    o.state = BRODY_STATE_SITTING_DOWN;
    n = brody_codec_encode(&o, buf, sizeof buf);
    CHECK(strcmp(buf, "{\"t\":\"event\",\"v\":1,\"time_us\":9100000,\"event\":\"servo_fault\",\"servo\":42,\"bus\":0,\"state\":\"sitting down\"}") == 0);
    o.servo = 0;
    o.bus = -1;
    o.event = BRODY_REPORT_LINK_LOST;
    n = brody_codec_encode(&o, buf, sizeof buf);
    CHECK(strstr(buf, "\"servo\":null,\"bus\":null") != NULL);
    EQ(n, strlen(buf));
    for (i = BRODY_REPORT_NONE; i <= BRODY_REPORT_LEVEL_LIMIT; i++) {   /* every report has its name */
        o.event = i;
        CHECK(brody_codec_encode(&o, buf, sizeof buf) > 0);
    }
    for (i = BRODY_STATE_REST; i <= BRODY_STATE_FAULT; i++) {
        o.state = i;
        CHECK(brody_codec_encode(&o, buf, sizeof buf) > 0);
    }

    memset(&o, 0, sizeof o);
    o.kind = BRODY_MSG_TELEMETRY;
    o.time_us = 3300000;
    o.state = BRODY_STATE_STANDING;
    o.voltage_v = 12.02f;
    o.hottest_c = 31.0f;
    o.hottest_servo = 22;
    for (i = 0; i < BRODY_LEG_COUNT; i++) {
        o.contact[i] = 1;
        o.load[i] = (int16_t)(100 + i);
        o.pressure_kpa[i] = 3.0f + 0.1f * (float)i;
        o.foot_touch[i] = 1;
        o.foot_trusted[i] = 1;
    }
    o.load[7] = -250;
    o.cycle_us[0] = 6600;
    o.cycle_us[1] = 6610;
    o.sensors = 3;
    o.cop_x_mm = 0.4f;
    o.cop_y_mm = -0.2f;
    o.cop_valid = 1;
    o.roll_sensed_rad = 0.0021f;
    o.pitch_sensed_rad = -0.0013f;
    o.feet_age_us = 12000;
    o.imu_age_us = 0xFFFFFFFFu;
    n = brody_codec_encode(&o, buf, sizeof buf);
    CHECK(n > 400 && n < BRODY_CODEC_MAX_OUT);
    EQ(n, strlen(buf));
    CHECK(strstr(buf, "\"voltage_v\":12.02,\"hottest_c\":31.0,\"hottest_servo\":22,\"contact\":[1,1,1,1,1,1,1,1],\"load\":[100,101,102,103,104,105,106,-250]") != NULL);
    CHECK(strstr(buf, "\"pressure_kpa\":[3.000,3.100,3.200,3.300,3.400,3.500,3.600,3.700]") != NULL);
    CHECK(strstr(buf, "\"cop_mm\":[0.40,-0.20],\"roll_sensed_rad\":0.00210,\"pitch_sensed_rad\":-0.00130,\"feet_age_us\":12000,\"imu_age_us\":null}") != NULL);
    {   /* every one of what it writes is a well-formed JSON object with its name and version: the decoder says so */
        brody_msg_in m;
        EQ(brody_codec_decode(buf, n, &m, NULL, NULL), BRODY_CODEC_UNKNOWN_MESSAGE);
    }
    o.cop_valid = 0;
    brody_codec_encode(&o, buf, sizeof buf);
    CHECK(strstr(buf, "\"cop_mm\":null") != NULL);

    /* numbers that JSON cannot say are null; a rounding that carries; a small negative value has no sign */
    o.voltage_v = NAN;
    o.hottest_c = INFINITY;
    o.pressure_kpa[0] = 0.9996f;
    o.pressure_kpa[1] = -0.0001f;
    o.pressure_kpa[2] = 2.0e9f;
    o.pressure_kpa[3] = -7.25f;
    brody_codec_encode(&o, buf, sizeof buf);
    CHECK(strstr(buf, "\"voltage_v\":null,\"hottest_c\":null") != NULL);
    CHECK(strstr(buf, "\"pressure_kpa\":[1.000,0.000,null,-7.250,") != NULL);

    o.kind = 0;
    EQ(brody_codec_encode(&o, buf, sizeof buf), 0);
    o.kind = 77;
    EQ(brody_codec_encode(&o, buf, sizeof buf), 0);
    EQ(brody_codec_encode(NULL, buf, sizeof buf), 0);
    EQ(brody_codec_encode(&o, NULL, 10), 0);
    EQ(brody_codec_encode(&o, buf, 0), 0);
}

/* A buffer that is too small is never written past, and what fits to the byte is taken. */
static void test_buffer(void)
{
    brody_msg_out o;
    char full[BRODY_CODEC_MAX_OUT], tight[BRODY_CODEC_MAX_OUT + 16];
    size_t n, cap;

    memset(&o, 0, sizeof o);
    o.kind = BRODY_MSG_TELEMETRY;
    o.state = BRODY_STATE_WALKING;
    o.pressure_kpa[0] = 1.5f;
    n = brody_codec_encode(&o, full, sizeof full);
    CHECK(n > 0);
    for (cap = 0; cap <= n + 1; cap++) {
        size_t r;
        memset(tight, 0x5A, sizeof tight);
        r = brody_codec_encode(&o, tight, cap);
        if (cap < n + 1) {
            EQ(r, 0);
            if (cap > 0) {
                EQ(tight[0], 0);
            }
        } else {
            EQ(r, n);
            CHECK(memcmp(tight, full, n + 1) == 0);
        }
        CHECK((unsigned char)tight[cap] == 0x5A);   /* nothing beyond cap was touched */
    }
    for (cap = 0; cap < 60; cap++) {
        size_t r;
        memset(tight, 0x5A, sizeof tight);
        r = brody_codec_encode_error(BRODY_CODEC_BAD_VALUE, "vx", tight, cap);
        CHECK(r == 0 || r < cap);
        CHECK((unsigned char)tight[cap] == 0x5A);
        r = brody_codec_encode_hello(1, "emu", UINT64_MAX, tight, cap);
        CHECK(r == 0 || r < cap);
        CHECK((unsigned char)tight[cap] == 0x5A);
    }
}

static void test_aux(void)
{
    char buf[256];
    size_t n = brody_codec_encode_error(BRODY_CODEC_OUT_OF_RANGE, "vx", buf, sizeof buf);
    CHECK(strcmp(buf, "{\"t\":\"error\",\"v\":1,\"code\":\"out_of_range\",\"field\":\"vx\"}") == 0);
    EQ(n, strlen(buf));
    brody_codec_encode_error(BRODY_CODEC_BAD_JSON, NULL, buf, sizeof buf);
    CHECK(strcmp(buf, "{\"t\":\"error\",\"v\":1,\"code\":\"bad_json\"}") == 0);
    brody_codec_encode_error(BRODY_CODEC_NOT_COMMANDER, "a\"b\\c", buf, sizeof buf);   /* a field is never quoted raw */
    CHECK(strstr(buf, "\"field\":\"a_b_c\"") != NULL);
    brody_codec_encode_error(99, "", buf, sizeof buf);
    CHECK(strstr(buf, "\"code\":\"unknown\"") != NULL);
    brody_codec_encode_hello(0, "emu", 12345, buf, sizeof buf);
    CHECK(strcmp(buf, "{\"t\":\"hello\",\"v\":1,\"time_us\":12345,\"role\":\"command\",\"body\":\"emu\"}") == 0);
    brody_codec_encode_hello(1, "a\"b", 0, buf, sizeof buf);
    CHECK(strcmp(buf, "{\"t\":\"hello\",\"v\":1,\"time_us\":0,\"role\":\"watch\",\"body\":\"a_b\"}") == 0);
    CHECK(strcmp(brody_codec_code_name(BRODY_CODEC_QUEUE_FULL), "queue_full") == 0);
    CHECK(strcmp(brody_codec_code_name(-1), "unknown") == 0);
    CHECK(strcmp(brody_codec_code_name(BRODY_CODEC_CODE_COUNT), "unknown") == 0);
}

/* A message in, as the text a client would write: decode(write(m)) is m, for a spread of values. */
static void write_in(const brody_msg_in *m, char *out, size_t cap)
{
    switch (m->kind) {
    case BRODY_MSG_HELLO: snprintf(out, cap, "{\"t\":\"hello\",\"v\":1}"); break;
    case BRODY_MSG_STAND: snprintf(out, cap, "{\"t\":\"stand\",\"v\":1}"); break;
    case BRODY_MSG_SIT: snprintf(out, cap, "{\"t\":\"sit\",\"v\":1}"); break;
    case BRODY_MSG_STOP: snprintf(out, cap, "{\"t\":\"stop\",\"v\":1}"); break;
    case BRODY_MSG_TWIST:
        snprintf(out, cap, "{\"t\":\"twist\",\"v\":1,\"vx\":%.9g,\"vy\":%.9g,\"wz\":%.9g}", (double)m->vx_m_s, (double)m->vy_m_s,
                 (double)m->wz_rad_s);
        break;
    default:
        snprintf(out, cap, "{\"t\":\"pose\",\"v\":1,\"z\":%.9g,\"roll\":%.9g,\"pitch\":%.9g,\"yaw\":%.9g}", (double)m->z_m,
                 (double)m->roll_rad, (double)m->pitch_rad, (double)m->yaw_rad);
        break;
    }
}

static void test_roundtrip(void)
{
    int kind, i;
    uint32_t r = 12345u;
    for (kind = BRODY_MSG_HELLO; kind <= BRODY_MSG_STOP; kind++) {
        for (i = 0; i < 2000; i++) {
            brody_msg_in a, b;
            char text[200];
            float u[7];
            int j;
            for (j = 0; j < 7; j++) {
                r = r * 1664525u + 1013904223u;
                u[j] = (float)(r >> 8) / 16777216.0f * 2.0f - 1.0f;
            }
            memset(&a, 0, sizeof a);
            a.kind = kind;
            a.version = 1;
            if (kind == BRODY_MSG_TWIST) {
                a.vx_m_s = u[0] * (i % 7 == 0 ? 1.0f : 0.05f);
                a.vy_m_s = u[1] * 0.05f;
                a.wz_rad_s = u[2] * (i % 5 == 0 ? 3.0f : 0.3f) * (i % 11 == 0 ? 1e-6f : 1.0f);
            } else if (kind == BRODY_MSG_POSE) {
                a.z_m = fabsf(u[3]) * 0.3f;
                a.roll_rad = u[4];
                a.pitch_rad = u[5] * 0.1f;
                a.yaw_rad = u[6] * (i % 13 == 0 ? 1e-9f : 1.0f);
            }
            write_in(&a, text, sizeof text);
            EQ(dec(text, &b, NULL, NULL), 0);
            /* the text has nine significant digits, enough for a single to come back; ours reads them to a unit in the last place or two */
            CHECK(b.kind == a.kind && b.version == a.version);
            CHECK(fabsf(b.vx_m_s - a.vx_m_s) <= 2e-7f * fabsf(a.vx_m_s));
            CHECK(fabsf(b.vy_m_s - a.vy_m_s) <= 2e-7f * fabsf(a.vy_m_s));
            CHECK(fabsf(b.wz_rad_s - a.wz_rad_s) <= 2e-7f * fabsf(a.wz_rad_s));
            CHECK(fabsf(b.z_m - a.z_m) <= 2e-7f * fabsf(a.z_m));
            CHECK(fabsf(b.roll_rad - a.roll_rad) <= 2e-7f * fabsf(a.roll_rad));
            CHECK(fabsf(b.pitch_rad - a.pitch_rad) <= 2e-7f * fabsf(a.pitch_rad));
            CHECK(fabsf(b.yaw_rad - a.yaw_rad) <= 2e-7f * fabsf(a.yaw_rad));
        }
    }
}

int main(void)
{
    test_in();
    test_refused();
    test_out();
    test_buffer();
    test_aux();
    test_roundtrip();
    if (failures) {
        printf("body_codec: %d failures\n", failures);
        return 1;
    }
    printf("body_codec: PASS\n");
    return 0;
}
