/* The session layer alone, on a scripted transport and link: every rule of "Opening the session" of the contract and every
 * error the layer raises, the fifth client, a slow client, a client that leaves while it commands, two hello in a row. */
#include "session_check.h"

static int failures;

#define CHECK(cond)                                                                                  \
    do {                                                                                             \
        if (!(cond)) {                                                                               \
            printf("%s:%d: check failed: %s\n", __FILE__, __LINE__, #cond);                          \
            failures++;                                                                              \
        }                                                                                            \
    } while (0)

#define EQ(a, b) CHECK((long long)(a) == (long long)(b))

#define HELLO "{\"t\":\"hello\",\"v\":1,\"token\":\"emu\"}"
#define HELLO_WATCH "{\"t\":\"hello\",\"v\":1,\"token\":\"emu\",\"role\":\"watch\"}"
#define STAND "{\"t\":\"stand\",\"v\":1}"
#define STOP "{\"t\":\"stop\",\"v\":1}"
#define TWIST "{\"t\":\"twist\",\"v\":1,\"vx\":0.05,\"vy\":0,\"wz\":0}"

static fake F;
static brody_session S;

static void setup(void)
{
    brody_session_ops o;
    memset(&F, 0, sizeof F);
    o = fake_ops(&F);
    EQ(brody_session_init(&S, &o, "emu", "emu"), 0);
}

static void say(int c, const char *text)
{
    brody_session_text(&S, c, text, strlen(text));
}

static const char *last(int c)
{
    return F.c[c].count == 0 ? "" : F.c[c].text[(F.c[c].count - 1) % LOG_N];
}

static int has(int c, const char *part)
{
    return strstr(last(c), part) != NULL;
}

static brody_msg_out out(int kind)
{
    brody_msg_out o;
    memset(&o, 0, sizeof o);
    o.kind = kind;
    o.time_us = 12345;
    o.state = BRODY_STATE_STANDING;
    o.bus = -1;
    return o;
}

static void test_first_message_is_hello(void)
{
    int c;
    setup();
    c = brody_session_connect(&S);
    EQ(c, 0);
    EQ(F.c[0].count, 0);                       /* the body sends nothing yet */
    say(c, STAND);
    CHECK(has(c, "\"no_session\""));
    say(c, STOP);                              /* a stop too */
    CHECK(has(c, "\"no_session\""));
    EQ(F.pushed, 0);
    say(c, TWIST);
    CHECK(has(c, "\"no_session\""));
    EQ(F.pushed, 0);
    say(c, HELLO);
    CHECK(has(c, "\"t\":\"hello\"") && has(c, "\"role\":\"command\"") && has(c, "\"body\":\"emu\""));
    CHECK(has(c, "\"time_us\":0"));
    EQ(F.pushed, 1);                           /* the commander's hello opens the session of the body */
    EQ(F.last_push.kind, BRODY_MSG_HELLO);
    say(c, STAND);
    EQ(F.pushed, 2);
    EQ(F.last_push.kind, BRODY_MSG_STAND);
}

static void test_token(void)
{
    int c;
    setup();
    c = brody_session_connect(&S);
    say(c, "{\"t\":\"hello\",\"v\":1,\"token\":\"nope\"}");
    CHECK(has(c, "\"bad_token\"") && has(c, "token"));
    EQ(brody_session_client_state(&S, c), BRODY_CLIENT_NEW);   /* the connection stays open, but is not a client */
    EQ(brody_session_commander(&S), -1);
    EQ(F.pushed, 0);
    say(c, "{\"t\":\"hello\",\"v\":1,\"token\":\"emuu\"}");     /* longer */
    CHECK(has(c, "\"bad_token\""));
    say(c, "{\"t\":\"hello\",\"v\":1,\"token\":\"em\"}");       /* shorter */
    CHECK(has(c, "\"bad_token\""));
    say(c, "{\"t\":\"hello\",\"v\":1,\"token\":\"\"}");
    CHECK(has(c, "\"bad_token\""));
    say(c, "{\"t\":\"hello\",\"v\":1}");                        /* none */
    CHECK(!has(c, "\"t\":\"hello\""));                          /* an error of the codec or bad_token, never a hello */
    say(c, STAND);
    CHECK(has(c, "\"no_session\""));
    EQ(F.pushed, 0);
    say(c, HELLO);
    CHECK(has(c, "\"t\":\"hello\""));
    EQ(brody_session_commander(&S), c);
    /* a bad token after a good hello does not undo it */
    say(c, "{\"t\":\"hello\",\"v\":1,\"token\":\"x\"}");
    CHECK(has(c, "\"bad_token\""));
    EQ(brody_session_client_state(&S, c), BRODY_CLIENT_ACTIVE);
    EQ(brody_session_commander(&S), c);
    /* the longest token the contract allows */
    {
        brody_session_ops o = fake_ops(&F);
        char tok[BRODY_CODEC_TOKEN_MAX + 2], text[200];
        memset(tok, 'k', sizeof tok);
        tok[BRODY_CODEC_TOKEN_MAX] = '\0';
        EQ(brody_session_init(&S, &o, tok, "emu"), 0);
        c = brody_session_connect(&S);
        snprintf(text, sizeof text, "{\"t\":\"hello\",\"v\":1,\"token\":\"%s\"}", tok);
        say(c, text);
        CHECK(has(c, "\"t\":\"hello\""));
        tok[BRODY_CODEC_TOKEN_MAX] = 'k';
        tok[BRODY_CODEC_TOKEN_MAX + 1] = '\0';
        EQ(brody_session_init(&S, &o, tok, "emu"), -1);          /* 65 characters: refused at init */
    }
}

static void test_roles(void)
{
    int a, b, c;
    setup();
    a = brody_session_connect(&S);
    b = brody_session_connect(&S);
    c = brody_session_connect(&S);
    say(a, HELLO);
    CHECK(has(a, "\"role\":\"command\""));
    say(b, HELLO);                              /* asks for command while it is held: not refused, it reads */
    CHECK(has(b, "\"t\":\"hello\"") && has(b, "\"role\":\"watch\""));
    say(c, HELLO_WATCH);
    CHECK(has(c, "\"role\":\"watch\""));
    EQ(brody_session_commander(&S), a);
    EQ(F.pushed, 1);                            /* only the commander's hello went to the body */
    say(b, STAND);
    CHECK(has(b, "\"not_commander\""));
    say(b, STOP);
    CHECK(has(b, "\"not_commander\""));
    say(b, TWIST);
    CHECK(has(b, "\"not_commander\""));
    say(b, "{\"t\":\"pose\",\"v\":1,\"z\":0.1,\"roll\":0,\"pitch\":0,\"yaw\":0}");
    CHECK(has(b, "\"not_commander\""));
    say(b, "{\"t\":\"sit\",\"v\":1}");
    CHECK(has(b, "\"not_commander\""));
    EQ(F.pushed, 1);                            /* never queued: the body does not see it */
    say(b, HELLO);                              /* the keep-alive of a reader does not take the command */
    CHECK(has(b, "\"role\":\"watch\""));
    EQ(brody_session_commander(&S), a);
    EQ(F.pushed, 1);
    say(a, STAND);
    EQ(F.pushed, 2);
    /* the commander's connection closes: the next hello that asks for command is given it, not a reader that stays quiet */
    brody_session_left(&S, a);
    EQ(brody_session_commander(&S), -1);
    say(b, STAND);
    CHECK(has(b, "\"not_commander\""));         /* a reader is not promoted by itself */
    say(c, HELLO_WATCH);
    CHECK(has(c, "\"role\":\"watch\""));
    EQ(brody_session_commander(&S), -1);
    say(b, HELLO);
    CHECK(has(b, "\"role\":\"command\""));
    EQ(brody_session_commander(&S), b);
    EQ(F.pushed, 3);
    say(c, HELLO);                              /* held again */
    CHECK(has(c, "\"role\":\"watch\""));
}

static void test_two_hellos(void)
{
    int a;
    setup();
    a = brody_session_connect(&S);
    F.now = 1000;
    say(a, HELLO);
    CHECK(has(a, "\"time_us\":1000"));
    F.now = 2500000;
    say(a, HELLO);                              /* answered every time, with the clock */
    CHECK(has(a, "\"time_us\":2500000") && has(a, "\"role\":\"command\""));
    EQ(F.c[a].count, 2);
    EQ(F.pushed, 2);                            /* the keep-alive reaches the body */
    EQ(F.pushes_of_kind[BRODY_MSG_HELLO], 2);
    EQ(brody_session_commander(&S), a);
    /* a commander that asks to watch in its second hello keeps the command */
    say(a, HELLO_WATCH);
    CHECK(has(a, "\"role\":\"command\""));
    EQ(brody_session_commander(&S), a);
}

static void test_errors_of_the_layer(void)
{
    int a;
    setup();
    a = brody_session_connect(&S);
    say(a, HELLO);
    F.link_answer = BRODY_LINK_QUEUE_FULL;
    say(a, STAND);
    CHECK(has(a, "\"queue_full\""));
    F.link_answer = BRODY_LINK_NO_SESSION;       /* the session of the body closed after 5 s */
    say(a, TWIST);
    CHECK(has(a, "\"no_session\""));
    F.link_answer = BRODY_LINK_BAD_MESSAGE;
    say(a, STAND);
    CHECK(has(a, "\"bad_value\""));
    F.link_answer = BRODY_LINK_OK;
    F.c[a].count = 0;
    say(a, STAND);
    EQ(F.c[a].count, 0);                         /* taken: no answer */
    /* the codec's own errors reach the client in any state; a binary frame is bad_json */
    say(a, "not json");
    CHECK(has(a, "\"bad_json\""));
    brody_session_binary(&S, a);
    CHECK(has(a, "\"bad_json\""));
    say(a, "{\"t\":\"twist\",\"v\":1,\"vx\":5,\"vy\":0,\"wz\":0}");
    CHECK(has(a, "\"out_of_range\"") && has(a, "vx"));
    say(a, "{\"t\":\"dance\",\"v\":1}");
    CHECK(has(a, "\"unknown_message\""));
    say(a, "{\"t\":\"stand\",\"v\":2}");
    CHECK(has(a, "\"unknown_version\""));
    say(a, "{\"t\":\"twist\",\"v\":1,\"vx\":0}");
    CHECK(has(a, "\"missing_field\""));
    {
        static char big[1100];
        memset(big, ' ', sizeof big);
        brody_session_text(&S, a, big, sizeof big);
        CHECK(has(a, "\"too_long\""));
    }
    EQ(brody_session_client_state(&S, a), BRODY_CLIENT_ACTIVE);   /* errors do not close anyone */
    /* a client that has not said hello gets the codec's errors too, and a binary frame */
    {
        int b = brody_session_connect(&S);
        brody_session_binary(&S, b);
        CHECK(has(b, "\"bad_json\""));
        say(b, "{\"t\":\"stand\",\"v\":9}");
        CHECK(has(b, "\"unknown_version\""));
    }
}

static void test_fifth_client(void)
{
    int c[5], i;
    setup();
    for (i = 0; i < BRODY_SESSION_MAX_CLIENTS; i++) {
        c[i] = brody_session_connect(&S);
        EQ(c[i], i);
    }
    EQ(brody_session_connect(&S), -1);            /* the transport closes it with 1013 */
    EQ(brody_session_connect(&S), -1);
    brody_session_left(&S, 2);                    /* a place is free again, and it is the one that was freed */
    EQ(brody_session_connect(&S), 2);
    EQ(brody_session_connect(&S), -1);
    /* a number that is not a client changes nothing */
    brody_session_left(&S, -1);
    brody_session_left(&S, 9);
    brody_session_text(&S, 9, HELLO, strlen(HELLO));
    brody_session_binary(&S, -3);
    EQ(brody_session_commander(&S), -1);
}

static void test_messages_out(void)
{
    int a, b, c, d;
    brody_msg_out st = out(BRODY_MSG_STATE), tel = out(BRODY_MSG_TELEMETRY), ev = out(BRODY_MSG_EVENT);
    setup();
    a = brody_session_connect(&S);
    b = brody_session_connect(&S);
    c = brody_session_connect(&S);
    d = brody_session_connect(&S);
    say(a, HELLO);
    say(b, HELLO_WATCH);
    say(d, HELLO);
    F.c[a].count = F.c[b].count = F.c[d].count = 0;
    brody_session_out(&S, &st);
    brody_session_out(&S, &tel);
    brody_session_out(&S, &ev);
    EQ(F.c[a].count, 3);                          /* every client that said hello, the commander and the readers */
    EQ(F.c[b].count, 3);
    EQ(F.c[d].count, 3);
    EQ(F.c[c].count, 0);                          /* not the one that has not */
    CHECK(strstr(F.c[a].text[0], "\"t\":\"state\"") != NULL);
    CHECK(strstr(F.c[a].text[1], "\"t\":\"telemetry\"") != NULL);
    CHECK(strstr(F.c[a].text[2], "\"t\":\"event\"") != NULL);
    EQ(strcmp(F.c[a].text[0], F.c[b].text[0]), 0);
    /* a client whose hello was refused gets nothing either */
    say(c, "{\"t\":\"hello\",\"v\":1,\"token\":\"bad\"}");
    F.c[c].count = 0;
    brody_session_out(&S, &st);
    EQ(F.c[c].count, 0);
}

static void test_slow_client(void)
{
    int a, b, i;
    brody_msg_out st = out(BRODY_MSG_STATE), tel = out(BRODY_MSG_TELEMETRY), ev = out(BRODY_MSG_EVENT);
    setup();
    a = brody_session_connect(&S);
    b = brody_session_connect(&S);
    say(a, HELLO);
    say(b, HELLO_WATCH);
    F.c[b].full = 1;                              /* b does not read */
    F.c[a].count = F.c[b].count = 0;
    for (i = 0; i < 100; i++) {
        brody_session_out(&S, &tel);              /* telemetry may be dropped for it */
    }
    EQ(F.c[b].closed, 0);
    EQ(brody_session_client_state(&S, b), BRODY_CLIENT_ACTIVE);
    EQ(F.c[a].count, 100);                        /* the others lose nothing */
    brody_session_out(&S, &st);                   /* a state may not: only that client is closed */
    EQ(F.c[b].closed, 1);
    EQ(F.c[a].closed, 0);
    EQ(brody_session_client_state(&S, b), BRODY_CLIENT_CLOSING);
    EQ(F.c[a].count, 101);                        /* and the state reached a */
    F.c[b].full = 0;
    F.c[b].count = 0;
    brody_session_out(&S, &ev);                   /* it gets nothing while it closes */
    EQ(F.c[b].count, 0);
    EQ(F.c[a].count, 102);
    say(b, HELLO);                                /* and says nothing that counts */
    EQ(F.c[b].count, 0);
    brody_session_binary(&S, b);
    EQ(F.c[b].count, 0);
    brody_session_left(&S, b);
    EQ(brody_session_client_state(&S, b), BRODY_CLIENT_FREE);
    EQ(brody_session_connect(&S), b);
    /* an event, too */
    F.c[a].full = 1;
    brody_session_out(&S, &ev);
    EQ(F.c[a].closed, 1);
    EQ(brody_session_commander(&S), -1);          /* a commander that is closed no longer commands */
}

static void test_slow_reply(void)
{
    int a;
    setup();
    a = brody_session_connect(&S);
    F.c[a].full = 1;                              /* a client that cannot even take its answer is closed too */
    say(a, HELLO);
    EQ(F.c[a].closed, 1);
    EQ(brody_session_commander(&S), -1);
    EQ(F.pushed, 0);                              /* and it did not open the session of the body */
}

static void test_commander_leaves(void)
{
    int a, b;
    brody_msg_out st = out(BRODY_MSG_STATE);
    setup();
    a = brody_session_connect(&S);
    b = brody_session_connect(&S);
    say(a, HELLO);
    say(b, HELLO);
    brody_session_left(&S, a);                    /* it leaves in the middle of a walk */
    EQ(brody_session_commander(&S), -1);
    EQ(brody_session_client_state(&S, a), BRODY_CLIENT_FREE);
    F.c[b].count = 0;
    brody_session_out(&S, &st);
    EQ(F.c[b].count, 1);                          /* the others go on getting the messages */
    EQ(F.c[a].closed, 0);
    a = brody_session_connect(&S);                /* a new connection in the same place starts from nothing */
    EQ(brody_session_client_state(&S, a), BRODY_CLIENT_NEW);
    say(a, STAND);
    CHECK(has(a, "\"no_session\""));
    brody_session_left(&S, a);
    brody_session_left(&S, a);                    /* twice does no harm */
    EQ(brody_session_client_state(&S, a), BRODY_CLIENT_FREE);
}

static void test_init(void)
{
    brody_session_ops o = fake_ops(&F), bad;
    static brody_session s;
    EQ(brody_session_init(&s, &o, "t", NULL), 0);
    bad = o;
    bad.push = NULL;
    EQ(brody_session_init(&s, &bad, "t", "x"), -1);
    EQ(brody_session_init(&s, &o, NULL, "x"), -1);
    EQ(brody_session_init(&s, &o, "t", "a-name-that-is-much-too-long-for-the-hello"), 0);
    EQ(strlen(s.name), BRODY_SESSION_NAME_MAX);
    printf("body_session: sizeof(brody_session) = %zu bytes\n", sizeof(brody_session));
}

int main(void)
{
    test_first_message_is_hello();
    test_token();
    test_roles();
    test_two_hellos();
    test_errors_of_the_layer();
    test_fifth_client();
    test_messages_out();
    test_slow_client();
    test_slow_reply();
    test_commander_leaves();
    test_init();
    printf("body_session: %s\n", failures ? "FAIL" : "PASS");
    return failures ? 1 : 0;
}
