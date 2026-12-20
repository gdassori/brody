#include "brody/body.h"

#include <string.h>

const char *brody_body_version(void)
{
    return "0.0.0";
}

size_t brody_body_size(void)
{
    return sizeof(brody_body);
}

static void to_legs(void *user, const brody_event *ev)
{
    brody_legs_command(&((brody_body *)user)->legs, ev);
}

void brody_body_init(brody_body *b, const brody_machine *m)
{
    memset(b, 0, sizeof *b);
    b->m = *m;
    brody_legs_init(&b->legs, &b->m);
    brody_link_init(&b->link, &b->m, to_legs, b);
}

int brody_body_push(brody_body *b, const brody_msg_in *msg)
{
    return brody_link_push(&b->link, msg);
}

const brody_legs_status *brody_body_status(const brody_body *b)
{
    return brody_legs_status_get(&b->legs);
}

uint64_t brody_body_run(brody_body *b)
{
    uint64_t now = b->m.now_us(b->m.user);
    uint64_t next_link, next_legs;

    next_link = brody_link_run(&b->link, now);
    next_legs = brody_legs_run(&b->legs, now);
    brody_link_status(&b->link, brody_legs_status_get(&b->legs));
    return next_link < next_legs ? (next_link > now ? next_link : now) : (next_legs > now ? next_legs : now);
}
