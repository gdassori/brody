#include "brody/body.h"

#include <string.h>

#include "brody/kin.h"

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
    brody_senses_init(&b->senses);
}

int brody_body_push(brody_body *b, const brody_msg_in *msg)
{
    return brody_link_push(&b->link, msg);
}

const brody_legs_status *brody_body_status(const brody_body *b)
{
    return brody_legs_status_get(&b->legs);
}

const brody_senses_status *brody_body_senses(const brody_body *b)
{
    return brody_senses_status_get(&b->senses);
}

/* The senses: what the machine gives, and what the control loop knows of the feet. */
static void run_senses(brody_body *b, uint64_t now)
{
    brody_sense reading;
    brody_senses_in in;
    const brody_legs_status *st = brody_legs_status_get(&b->legs);
    int i;

    if (b->m.sense == NULL) {
        return;
    }
    memset(&reading, 0, sizeof reading);
    b->m.sense(b->m.user, &reading);
    memset(&in, 0, sizeof in);
    in.air_mask = st->air_mask;
    in.stance_expected = st->state == BRODY_STATE_STANDING || st->state == BRODY_STATE_WALKING;
    for (i = 0; i < BRODY_LEG_COUNT; i++) {
        brody_leg_points pts;
        in.contact[i] = st->contact[i];
        if (brody_leg_fk(i, &b->legs.angle[BRODY_JOINTS_PER_LEG * i], &pts) == BRODY_KIN_OK) {
            in.foot_xy_mm[i][0] = pts.foot.x;
            in.foot_xy_mm[i][1] = pts.foot.y;
        }
    }
    brody_senses_run(&b->senses, &reading, now, &in);
    brody_legs_set_senses(&b->legs, brody_senses_status_get(&b->senses), now);
}

uint64_t brody_body_run(brody_body *b)
{
    uint64_t now = b->m.now_us(b->m.user);
    uint64_t next_link, next_legs;

    next_link = brody_link_run(&b->link, now);
    next_legs = brody_legs_run(&b->legs, now);
    run_senses(b, now);
    brody_link_status(&b->link, brody_legs_status_get(&b->legs));
    brody_link_senses(&b->link, brody_senses_status_get(&b->senses));
    return next_link < next_legs ? (next_link > now ? next_link : now) : (next_legs > now ? next_legs : now);
}
