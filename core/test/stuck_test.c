/* A bus fault with a servo that does not answer and holds its angle (task F5): the leg of the silent joint takes its foot
 * off the floor with the joints that answer, then the body lowers itself on the others. The servos here follow their
 * goals at once (the jumps are checked), except the silent ones, which stay where they were and are not in the mask. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "brody/core.h"
#include "brody/kin.h"
#include "brody/params.h"
#include "brody/posture.h"

#define CHECK(cond, ...)                                    \
    do {                                                    \
        if (!(cond)) {                                      \
            printf("stuck: FAIL (line %d): ", __LINE__);    \
            printf(__VA_ARGS__);                            \
            printf("\n");                                   \
            return 1;                                       \
        }                                                   \
    } while (0)

static const float DT = BRODY_CONTROL_PERIOD_MS / 1000.0f;
#define MARGIN_MIN_MM 20.0
#define CLEAR_MM BRODY_POSTURE_STUCK_FOOT_CLEARANCE_MM

typedef struct {
    brody_core c;
    brody_core_in in;
    brody_core_out out;
    uint32_t stuck;                       /* joints that hold their angle and do not answer */
} rig;

static void rig_step(rig *r)
{
    brody_core_step(&r->c, DT, &r->in, &r->out);
    if (r->out.torque)
        for (int i = 0; i < BRODY_SERVO_COUNT; i++)
            if (!((r->stuck >> i) & 1u))
                r->in.angle_rad[i] = r->out.goal_rad[i];
    r->in.read_mask = BRODY_READ_ALL & ~r->stuck;
    r->in.valid = r->stuck == 0;
}

static int send(rig *r, brody_event_kind k)
{
    brody_event ev;
    memset(&ev, 0, sizeof ev);
    ev.kind = k;
    return (int)brody_core_event(&r->c, &ev);
}

/* The body stands (and walks for `walk` steps if it is positive). */
static int start(rig *r, int walk)
{
    memset(r, 0, sizeof *r);
    brody_core_init(&r->c);
    memcpy(r->in.angle_rad, r->c.goal, sizeof r->in.angle_rad);
    r->in.read_mask = BRODY_READ_ALL;
    r->in.valid = 1;
    rig_step(r);
    CHECK(send(r, BRODY_EV_STAND) == BRODY_EVR_ACCEPTED, "stand");
    for (long i = 0; i < 20000 && r->out.state != BRODY_STATE_STANDING; i++)
        rig_step(r);
    CHECK(r->out.state == BRODY_STATE_STANDING, "not standing");
    for (int i = 0; i < 40; i++)
        rig_step(r);
    if (walk > 0) {
        brody_event ev = { BRODY_EV_TWIST, { 50.0f, 0.0f, 0.0f }, { 0, 0, 0, 0 } };
        CHECK(brody_core_event(&r->c, &ev) == BRODY_EVR_ACCEPTED, "twist");
        for (int i = 0; i < 100 + walk; i++)
            rig_step(r);
        CHECK(r->out.state == BRODY_STATE_WALKING, "not walking");
    }
    return 0;
}

/* Written here, from kin.h: the foot of a leg in the body frame and in the world, for the pose the core says it applies. */
static brody_vec3 foot_body(const float q[BRODY_SERVO_COUNT], int leg)
{
    brody_leg_points p;
    brody_vec3 zero = { 0, 0, 0 };
    return brody_leg_fk(leg, &q[3 * leg], &p) == BRODY_KIN_OK ? p.foot : zero;
}

static float foot_z(const rig *r, int leg)   /* the body is flat in these runs */
{
    return r->out.pose.z_mm + foot_body(r->in.angle_rad, leg).z;
}

static int centre_of_mass(const float q[BRODY_SERVO_COUNT], double *cx, double *cy)
{
    double m = BRODY_MASS_BODY_G + BRODY_MASS_HEAD_G;
    double sx = BRODY_MASS_HEAD_G * BRODY_HEAD_X_MM, sy = 0.0;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        brody_leg_points p;
        if (brody_leg_fk(leg, &q[3 * leg], &p) != BRODY_KIN_OK)
            return 1;
        const brody_vec3 *a[4] = { &p.mount, &p.femur_axis, &p.tibia_axis, &p.foot };
        const double mass[3] = { BRODY_MASS_COXA_G, BRODY_MASS_FEMUR_G, BRODY_MASS_TIBIA_G };
        for (int k = 0; k < 3; k++) {
            m += mass[k];
            sx += mass[k] * 0.5 * ((double)a[k]->x + (double)a[k + 1]->x);
            sy += mass[k] * 0.5 * ((double)a[k]->y + (double)a[k + 1]->y);
        }
    }
    *cx = sx / m;
    *cy = sy / m;
    return 0;
}

/* Distance from (cx, cy) to the nearest side of the convex hull of the points, positive inside; -1e9 if they make no polygon. */
static double hull_margin(const double *px, const double *py, int n, double cx, double cy)
{
    int idx[BRODY_LEG_COUNT];
    for (int i = 0; i < n; i++)
        idx[i] = i;
    for (int i = 1; i < n; i++)
        for (int j = i; j > 0 && (px[idx[j]] < px[idx[j - 1]] || (px[idx[j]] == px[idx[j - 1]] && py[idx[j]] < py[idx[j - 1]])); j--) {
            int t = idx[j]; idx[j] = idx[j - 1]; idx[j - 1] = t;
        }
    int h[2 * BRODY_LEG_COUNT + 2], k = 0;
    for (int i = 0; i < n; i++) {
        while (k >= 2 && (px[h[k - 1]] - px[h[k - 2]]) * (py[idx[i]] - py[h[k - 2]]) -
                                 (py[h[k - 1]] - py[h[k - 2]]) * (px[idx[i]] - px[h[k - 2]]) <= 1e-9)
            k--;
        h[k++] = idx[i];
    }
    for (int i = n - 2, lo = k + 1; i >= 0; i--) {
        while (k >= lo && (px[h[k - 1]] - px[h[k - 2]]) * (py[idx[i]] - py[h[k - 2]]) -
                                  (py[h[k - 1]] - py[h[k - 2]]) * (px[idx[i]] - px[h[k - 2]]) <= 1e-9)
            k--;
        h[k++] = idx[i];
    }
    k--;
    if (k < 3)
        return -1e9;
    double best = 1e9;
    for (int i = 0; i < k; i++) {
        int a = h[i], b = h[(i + 1) % k];
        double ex = px[b] - px[a], ey = py[b] - py[a];
        double d = (ex * (cy - py[a]) - ey * (cx - px[a])) / hypot(ex, ey);
        if (d < best)
            best = d;
    }
    return best;
}

/* The margin of the centre of mass inside the polygon of the feet that are on the floor (below 1 mm), for the angles `q`
 * of a body flat at height `h`. */
static double support_margin(const float q[BRODY_SERVO_COUNT], float h, int *n_down)
{
    double px[BRODY_LEG_COUNT], py[BRODY_LEG_COUNT], cx, cy;
    int n = 0;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++) {
        brody_vec3 f = foot_body(q, leg);
        if (h + f.z < 1.0f) {
            px[n] = (double)f.x;
            py[n] = (double)f.y;
            n++;
        }
    }
    *n_down = n;
    if (centre_of_mass(q, &cx, &cy))
        return -1e9;
    return hull_margin(px, py, n, cx, cy);
}

typedef struct {
    double margin_min;     /* smallest margin from the fault until the belly is on the floor, over the runs */
    int runs;
    float t_off_max;       /* longest time from the fault to the torque off */
} stats;

/* One run: the joints `stuck` of the leg `leg` stop answering (after `walk` steps of walking, or standing if it is 0),
 * three periods later the bus fault comes. */
static int run_case(int leg, uint32_t joints, int walk, stats *st, const char *what)
{
    rig r;
    if (start(&r, walk))
        return 1;
    uint32_t stuck = joints << (3 * leg);
    r.stuck = stuck;
    r.in.read_mask = BRODY_READ_ALL & ~stuck;
    for (int i = 0; i < 3; i++)   /* the body has not noticed yet (it takes bus_fault_cycles periods) */
        rig_step(&r);
    CHECK(send(&r, BRODY_EV_BUS_FAULT) == BRODY_EVR_ACCEPTED, "%s: fault event", what);

    int femur = (joints & 2u) != 0, tibia = (joints & 4u) != 0;
    int clears = femur != tibia;           /* one of the two silent: the foot goes up */
    int rigid = femur && tibia;            /* both silent: the leg is a stick; without a floor under it the model lets it through */
    float h0 = r.out.height_mm;
    brody_vec3 landed[BRODY_LEG_COUNT];
    int is_down[BRODY_LEG_COUNT] = { 0 };
    float prev[BRODY_SERVO_COUNT];
    memcpy(prev, r.out.goal_rad, sizeof prev);
    int n = 0, lowered = 0;
    float z_at_lowering = -1e9f;
    for (; n < 5000 && r.out.state != BRODY_STATE_FAULT; n++) {
        rig_step(&r);
        if (r.out.state == BRODY_STATE_FAULT)
            break;
        CHECK(r.out.torque == 1, "%s: torque off before the end", what);
        CHECK(r.out.state == BRODY_STATE_SITTING_DOWN, "%s: state %d on the way down", what, (int)r.out.state);
        for (int k = 0; k < BRODY_SERVO_COUNT; k++)   /* a silent joint hears nothing: its goal is the angle it holds */
            CHECK(((stuck >> k) & 1u) || fabsf(r.out.goal_rad[k] - prev[k]) <= BRODY_SERVO_MAX_SPEED_RAD_S * DT * 1.3f,
                  "%s: goal %d jumps by %g rad at step %d", what, k, (double)fabsf(r.out.goal_rad[k] - prev[k]), n);
        memcpy(prev, r.out.goal_rad, sizeof prev);
        /* the feet that carry the body stay where they are: once down, on the floor and not sideways (a foot that lands
         * after a quick stop is watched from its landing) */
        for (int l = 0; l < BRODY_LEG_COUNT; l++) {
            brody_vec3 f = foot_body(r.in.angle_rad, l);
            float z = r.out.pose.z_mm + f.z;
            if (l == leg && (clears || rigid))
                continue;                  /* the foot of that leg is not asked to stay */
            if (!is_down[l] && z < 0.1f) {
                is_down[l] = 1;
                landed[l] = f;
            }
            if (is_down[l]) {
                CHECK(z < 0.1f, "%s: foot %d leaves the floor (%g mm) at step %d", what, l, (double)z, n);
                CHECK(hypotf(f.x - landed[l].x, f.y - landed[l].y) < 0.1f, "%s: foot %d moves %g mm sideways at step %d", what,
                      l, (double)hypotf(f.x - landed[l].x, f.y - landed[l].y), n);
            }
        }
        if (clears) {
            float z = foot_z(&r, leg);
            if (!lowered && r.out.height_mm < h0 - 1.0f) {
                lowered = 1;
                z_at_lowering = z;
                /* the foot is clear of the floor by the clearance for the belly down, plus the way the body has still to go;
                 * if the joint ran into its limit the foot is as high as the leg can put it (reported, not asked for) */
                float want = CLEAR_MM + (r.out.height_mm - BRODY_REST_FEMUR_AXIS_HEIGHT_MM);
                CHECK(z >= want - 0.6f, "%s: the body has gone down by 1 mm and the foot is %g mm up (wants %g)", what, (double)z,
                      (double)want);
            }
            if (lowered)
                CHECK(z >= CLEAR_MM + (r.out.height_mm - BRODY_REST_FEMUR_AXIS_HEIGHT_MM) - 0.6f,
                      "%s: the foot comes down to %g mm at height %g", what, (double)z, (double)r.out.height_mm);
        }
        if (r.out.height_mm > BRODY_REST_FEMUR_AXIS_HEIGHT_MM + 4.0f) {
            int down;
            double m = support_margin(r.in.angle_rad, r.out.pose.z_mm, &down);
            CHECK(m >= MARGIN_MIN_MM || rigid, "%s: margin %g mm (%d feet down) at step %d, height %g",
                  what, m, down, n, (double)r.out.height_mm);
            if (clears && m < st->margin_min)
                st->margin_min = m;
        }
    }
    CHECK(r.out.state == BRODY_STATE_FAULT && !r.out.torque && !r.out.moving, "%s: the body is not in fault with the torque off", what);
    CHECK(fabsf(r.out.height_mm - BRODY_REST_FEMUR_AXIS_HEIGHT_MM) < 1e-3f, "%s: height %g at the end", what, (double)r.out.height_mm);
    CHECK(!clears || lowered, "%s: the body never went down", what);
    (void)z_at_lowering;
    if (!clears) {   /* the plain lowering: the foot of that leg stays on the floor like the others */
        for (int l = 0; l < BRODY_LEG_COUNT; l++)
            CHECK((rigid && l == leg) || fabsf(foot_z(&r, l)) < 0.1f, "%s: foot %d is %g mm from the floor at the end", what, l, (double)foot_z(&r, l));
    } else {
        CHECK(foot_z(&r, leg) >= CLEAR_MM - 0.6f, "%s: foot %d is %g mm above the floor at the end", what, leg, (double)foot_z(&r, leg));
    }
    float t = (float)n * DT;
    if (t > st->t_off_max)
        st->t_off_max = t;
    st->runs++;

    /* and the way back: the cause has gone and the servo answers again; `sit`, then `stand`, from the angles it reads */
    CHECK(send(&r, BRODY_EV_FAULT_CLEARED) == BRODY_EVR_ACCEPTED && send(&r, BRODY_EV_SIT) == BRODY_EVR_ACCEPTED, "%s: sit after the fault", what);
    r.stuck = 0;
    rig_step(&r);
    CHECK(r.out.state == BRODY_STATE_REST && !r.out.torque, "%s: no rest", what);
    CHECK(send(&r, BRODY_EV_STAND) == BRODY_EVR_ACCEPTED, "%s: stand again", what);
    memcpy(prev, r.in.angle_rad, sizeof prev);
    for (long i = 0; i < 20000 && r.out.state != BRODY_STATE_STANDING; i++) {
        rig_step(&r);
        for (int k = 0; k < BRODY_SERVO_COUNT; k++) {
            CHECK(fabsf(r.out.goal_rad[k] - prev[k]) <= BRODY_SERVO_MAX_SPEED_RAD_S * DT * 1.3f, "%s: goal %d jumps at standing up", what, k);
            prev[k] = r.out.goal_rad[k];
        }
        /* the body lies on its belly while the legs come back: no foot goes below the floor (so none is dragged under load) */
        if (r.out.height_mm < BRODY_REST_FEMUR_AXIS_HEIGHT_MM + 0.01f)
            for (int l = 0; l < BRODY_LEG_COUNT; l++)
                CHECK((rigid && l == leg) || foot_z(&r, l) > -0.1f, "%s: foot %d goes %g mm under the floor while the legs come back", what, l, (double)foot_z(&r, l));
    }
    CHECK(r.out.state == BRODY_STATE_STANDING, "%s: did not stand up again", what);
    brody_pose std = brody_pose_standing();
    float q[BRODY_SERVO_COUNT];
    CHECK(brody_posture_check(&std, q) == BRODY_POSTURE_OK, "std");
    for (int i = 0; i < BRODY_SERVO_COUNT; i++)
        CHECK(fabsf(r.out.goal_rad[i] - q[i]) < 1e-4f, "%s: the standing goals differ from the standing pose", what);
    return 0;
}

/* With one leg out (the foot at the clearing height, the leg opened or raised) the other seven carry the body: the margin,
 * for each leg and each joint, from the standing pose. */
static int test_polygon(double *worst)
{
    rig r;
    CHECK(start(&r, 0) == 0, "start");
    *worst = 1e9;
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++)
        for (int j = 1; j <= 2; j++) {
            float q[BRODY_SERVO_COUNT];
            memcpy(q, r.in.angle_rad, sizeof q);
            float *a = &q[3 * leg];
            const float need = CLEAR_MM - BRODY_REST_FEMUR_AXIS_HEIGHT_MM;
            /* open the tibia (femur silent) or raise the femur (tibia silent) until the foot is at the clearing height */
            for (float v = a[j]; v <= brody_joint_limit_rad[j][1]; v += 0.005f) {
                a[j] = v;
                if (BRODY_LEG_FEMUR_MM * sinf(a[1]) + BRODY_LEG_TIBIA_MM * sinf(a[1] + a[2]) >= need)
                    break;
            }
            int down;
            double m = support_margin(q, BRODY_FEMUR_AXIS_HEIGHT_MM, &down);
            CHECK(down == 7, "polygon: leg %d joint %d: %d feet down", leg, j, down);
            CHECK(m >= MARGIN_MIN_MM, "polygon: leg %d, %s silent: margin %g mm", leg, j == 1 ? "femur" : "tibia", m);
            if (m < *worst)
                *worst = m;
        }
    return 0;
}

int main(void)
{
    stats st = { 1e9, 0, 0.0f };
    double worst;
    if (test_polygon(&worst))
        return 1;
    /* the joints of a leg: 1 coxa, 2 femur, 4 tibia (bits); a silent femur or tibia clears the foot, the rest lowers plainly */
    const uint32_t sets[] = { 2u, 4u, 1u, 6u, 7u, 3u, 5u };
    const char *names[] = { "femur", "tibia", "coxa", "femur and tibia", "the whole leg", "coxa and femur", "coxa and tibia" };
    for (int leg = 0; leg < BRODY_LEG_COUNT; leg++)
        for (int s = 0; s < 7; s++) {
            char what[96];
            snprintf(what, sizeof what, "standing, leg %d, %s silent", leg, names[s]);
            if (run_case(leg, sets[s], 0, &st, what))
                return 1;
            for (int walk = 0; walk < 70; walk += 5) {
                snprintf(what, sizeof what, "walking +%d, leg %d, %s silent", walk, leg, names[s]);
                if (run_case(leg, sets[s], walk, &st, what))
                    return 1;
            }
        }
    printf("stuck: %d runs (8 legs, 7 sets of silent joints, standing and walking); with one leg out the other seven keep the centre of mass "
           "%.1f mm inside (standing); smallest margin while a foot is cleared %.1f mm; longest time to the torque off %.2f s\n",
           st.runs, worst, st.margin_min, (double)st.t_off_max);
    printf("stuck: PASS\n");
    return 0;
}
