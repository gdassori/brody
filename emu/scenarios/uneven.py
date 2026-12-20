"""What the scenarios on uneven ground share (sill_15, step_20, ramp_10): the walk and the checks that count what goes wrong.

The robot walks with the gait as it is, with no reflex for the ground (task 2.20 makes the baseline, task 2.21 the reflexes).
Two kinds of check:

  * counts (`ok` always, the figures are the baseline): early touches, hits on a side face, feet that find nothing, the
    largest tilt of the body, the smallest stability margin, the largest scrub of a carrying foot, tips, the mean speed;
  * judgements that the reflexes are meant to make pass (no tip, tilt within 5 degrees, margin at least 20 mm, scrub under
    the threshold, speed at least half of the flat one): `ok` where they hold today, `skip` ("known to fail") where they
    do not, the way leg_stuck reports what the legs cannot make safe. Task 2.21 turns each such skip into a pass.

The floor knows no impact, no friction and no foot stopped by a face: a hit is a count of a foot that crossed a vertical
face below its top and was not stopped (docs/emulation.md, "The ground")."""
import math

import floor
from scenario import bad, check, ok, skip
from scenarios.common import joints_in_limits, no_overrun
from scenarios.walking import bus_clean, walk_window

TWIST_EVERY_S = 0.2          # as walk_2m
TOP_VX_M_S = 0.072
TILT_MAX_DEG = 5.0           # D14
MARGIN_MIN_MM = 20.0         # gate A
# The mean speed of the same walk on flat ground (the same script with `--param flat=1`, from the first twist to the
# distance asked), mm/s; walk_2m on 2 m gives 69.2.
FLAT_SPEED_MM_S = 66.9
SPEED_MIN_SHARE = 0.5


def walk(sim, distance_m, limit_s):
    """Stand, walk straight until `distance_m` are covered (or `limit_s` have passed), stop, sit. The scenario with
    `--param flat=1` walks the same on flat ground."""
    if sim.params.get("flat"):
        sim.floor.set_ground(None)
    sim.keep_alive()
    sim.run_for(0.5)
    sim.send("stand")
    sim.wait_state("standing", 15)
    sim.run_for(1.0)
    x0 = sim.pose()[0]
    t0 = sim.now
    t_end = t0 + limit_s
    while (sim.pose()[0] - x0) / 1000.0 < distance_m and sim.now < t_end:
        sim.send("twist", vx_m_s=TOP_VX_M_S)
        sim.run_for(TWIST_EVERY_S)
    sim.walk = (t0, sim.now, (sim.pose()[0] - x0) / 1000.0, distance_m)
    sim.send("twist", vx_m_s=0.0)
    sim.wait_state("standing", 15)
    sim.run_for(0.5)
    sim.send("sit")
    sim.wait_state("rest", 15)
    sim.run_for(0.5)
    sim.stop_keep_alive()


def _gev(r, kind):
    return [e for e in r.sim.ground_events if e[1] == kind]


def _window(r):
    t0, t1 = walk_window(r)
    return (0.0, r.duration) if t0 is None else (t0, t1)


def _rows(r):
    t0, t1 = _window(r)
    return [x for x in r.ticks if t0 * 1e6 <= x[0] <= t1 * 1e6]


def _first(evs):
    return evs[0][0] / 1e6 if evs else None


def _walk_figures(r):
    t0, t1, along, distance = r.sim.walk
    return along * 1000.0 / (t1 - t0), along, t1 - t0


def known_to_fail(good, detail, why, t=None):
    """A judgement of the reflexes (2.21): a pass where it holds, a counted skip where it does not."""
    if good:
        return ok(detail, t=t)
    return skip("known to fail without reflexes (task 2.21 makes it pass): %s. %s" % (detail, why))


@check("walks", "gait", "The body stands up and walks the distance asked")
def walks(r):
    t0, t1 = _window(r)
    started = r.first_time("walking") is not None
    _, along, dt = _walk_figures(r)
    want = r.sim.walk[3]
    return (ok if started and along >= want else bad)("walking from %.2f s, advanced %.3f m of the %.2f m asked in %.1f s" % (
        t0, along, want, dt), t=t1)


@check("early-touches", "feet", "COUNT: feet that touch the ground before the gait puts them down")
def early_touches(r):
    ev = _gev(r, "early_touch")
    hi = max((e[3] for e in ev), default=0.0)
    return ok("%d early touches%s" % (len(ev), ", the first at %.2f s, the highest ground met %.1f mm high" % (_first(ev), hi) if ev else ""), t=_first(ev))


@check("side-face-hits", "feet", "COUNT: feet whose path crosses the side face of a piece of ground (not stopped: the floor has no impact)")
def side_face_hits(r):
    ev = _gev(r, "hit")
    deep = max((e[3] for e in ev), default=0.0)
    return ok("%d hits on a side face%s" % (len(ev), ", the first at %.2f s, the deepest %.1f mm below the top of the face" % (_first(ev), deep) if ev else ""), t=_first(ev))


@check("feet-find-nothing", "feet", "COUNT: feet put down where the ground is lower and find nothing")
def feet_find_nothing(r):
    ev = _gev(r, "no_touch")
    deep = max((e[3] for e in ev), default=0.0)
    return ok("%d feet find nothing%s" % (len(ev), ", the first at %.2f s, the deepest %.1f mm below the foot" % (_first(ev), deep) if ev else ""), t=_first(ev))


@check("largest-tilt", "stability", "COUNT: the largest tilt of the body against true vertical")
def largest_tilt(r):
    low = max(_rows(r), key=lambda x: x[5])
    n = len(_gev(r, "tilt"))
    return ok("%.2f degrees at %.3f s; %d times beyond %g degrees" % (math.degrees(low[5]), low[0] / 1e6, n, TILT_MAX_DEG), t=low[0] / 1e6)


@check("smallest-margin", "stability", "COUNT: the smallest distance of the centre of mass from the edge of the support")
def smallest_margin(r):
    low = min(_rows(r), key=lambda x: x[3])
    return ok("%.1f mm at %.3f s (negative: outside); the centre of mass leaves the support %d times" % (
        low[3], low[0] / 1e6, len(_gev(r, "com_out"))), t=low[0] / 1e6)


@check("largest-slip", "feet", "COUNT: the largest scrub of a foot that carries weight, and the slips")
def largest_slip(r):
    worst = max(_rows(r), key=lambda x: x[2])
    slips = [e for e in r.sim.floor_events if "slips" in e[1]]
    return ok("%.2f mm at %.3f s against the threshold %.1f; %d slip events" % (worst[2], worst[0] / 1e6, floor.SLIP_THRESHOLD, len(slips)),
              t=worst[0] / 1e6)


@check("tips", "stability", "COUNT: the times the body tips")
def tips(r):
    ev = [e for e in r.sim.floor_events if "tips" in e[1]]
    return ok("%d tips" % len(ev), t=ev[0][0] / 1e6 if ev else None)


@check("mean-speed", "gait", "COUNT: the mean speed of the walk against the same walk on flat ground")
def mean_speed(r):
    v, along, dt = _walk_figures(r)
    return ok("%.1f mm/s (%.1f m in %.1f s), %.0f %% of the %.1f mm/s of the same walk on flat ground" % (
        v, along, dt, 100 * v / FLAT_SPEED_MM_S, FLAT_SPEED_MM_S))


@check("no-tip", "stability", "No tip and the centre of mass never outside the support")
def no_tip(r):
    n = [e for e in r.sim.floor_events if "tips" in e[1]] + _gev(r, "com_out")
    return known_to_fail(not n, "%d tips or exits of the centre of mass" % len(n), "the gait does not know where the body leans",
                         t=n[0][0] / 1e6 if n else None)


@check("tilt-within-5", "stability", "The body stays within 5 degrees of level")
def tilt_within_5(r):
    low = max(_rows(r), key=lambda x: x[5])
    return known_to_fail(math.degrees(low[5]) <= TILT_MAX_DEG, "the largest tilt is %.2f degrees at %.3f s" % (math.degrees(low[5]), low[0] / 1e6),
                         "the body follows the ground under the feet, no level reflex", t=low[0] / 1e6)


@check("margin-20", "stability", "The centre of mass stays at least 20 mm inside the support")
def margin_20(r):
    low = min(_rows(r), key=lambda x: x[3])
    return known_to_fail(low[3] >= MARGIN_MIN_MM, "the smallest margin is %.1f mm at %.3f s" % (low[3], low[0] / 1e6),
                         "the gait puts the feet where the ground is not", t=low[0] / 1e6)


@check("slip-under-threshold", "feet", "No foot that carries weight scrubs past the threshold")
def slip_under_threshold(r):
    worst = max(_rows(r), key=lambda x: x[2])
    slips = [e for e in r.sim.floor_events if "slips" in e[1]]
    return known_to_fail(worst[2] <= floor.SLIP_THRESHOLD and not slips, "largest scrub %.2f mm against %.1f, %d slip events" % (
        worst[2], floor.SLIP_THRESHOLD, len(slips)), "a foot that touches early carries on while the body moves", t=worst[0] / 1e6)


@check("speed-half-of-flat", "gait", "The mean speed is at least half of the same walk on flat ground")
def speed_half_of_flat(r):
    v, along, dt = _walk_figures(r)
    return known_to_fail(v >= SPEED_MIN_SHARE * FLAT_SPEED_MM_S, "%.1f mm/s against %.1f of the flat walk" % (v, FLAT_SPEED_MM_S),
                         "the walk is slowed or stopped by what it meets")


CHECKS = [walks, early_touches, side_face_hits, feet_find_nothing, largest_tilt, smallest_margin, largest_slip, tips, mean_speed,
          no_tip, tilt_within_5, margin_20, slip_under_threshold, speed_half_of_flat, joints_in_limits, bus_clean, no_overrun]
