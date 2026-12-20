"""slope_10: the floor is a ramp of 10 degrees. The body stands up on it, turns its posture slowly until the attitude that the
inertial sensor gives is level, holds it for a few seconds and sits down. The levelling moves no foot: only the pose of the
body over the feet where they stand. What is asked: within 2 degrees of level in 5 s from the end of the standing up and
there until the sit, the centre of mass well inside the polygon, no tip, no slip, no foot that moves on the floor.

What this does not show: the first floor holds a foot with no friction limit (a ramp of any angle holds the feet), so the
feet could not slide down this ramp even with no levelling; and the weight is quasi-static, with no sway while the body
turns (docs/emulation.md, "The first floor on a ramp")."""
import math

import floor
from scenario import bad, check, ok, skip
from scenarios.common import joints_in_limits, no_overrun
from scenarios.stand_sit import bus_clean

NAME = "slope_10"
DESCRIPTION = "the body stands up on a ramp of 10 degrees, levels itself and sits down"
RAMP_DEG = 10.0
AXIS_DEG = 30.0              # the ramp is turned about an axis 30 degrees from x: both roll and pitch are asked
LEVEL_WITHIN_DEG = 2.0       # D13 point 4
LEVEL_IN_S = 5.0
MARGIN_MIN_MM = 20.0
FEET_STAY_MM = 1.0           # a foot may move this far in the room while the body levels (the floor holds a foot to a few hundredths)
STAND_FOR_S = 10.0


def script(sim):
    sim.keep_alive()
    sim.run_for(0.5)
    sim.set_ramp(RAMP_DEG, AXIS_DEG)
    sim.run_for(0.5)
    sim.send("stand")
    sim.wait_state("standing", 15)
    sim.run_for(STAND_FOR_S)
    sim.send("sit")
    sim.wait_state("rest", 20)
    sim.run_for(0.5)
    sim.stop_keep_alive()


def _window(r):
    t0, t1 = r.first_time("standing"), r.first_time("sitting down")
    return t0, t1


def _sensed(r, t0, t1):
    """[(t, roll, pitch)] in radians, from the telemetry of the body."""
    return [(e["t_us"] / 1e6, e["roll_sensed_rad"], e["pitch_sensed_rad"]) for e in r.world.messages("out", "telemetry")
            if "roll_sensed_rad" in e and t0 <= e["t_us"] / 1e6 <= t1]


@check("ramp-is-felt", "body", "The inertial sensor feels the ramp when the body stands up")
def ramp_is_felt(r):
    t0, t1 = _window(r)
    if t0 is None:
        return bad("the body never reached `standing`", t=r.duration)
    rows = _sensed(r, t0 - 0.2, t0)
    if not rows:
        return bad("no telemetry with the senses before standing", t=t0)
    t, ro, pi = rows[-1]
    tilt = math.degrees(math.hypot(ro, pi))
    return (ok if abs(tilt - RAMP_DEG) <= 2.0 else bad)("the sensed tilt as it stands up is %.2f degrees (roll %.2f, pitch %.2f) on a ramp of %g" % (
        tilt, math.degrees(ro), math.degrees(pi), RAMP_DEG), t=t)


@check("levels", "body", "The sensed attitude is within 2 degrees of level in 5 s and stays there until the sit")
def levels(r):
    t0, t1 = _window(r)
    if t0 is None or t1 is None:
        return bad("the body never stood, or never sat", t=r.duration)
    rows = _sensed(r, t0, t1)
    worst_late = max(((max(abs(ro), abs(pi)), t) for t, ro, pi in rows if t >= t0 + LEVEL_IN_S), default=(None, None))
    first = next((t for t, ro, pi in rows if max(abs(ro), abs(pi)) <= math.radians(LEVEL_WITHIN_DEG)), None)
    if worst_late[0] is None:
        return bad("no telemetry in the window", t=t0)
    detail = "within %g degrees from %.2f s after the end of the standing up; from %g s to the sit the worst is %.2f degrees (at %.2f s)" % (
        LEVEL_WITHIN_DEG, (first - t0) if first is not None else float("nan"), LEVEL_IN_S, math.degrees(worst_late[0]), worst_late[1])
    good = worst_late[0] <= math.radians(LEVEL_WITHIN_DEG)
    return (ok if good else bad)(detail, t=worst_late[1])


@check("levelled-for-real", "body", "The body, as the floor has it, ends level against true vertical")
def levelled_for_real(r):
    t0, t1 = _window(r)
    if t0 is None or t1 is None:
        return bad("the body never stood, or never sat", t=r.duration)
    rows = [(t, st.att) for t, st in r.frame_rows(t0 + LEVEL_IN_S, t1)]
    if not rows:
        return bad("no frames in the window", t=t0)
    worst = max(rows, key=lambda x: max(abs(x[1][0]), abs(x[1][1])))
    deg = math.degrees(max(abs(worst[1][0]), abs(worst[1][1])))
    # the sensor has a bias of up to 0.3 degrees and noise: the body may be that much off while the sensor says level
    return (ok if deg <= LEVEL_WITHIN_DEG + 0.5 else bad)("the true attitude is within %.2f degrees of level from %g s to the sit (worst at %.2f s)" % (
        deg, LEVEL_IN_S, worst[0]), t=worst[0])


@check("margin", "stability", "The centre of mass stays at least 20 mm inside the polygon")
def margin(r):
    t0, t1 = _window(r)
    if t0 is None or t1 is None:
        return bad("the body never stood, or never sat", t=r.duration)
    rows = [x for x in r.ticks if t0 <= x[0] / 1e6 <= t1]
    low = min(rows, key=lambda x: x[3])
    whole = min(r.ticks, key=lambda x: x[3])
    detail = "smallest margin while standing %.1f mm at %.3f s (the whole run: %.1f mm)" % (low[3], low[0] / 1e6, whole[3])
    return (ok if low[3] >= MARGIN_MIN_MM else bad)(detail, t=low[0] / 1e6)


@check("no-tip-no-slip", "feet", "No tip, no foot above the slip threshold")
def no_tip_no_slip(r):
    tips = [e for e in r.sim.floor_events if e[2] == "stability"]
    slips = [e for e in r.sim.floor_events if e[2] == "feet"]
    worst = max(r.ticks, key=lambda x: x[2])
    detail = "%d tips, %d slips, largest scrub %.2f mm against %.1f" % (len(tips), len(slips), worst[2], floor.SLIP_THRESHOLD)
    bad_ = tips or slips or worst[2] > floor.SLIP_THRESHOLD
    return (bad if bad_ else ok)(detail, t=(tips + slips)[0][0] / 1e6 if tips or slips else worst[0] / 1e6)


@check("feet-stay", "feet", "No foot moves on the floor while the body levels")
def feet_stay(r):
    t0, t1 = _window(r)
    if t0 is None or t1 is None:
        return bad("the body never stood, or never sat", t=r.duration)
    rows = r.frame_rows(t0, t1)
    ref = rows[0][1].feet
    worst, at = 0.0, rows[0][0]
    for t, st in rows:
        d = float(abs(st.feet - ref).max())
        if d > worst:
            worst, at = d, t
    return (ok if worst <= FEET_STAY_MM else bad)("no foot moved by more than %.3f mm in the room from the end of the standing up to the sit (limit %g)" % (
        worst, FEET_STAY_MM), t=at)


@check("no-give-up", "body", "The levelling does not give up on 10 degrees")
def no_give_up(r):
    ev = r.events("level_limit")
    return (bad if ev else ok)("%d reports that the legs cannot level the body" % len(ev), t=ev[0]["t"] if ev else None)


@check("ends-on-belly", "body", "The body ends on its belly, torque and power off")
def ends_on_belly(r):
    t = r.duration
    st = next(s for tt, s in r.frame_rows(t, t))
    i = round(t * 1000 / 50)
    torque, power = r.series("torque")[i], r.series("power")[i]
    final = r.state_at(t)
    good = st.belly_touching and not torque and not power and final == "rest"
    return (ok if good else bad)("at %.2f s, state %s, torque %s, power %s, belly at %.1f mm" % (
        t, final, "on" if torque else "off", "on" if power else "off", st.pose[2]), t=t)


CHECKS = [ramp_is_felt, levels, levelled_for_real, margin, no_tip_no_slip, feet_stay, no_give_up, joints_in_limits,
          ends_on_belly, bus_clean, no_overrun]
