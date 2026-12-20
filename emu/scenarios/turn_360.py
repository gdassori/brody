"""turn_360: stand, turn on the spot at the top turn rate of the tetrapod for 360 degrees, stop, sit (goal G3)."""
import math

from scenario import bad, check, ok
from scenarios.common import joints_in_limits, no_overrun
from scenarios.walking import (bus_clean, ends_at_rest, feet_slip, no_tip, pose_at, stability, walk_window)

NAME = "turn_360"
DESCRIPTION = "the body stands, turns 360 degrees on the spot at the top turn rate, stops and sits"
TURN_DEG = 360.0
TOP_WZ_RAD_S = math.radians(16.0)   # the core limits the command to its own top rate (`max_wz`)
TWIST_EVERY_S = 0.2                 # a twist is valid for 0.5 s: sent often enough to stay valid
MAX_TIME_S = 30.0                   # G3
MAX_CENTRE_M = 0.15                 # G3


def script(sim):
    sim.keep_alive()
    sim.run_for(0.5)
    sim.send("stand")
    sim.wait_state("standing", 15)
    sim.run_for(1.0)
    yaw0 = sim.pose()[3]
    t_end = sim.now + 60.0
    while math.degrees(sim.pose()[3] - yaw0) < TURN_DEG and sim.now < t_end:
        sim.send("twist", wz_rad_s=TOP_WZ_RAD_S)
        sim.run_for(TWIST_EVERY_S)
    sim.send("twist", wz_rad_s=0.0)
    sim.wait_state("standing", 15)
    sim.run_for(0.5)
    sim.send("sit")
    sim.wait_state("rest", 15)
    sim.run_for(0.5)
    sim.stop_keep_alive()


def _turn(r):
    t0, t1 = walk_window(r)
    if t0 is None:
        return None
    p0, p1 = pose_at(r, t0), pose_at(r, t1)
    return t0, t1, math.degrees(p1[3] - p0[3]), p0, p1


@check("turned-360", "gait", "The body turned 360 degrees")
def turned(r):
    w = _turn(r)
    if w is None:
        return bad("the body never turned", t=r.duration)
    t0, t1, deg, _p0, _p1 = w
    return (ok if deg >= TURN_DEG else bad)("turned %.1f degrees, the graceful stop included (from %.2f to %.2f s)" % (deg, t0, t1), t=t1)


@check("in-time", "gait", "The turn takes at most 30 s")
def in_time(r):
    w = _turn(r)
    if w is None:
        return bad("the body never turned", t=r.duration)
    t0, t1, deg, p0, _p1 = w
    tt = next((t for t, st in r.frame_rows(t0, t1) if math.degrees(st.pose[3] - p0[3]) >= TURN_DEG), None)
    if tt is None:
        return bad("360 degrees are never reached", t=t1)
    dt = tt - t0
    return (ok if dt <= MAX_TIME_S else bad)("360 degrees in %.1f s from the first twist, mean rate %.1f degrees/s" % (dt, TURN_DEG / dt), t=tt)


@check("centre-stays", "gait", "The centre moves at most 15 cm")
def centre_stays(r):
    w = _turn(r)
    if w is None:
        return bad("the body never turned", t=r.duration)
    t0, t1 = w[0], w[1]
    p0 = w[3]
    far, tf = max(((math.hypot(st.pose[0] - p0[0], st.pose[1] - p0[1]), t) for t, st in r.frame_rows(t0, t1)), default=(0, t0))
    return (ok if far / 1000 <= MAX_CENTRE_M else bad)("the centre moved at most %.1f mm from where it started" % far, t=tf)


CHECKS = [turned, no_tip, in_time, centre_stays, feet_slip, stability, joints_in_limits, bus_clean, no_overrun,
          ends_at_rest]
