"""walk_2m: stand, walk straight at the top speed of the tetrapod for 2 m, stop, sit (goal G2)."""
import math

from scenario import bad, check, ok, skip
from scenarios.common import joints_in_limits, no_overrun
from scenarios.sensing import attitude_sensed, cop_sensed, touch_sensed
from scenarios.walking import bus_clean, ends_at_rest, feet_slip, no_tip, pose_at, stability, walk_window

NAME = "walk_2m"
DESCRIPTION = "the body stands, walks 2 m straight at the top speed of the tetrapod, stops and sits"
DISTANCE_M = 2.0
TOP_VX_M_S = 0.072           # the core limits the command to its own top speed (`max_vx`); more is not needed
TWIST_EVERY_S = 0.2          # a twist is valid for 0.5 s: sent often enough to stay valid
MAX_TIME_S = 30.0            # G2
MAX_DRIFT_M = 0.20           # G2
GATE_A_MARGIN_MM = 20.0
# gate A, for the report only (docs/campaign/design.md, "The gates")
GATE_A_RMS, GATE_A_PEAK = 0.25, 0.60


def script(sim):
    sim.keep_alive()
    sim.run_for(0.5)
    sim.send("stand")
    sim.wait_state("standing", 15)
    sim.run_for(1.0)
    x0, y0, yaw0 = sim.pose()[0], sim.pose()[1], sim.pose()[3]
    c, s = math.cos(yaw0), math.sin(yaw0)

    def along():
        p = sim.pose()
        return ((p[0] - x0) * c + (p[1] - y0) * s) / 1000.0

    t_end = sim.now + 60.0                    # a walk that never gets there stops at some time
    while along() < DISTANCE_M and sim.now < t_end:
        sim.send("twist", vx_m_s=TOP_VX_M_S)
        sim.run_for(TWIST_EVERY_S)
    sim.send("twist", vx_m_s=0.0)
    sim.wait_state("standing", 15)            # the graceful stop ends in `standing`, with `walking` in between
    sim.run_for(0.5)
    sim.send("sit")
    sim.wait_state("rest", 15)
    sim.run_for(0.5)
    sim.stop_keep_alive()


def _line(r):
    """(t0, t1, along, off, dyaw_deg): the walk and how far it got along the start heading and off it."""
    t0, t1 = walk_window(r)
    if t0 is None:
        return None
    p0, p1 = pose_at(r, t0), pose_at(r, t1)
    c, s = math.cos(p0[3]), math.sin(p0[3])
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    along, off = (dx * c + dy * s) / 1000.0, (-dx * s + dy * c) / 1000.0
    return t0, t1, along, off, math.degrees(p1[3] - p0[3])


@check("covers-2m", "gait", "The body advances at least 2 m")
def covers_2m(r):
    w = _line(r)
    if w is None:
        return bad("the body never walked", t=r.duration)
    t0, t1, along, off, dyaw = w
    return (ok if along >= DISTANCE_M else bad)("advanced %.3f m along its heading (walking from %.2f to %.2f s)" % (along, t0, t1), t=t1)


@check("straight", "gait", "The body ends at most 20 cm off the line")
def straight(r):
    w = _line(r)
    if w is None:
        return bad("the body never walked", t=r.duration)
    t0, t1, along, off, dyaw = w
    return (ok if abs(off) <= MAX_DRIFT_M else bad)("drift %.1f cm off the line (left is positive: %+.1f), heading changed by %+.2f degrees" % (abs(off) * 100, off * 100, dyaw), t=t1)


@check("in-time", "gait", "The 2 m take at most 30 s")
def in_time(r):
    w = _line(r)
    t0 = w[0] if w else None
    if w is None or t0 is None:
        return bad("the body never walked", t=r.duration)
    t1 = w[1]
    # the instant the 2 m are covered: the first frame at 2 m along the line
    p0 = pose_at(r, w[0])
    c, s = math.cos(p0[3]), math.sin(p0[3])
    tt = next((t for t, st in r.frame_rows(w[0], t1) if ((st.pose[0] - p0[0]) * c + (st.pose[1] - p0[1]) * s) / 1000.0 >= DISTANCE_M), None)
    if tt is None:
        return bad("the 2 m are never covered", t=t1)
    dt = tt - t0
    return (ok if dt <= MAX_TIME_S else bad)("2 m in %.1f s from the first twist, mean speed %.1f mm/s" % (dt, DISTANCE_M * 1000 / dt), t=tt)


@check("gate-a-load", "servo", "Load of the servos over the walk (reported, judged at gate A)")
def gate_a_load(r):
    t0, t1 = walk_window(r)
    if t0 is None:
        return skip("the body never walked")
    i0, i1 = round(t0 * 20), round(t1 * 20)
    parts = []
    for j, name in enumerate(("coxa", "femur", "tibia")):
        pts = [x for leg in r.model["legs"] for x in r.series("load", servo=leg["servos"][j])[i0:i1]]
        rms = math.sqrt(sum(x * x for x in pts) / len(pts))
        parts.append("%s RMS %.1f %% peak %.1f %%" % (name, rms * 100, max(abs(x) for x in pts) * 100))
    rows = [(st, v, a) for t, st, v, a in r.frames if t0 <= t / 1e6 <= t1]
    power = sum(v * a for _, v, a in rows) / len(rows)
    return skip("share of the stall torque, gate A asks RMS under %d %% and peak under %d %%: %s; mean power while walking %.1f W"
                % (GATE_A_RMS * 100, GATE_A_PEAK * 100, ", ".join(parts), power))


CHECKS = [covers_2m, no_tip, straight, in_time, feet_slip, stability, joints_in_limits, bus_clean, no_overrun,
          touch_sensed, cop_sensed, attitude_sensed, gate_a_load, ends_at_rest]
