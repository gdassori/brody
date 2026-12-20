"""hose_leak: the body walks and the hose of the pressure sensor of one foot leaks, from the moment that foot touches down. The body must
find it within a second (the sensor is reported as not trusted), take the touch of that foot from the load of its servos from then on,
never doubt the other seven sensors, raise no fault, and walk on to its distance."""
import math

from scenario import bad, check, ok
from scenarios.common import joints_in_limits, no_overrun
from scenarios.walking import bus_clean, ends_at_rest, no_tip, walk_window

NAME = "hose_leak"
DESCRIPTION = "the body walks and the hose of one foot leaks: that sensor is found within a second and its touch comes from the servos"
LEG = 2                      # index in the order of the legs
DISTANCE_M = 1.0
TOP_VX_M_S = 0.072
TWIST_EVERY_S = 0.05         # the script looks at the floor this often (a twist is sent every fourth look)
LEAK_AFTER_S = 3.0           # the leak begins at the first touchdown of the foot after this much walking
FOUND_WITHIN_S = 1.0
FAULT_EVENTS = ("servo_fault", "bus_fault", "tipped", "edge", "battery_low", "link_lost", "idle_timeout")


def script(sim):
    sim.keep_alive()
    sim.run_for(0.5)
    sim.send("stand")
    sim.wait_state("standing", 15)
    sim.run_for(1.0)
    x0, y0, yaw0 = sim.pose()[0], sim.pose()[1], sim.pose()[3]
    c, s = math.cos(yaw0), math.sin(yaw0)
    t_walk, leaked, was_down, n = sim.now, False, True, 0
    t_end = sim.now + 60.0
    while sim.now < t_end:
        along = ((sim.pose()[0] - x0) * c + (sim.pose()[1] - y0) * s) / 1000.0
        if along >= DISTANCE_M:
            break
        if n % 4 == 0:
            sim.send("twist", vx_m_s=TOP_VX_M_S)
        n += 1
        sim.run_for(TWIST_EVERY_S)
        down = bool(sim.last.touch_feet[LEG])
        if not leaked and sim.now > t_walk + LEAK_AFTER_S and down and not was_down:
            sim.world.leak_hose(LEG)
            leaked = True
        was_down = down
    sim.send("twist", vx_m_s=0.0)
    sim.wait_state("standing", 15)
    sim.run_for(0.5)
    sim.send("sit")
    sim.wait_state("rest", 15)
    sim.run_for(0.5)
    sim.stop_keep_alive()


def _leg_name(r):
    return r.model["legs"][LEG]["name"]


def _lost(r):
    """(t of the leak, t at which the sensor of the foot was reported as not trusted or None)."""
    t0 = r.injected("hose of foot")
    t0 = t0[0] if t0 else None
    lost = [t / 1e6 for t, leg, trusted in r.sense.trust_changes() if leg == LEG and not trusted and (t0 is None or t / 1e6 >= t0)]
    return t0, (lost[0] if lost else None)


@check("leak-found", "feet", "The sensor of the leaking foot is reported as not trusted within 1 s")
def leak_found(r):
    t0, lost = _lost(r)
    if t0 is None:
        return bad("the hose never leaked")
    if lost is None:
        return bad("the hose of foot %s leaks from %.3f s and the sensor is never reported as not trusted" % (_leg_name(r), t0), t=t0)
    return (ok if lost - t0 <= FOUND_WITHIN_S else bad)(
        "the hose of foot %s leaks from %.3f s, the sensor is reported as not trusted %.3f s later (asked: %.1f s)"
        % (_leg_name(r), t0, lost - t0, FOUND_WITHIN_S), t=lost)


@check("touch-from-servos", "feet", "From then on the touch of that foot is the load of its servos")
def touch_from_servos(r):
    t0, lost = _lost(r)
    if lost is None:
        return bad("the sensor was never reported as not trusted")
    rows = [x for x in r.sense.ticks if x[0] / 1e6 >= lost + 0.01]
    off = [x for x in rows if (x[2] >> LEG & 1) != (x[8] >> LEG & 1)]
    carried = [x for x in rows if x[2] >> LEG & 1]
    if off:
        return bad("%d of %d steps with the sensed touch not the one of the servos, the first at %.3f s" % (len(off), len(rows), off[0][0] / 1e6), t=off[0][0] / 1e6)
    if not carried:
        return bad("the foot never touches after the leak")
    pr = [f["pressure"][LEG] for f in r.sense.frames if f["t_us"] / 1e6 >= lost + 0.01 and f["touch"][LEG]]
    low = sum(p < r.model["feet"]["touch_on"] for p in pr)
    return (ok if low > 0 else bad)("the sensed touch is the servos' in all %d steps from %.3f s; in %d of %d frames with touch the pressure was under the touch threshold"
                                    % (len(rows), lost, low, len(pr)), t=lost)


@check("others-trusted", "feet", "The other seven sensors are never doubted")
def others_trusted(r):
    other = [(t / 1e6, leg) for t, leg, trusted in r.sense.trust_changes() if leg != LEG]
    if other:
        return bad("the sensor of foot %s is doubted at %.3f s" % (r.model["legs"][other[0][1]]["name"], other[0][0]), t=other[0][0])
    return ok("no change of trust for the seven other feet")


@check("no-fault", "safety", "The body raises no fault")
def no_fault(r):
    ev = [e for e in r.timeline if e["what"].startswith("event: ") and e["what"][7:].split()[0] in FAULT_EVENTS]
    if ev or "fault" in {s for _t, s in r.state_changes()}:
        return bad("a fault: %s" % (ev[0]["what"] if ev else "state fault"), t=ev[0]["t"] if ev else None)
    return ok("no fault event, the state is never `fault`")


@check("covers-distance", "gait", "The body advances at least 1 m")
def covers_distance(r):
    t0, t1 = walk_window(r)
    if t0 is None:
        return bad("the body never walked", t=r.duration)
    p = [st.pose for tt, st, _v, _a in r.frames]
    ts = [tt for tt, st, _v, _a in r.frames]
    i0, i1 = max(i for i, t in enumerate(ts) if t <= t0 * 1e6), max(i for i, t in enumerate(ts) if t <= t1 * 1e6)
    c, s = math.cos(p[i0][3]), math.sin(p[i0][3])
    along = ((p[i1][0] - p[i0][0]) * c + (p[i1][1] - p[i0][1]) * s) / 1000.0
    return (ok if along >= DISTANCE_M else bad)("advanced %.3f m along its heading (walking from %.2f to %.2f s)" % (along, t0, t1), t=t1)


CHECKS = [leak_found, touch_from_servos, others_trusted, no_fault, covers_distance, no_tip, joints_in_limits, bus_clean, no_overrun, ends_at_rest]
