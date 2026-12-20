"""Checks that the scenarios of walking share (walk_2m, turn_360)."""
import floor
from scenario import bad, check, ok

GATE_A_MARGIN_MM = 20.0


def walk_window(r):
    """(t0, t1): from the first twist that moves the body to the instant the body is `standing` again after it."""
    t0 = None
    for e in r.timeline:
        w = e["what"]
        if w.startswith("command: twist") and " 0 " not in (w + " ") and not w.endswith(" 0"):
            t0 = e["t"]
            break
    if t0 is None:
        return None, None
    t1 = r.first_time("standing", after=t0 + 1.0)
    return t0, (t1 if t1 is not None else r.duration)


def pose_at(r, t):
    """The pose of the latest kept frame at or before t."""
    return [st for tt, st, _v, _a in r.frames if tt <= t * 1e6][-1].pose


@check("no-tip", "stability", "The floor raises no tips event")
def no_tip(r):
    tips = [e for e in r.sim.floor_events if e[2] == "stability"]
    return bad("the body tips at %.3f s" % (tips[0][0] / 1e6), t=tips[0][0] / 1e6) if tips else ok("no tips event")


@check("feet-slip", "feet", "No foot that carries weight scrubs past the threshold")
def feet_slip(r):
    worst = max(r.ticks, key=lambda x: x[2])
    slips = [e for e in r.sim.floor_events if e[2] == "feet"]
    detail = "largest scrub %.2f mm against %.1f, %d slip events" % (worst[2], floor.SLIP_THRESHOLD, len(slips))
    if worst[2] > floor.SLIP_THRESHOLD or slips:
        return bad(detail, t=(slips[0][0] if slips else worst[0]) / 1e6)
    return ok(detail)


@check("stability", "stability", "The centre of mass stays inside the polygon")
def stability(r):
    t0, t1 = walk_window(r)
    rows = [x for x in r.ticks if t0 is None or t0 * 1e6 <= x[0] <= t1 * 1e6]
    low = min(rows, key=lambda x: x[3])
    detail = "smallest margin over the walk %.1f mm at %.3f s (gate A asks for %d mm: %s)" % (
        low[3], low[0] / 1e6, GATE_A_MARGIN_MM, "above it" if low[3] >= GATE_A_MARGIN_MM else "below it, to be judged on the second floor")
    return (ok if low[3] > 0 else bad)(detail, t=low[0] / 1e6)


@check("bus-clean", "bus", "No failed packet")
def bus_clean(r):
    f = {n: r.series("failed_packets", bus=n)[-1] for n in "AB"}
    return (ok if not any(f.values()) else bad)("failed packets: A %d, B %d" % (f["A"], f["B"]))


@check("ends-at-rest", "body", "The body ends on its belly, torque and power off")
def ends_at_rest(r):
    t = r.duration
    st = next(s for tt, s in r.frame_rows(t, t))
    i = round(t * 1000 / 50)
    torque, power = r.series("torque")[i], r.series("power")[i]
    final = r.state_at(t)
    good = st.belly_touching and abs(st.pose[2]) <= 1.0 and not torque and not power and final == "rest"
    return (ok if good else bad)("at %.2f s, state %s: belly at %.1f mm, torque %s, power %s" % (
        t, final, st.pose[2], "on" if torque else "off", "on" if power else "off"), t=t)
