"""stand_sit: at rest, stand, stand for a few seconds, sit, at rest."""
import floor
from scenario import bad, check, ok, skip
from scenarios.common import joints_in_limits, no_overrun

NAME = "stand_sit"
DESCRIPTION = "the body stands up, stands for 3 s and sits down"
STAND_FOR_S = 3.0
HEIGHT_TOL_MM = 2.0


def script(sim):
    sim.keep_alive()  # a server that is there: a hello now and every second
    sim.run_for(0.5)
    sim.send("stand")
    sim.wait_state("standing", 15)
    sim.run_for(STAND_FOR_S)
    sim.send("sit")
    sim.wait_state("rest", 15)
    sim.run_for(0.5)
    sim.stop_keep_alive()


def _standing_frames(r):
    t0 = r.first_time("standing")
    t1 = r.first_time("sitting down")
    if t0 is None or t1 is None:
        return None, None, []
    return t0, t1, r.frame_rows(t0 + 0.5, t1)


def _belly_rest(r, t):
    """Frame at t: the belly on the floor with the torque off and the power off."""
    st = next(s for tt, s in r.frame_rows(t, t))
    i = round(t * 1000 / 50)
    torque, power = r.series("torque")[i], r.series("power")[i]
    z = st.pose[2]
    good = st.belly_touching and abs(z) <= 1.0 and not torque and not power
    return good, "belly at %.1f mm, torque %s, power %s" % (z, "on" if torque else "off", "on" if power else "off")


@check("starts-on-belly", "body", "The body starts on its belly with the torque off")
def starts_on_belly(r):
    good, what = _belly_rest(r, 0.0)
    return (ok if good else bad)("at 0.00 s: " + what, t=0.0)


@check("stands-up", "body", "The body stands at the standing height on eight feet")
def stands_up(r):
    t0, t1, rows = _standing_frames(r)
    if not rows:
        return bad("the body never reached `standing`", t=r.duration)
    want = r.model["body"]["underside_standing"]
    worst = max(rows, key=lambda x: abs(x[1].pose[2] - want))
    err = abs(worst[1].pose[2] - want)
    feet = min(int(st.touch_feet.sum()) for _, st in rows)
    detail = "belly %.1f mm against %.1f (worst error %.1f mm), at least %d feet down, standing from %.2f s" % (
        worst[1].pose[2], want, err, feet, t0)
    return (ok if err <= HEIGHT_TOL_MM and feet == 8 else bad)(detail, t=worst[0] if err > HEIGHT_TOL_MM else t0)


@check("no-scrub", "feet", "No foot scrubs while it carries weight")
def no_scrub(r):
    worst = max(r.ticks, key=lambda x: x[2])
    slips = [e for e in r.sim.floor_events if e[2] == "feet"]
    detail = "largest scrub %.2f mm against %.1f, %d slips" % (worst[2], floor.SLIP_THRESHOLD, len(slips))
    if worst[2] > floor.SLIP_THRESHOLD or slips:
        return bad(detail, t=(slips[0][0] if slips else worst[0]) / 1e6)
    return ok(detail)


@check("no-tip", "stability", "The floor raises no tips event")
def no_tip(r):
    tips = [e for e in r.sim.floor_events if e[2] == "stability"]
    return bad("the body tips at %.3f s" % (tips[0][0] / 1e6), t=tips[0][0] / 1e6) if tips else ok("no tips event")


@check("stability", "stability", "The centre of mass stays inside the polygon")
def stability(r):
    low = min(r.ticks, key=lambda x: x[3])
    detail = "smallest margin %.1f mm at %.3f s" % (low[3], low[0] / 1e6)
    return (ok if low[3] > 0 else bad)(detail, t=low[0] / 1e6)


@check("femur-load", "servo", "The femur servos carry the weight while standing")
def femur_load(r):
    t0, t1, _rows = _standing_frames(r)
    if t0 is None:
        return skip("the body never stood")
    i0, i1 = round((t0 + 0.5) * 20), round(t1 * 20)
    loads = []
    for leg in r.model["legs"]:
        sid = leg["servos"][1]
        pts = r.series("load", servo=sid)[i0:i1]
        loads.append(sum(abs(x) for x in pts) / len(pts))
    low = min(loads)
    # a femur holds about 3 kg.cm of the 30 or so the servo can give (docs: 2.82 kg.cm of the first floor): over 3 %
    return (ok if low > 0.03 else bad)("mean load of a femur servo while standing: %.1f %% at the lowest, %.1f %% on average"
                                       % (low * 100, sum(loads) / len(loads) * 100), t=t0)


@check("ends-on-belly", "body", "The body ends on its belly, torque and power off")
def ends_on_belly(r):
    good, what = _belly_rest(r, r.duration)
    final = r.state_at(r.duration)
    return (ok if good and final == "rest" else bad)("at %.2f s, state %s: %s" % (r.duration, final, what), t=r.duration)


@check("bus-clean", "bus", "No failed packet")
def bus_clean(r):
    f = {n: r.series("failed_packets", bus=n)[-1] for n in "AB"}
    return (ok if not any(f.values()) else bad)("failed packets: A %d, B %d" % (f["A"], f["B"]))


CHECKS = [starts_on_belly, stands_up, joints_in_limits, no_scrub, no_tip, stability, femur_load, ends_on_belly,
          bus_clean, no_overrun]
