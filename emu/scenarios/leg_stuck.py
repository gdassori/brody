"""leg_stuck: the body stands, then the three servos of one leg (R1) stop answering at once and hold their angles. The
body raises a bus fault and lowers itself where its feet are; the stuck leg cannot take its foot out of the way (its femur
and its tibia do not answer), so the body turns about that foot while the others give way. This is the case the legs cannot
make safe by themselves: the smallest margin and the fewest points on the floor from the fault to the torque off are
REPORTED (status skip), for the people who decide what else to do. What is asked: a fault, the body ends in `fault` with
the torque off, and it recovers when the leg is back. Whether the floor raises a `tips` event is REPORTED too: with the leg
rigid the body hangs on that foot and, when the torque goes off, falls onto its belly about it (one tip in the first floor);
the legs cannot prevent it."""
import floor
from scenario import bad, check, ok, skip
from scenarios import servo_silent as ss
from scenarios.common import joints_in_limits, no_overrun

NAME = "leg_stuck"
DESCRIPTION = "the three servos of a leg of the standing body stop answering and hold"
LEG = 1                    # R1, bus B
DETECT_WITHIN_S = ss.DETECT_WITHIN_S


def script(sim):
    sim.leg_servos = list(sim.model["legs"][LEG]["servos"])
    sim.silent = sim.leg_servos[1]       # the helpers of servo_silent want one servo: the femur
    sim.keep_alive()
    sim.send("stand")
    sim.wait_state("standing", 15)
    sim.run_for(1.5)
    for s in sim.leg_servos:
        sim.silence(s)
    sim.wait_state("fault", 15)
    sim.run_for(1.0)
    sim.send("sit")                      # the cause is still there
    sim.run_for(0.5)
    for s in sim.leg_servos:
        sim.unsilence(s)
    sim.run_for(1.0)
    sim.send("sit")
    sim.wait_state("rest", 15)
    sim.run_for(0.5)
    sim.send("stand")
    sim.wait_state("standing", 15)
    sim.run_for(1.5)
    sim.send("sit")
    sim.wait_state("rest", 15)
    sim.run_for(0.5)
    sim.stop_keep_alive()


@check("fault-detected", "safety", "The silent leg is a bus fault within 100 ms")
def fault_detected(r):
    t0 = r.injected("silent")[0]
    hit = [e for e in r.timeline if e["t"] >= t0 and e["what"].startswith("event: bus_fault")]
    if not hit:
        return bad("the leg went silent at %.3f s and no bus fault follows" % t0, t=t0)
    dt = hit[0]["t"] - t0
    named = hit[0]["what"]
    good = dt <= DETECT_WITHIN_S and any("servo %d on bus" % s in named for s in r.sim.leg_servos)
    return (ok if good else bad)("servos %s silent at %.3f s, the fault is in the timeline %.0f ms later: %s" % (
        r.sim.leg_servos, t0, dt * 1000, named), t=hit[0]["t"])


@check("ends-in-fault", "body", "The body ends in `fault` with the torque off")
def ends_in_fault(r):
    t0 = r.injected("silent")[0]
    t_fault = r.first_time("fault", t0)
    if t_fault is None:
        return bad("states after %.3f s: %s" % (t0, ", ".join(s for t, s in r.state_changes() if t >= t0)), t=t0)
    torque = r.series("torque")[round(t_fault * 20) + 2]
    return (ok if not torque else bad)("in `fault` from %.2f s, torque %s" % (t_fault, "on" if torque else "off"), t=t_fault)


@check("stuck-leg-margin", "stability", "REPORT: the smallest margin and the fewest points on the floor from the fault to the torque off")
def stuck_leg_margin(r):
    t_from, t_off = ss._until_torque_off(r)     # from the instant the servos went silent, as for servo_silent
    torque = r.series("torque")
    rows = r.tick_rows(t_from, t_off)
    low = min(rows, key=lambda x: x[3])
    pts = [(int(st.touch_feet.sum() + st.touch_corners.sum()), t) for t, st in r.frame_rows(t_from, t_off) if torque[round(t * 20)]]
    few = min(pts) if pts else (0, t_from)
    slips = [e for e in r.sim.floor_events if e[2] == "feet" and t_from <= e[0] / 1e6 <= t_off]
    tips = [e[0] / 1e6 for e in r.sim.floor_events if "tips" in e[1] and t_from <= e[0] / 1e6 <= t_off + 0.1]
    return skip("not judged (the legs cannot make this safe: femur and tibia of one leg do not answer). From %.2f s to the torque off "
                "at %.2f s: smallest margin %.1f mm at %.3f s (gate A wants %g), fewest points on the floor %d at %.2f s (wants %d), "
                "%d slip events of a foot, %d `tips` events of the floor%s" % (
                    t_from, t_off, low[3], low[0] / 1e6, ss.MARGIN_MIN_MM, few[0], few[1], ss.POINTS_MIN, len(slips), len(tips),
                    " (at %s s)" % ", ".join("%.2f" % t for t in tips) if tips else ""))


@check("recovers", "body", "After the leg is back the body stands at the standing height again and ends at rest")
def recovers(r):
    return ss.recovers.fn(r)


CHECKS = [fault_detected, ends_in_fault, stuck_leg_margin, recovers, joints_in_limits, no_overrun]
