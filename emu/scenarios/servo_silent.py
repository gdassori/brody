"""servo_silent: the body stands, then one servo stops answering and holds its last angle (--param servo=N, default 22:
the femur of R1). The leg of that servo takes its foot off the floor with its joints that still answer (a silent femur: the
tibia opens; a silent tibia: the femur raises; a silent coxa: nothing special), then the body lowers itself on the others
and ends in `fault` with the torque off; a `sit` is refused while the fault is there; when the servo answers again and the
fault has cleared, `sit` leads to `rest`; then the body stands up and sits down again."""
import brodylib as bl
import floor
from scenario import bad, check, ok, skip
from scenarios.common import joints_in_limits, no_overrun

NAME = "servo_silent"
DESCRIPTION = "a servo of the standing body stops answering"
SERVO = 22                 # the default: the femur (2) of leg 2 of the model (R1, bus B); servo = 10 x leg + joint
DETECT_WITHIN_S = 0.1
REFUSE_WITHIN_S = 0.1
MARGIN_MIN_MM = 20.0       # the margin of gate A: the centre of mass this far inside the support polygon
POINTS_MIN = 4             # feet and belly corners on the floor
HEIGHT_TOL_MM = 2.0
RISE_TIME_S = 2.0          # [posture] rise_time: the sequence at its end minus this has the feet at the standing reach, belly down


def script(sim):
    sim.silent = int(sim.params.get("servo", SERVO))
    leg = next((l for l in sim.model["legs"] if sim.silent in l["servos"]), None)
    if leg is not None:
        sim.leg_servos = leg["servos"]
        sim.other_bus = "A" if leg["bus"] == "B" else "B"     # the bus without the silent servo: it must not fail a packet
    if leg is None:
        raise SystemExit("servo_silent: no servo %d (servo = 10 x leg + joint)" % sim.silent)
    sim.keep_alive()
    sim.send("stand")
    sim.wait_state("standing", 15)
    sim.run_for(1.5)
    sim.silence(sim.silent)
    sim.wait_state("fault", 15)
    sim.run_for(1.0)
    sim.send("sit")                      # the cause is still there
    sim.run_for(0.5)
    sim.unsilence(sim.silent)
    sim.run_for(1.0)                     # more than the 25 cycles the body wants to see the servo again
    sim.send("sit")
    sim.wait_state("rest", 15)
    sim.run_for(0.5)
    sim.send("stand")                    # the recovery: the feet are still where the fault left them
    sim.wait_state("standing", 15)
    sim.run_for(1.5)
    sim.send("sit")
    sim.wait_state("rest", 15)
    sim.run_for(0.5)
    sim.stop_keep_alive()


def _silent(r):
    return r.sim.silent, r.injected("silent")[0]


@check("fault-detected", "safety", "The silent servo is a fault within 100 ms")
def fault_detected(r):
    sid, t0 = _silent(r)
    want = "servo %d on bus" % sid
    hit = [e for e in r.timeline if e["t"] >= t0 and e["what"].startswith("event: bus_fault") and want in e["what"]]
    if not hit:
        return bad("servo %d went silent at %.3f s and no bus fault names it" % (sid, t0), t=t0)
    dt = hit[0]["t"] - t0
    return (ok if dt <= DETECT_WITHIN_S else bad)("servo %d silent at %.3f s, the fault is in the timeline %.0f ms later"
                                                  % (sid, t0, dt * 1000), t=hit[0]["t"])


@check("sits-then-fault", "body", "The body sits down and ends in fault with the torque off")
def sits_then_fault(r):
    sid, t0 = _silent(r)
    seq = [s for t, s in r.state_changes() if t >= t0][:2]
    t_fault = r.first_time("fault", t0)
    if seq != ["sitting down", "fault"] or t_fault is None:
        return bad("states after %.3f s: %s" % (t0, ", ".join(seq)), t=t0)
    i = round(t_fault * 20) + 2
    torque = r.series("torque")[i]
    return (ok if not torque else bad)("states after the fault of the servo: %s, in `fault` from %.2f s, torque %s"
                                       % (", ".join(seq), t_fault, "on" if torque else "off"), t=t_fault)


@check("others-answer", "bus", "The other servos kept answering")
def others_answer(r):
    sid, t0 = _silent(r)
    t_fault = r.first_time("fault", t0)
    if t_fault is None:
        return skip("the body never reached `fault`")
    down = bl.servo_steps(bl.sequence_goals(bl.sequence_duration() - RISE_TIME_S), r.world.lib)
    i = round(t_fault * 20)
    own = set(r.sim.leg_servos)    # the leg of the silent servo moved its foot out of the way on purpose
    off = max(abs(r.series("position", servo=s)[i] - down[s]) for s in down if s not in own)
    named = {e["servo"] for e in r.events("bus_fault")}
    a = r.series("failed_packets", bus=r.sim.other_bus)[-1]
    detail = "the %d servos of the other legs are %.1f steps from the pose of the belly down on feet at the standing reach when the body is in `fault`; faults name servo(s) %s; bus %s: %d failed packets" % (
        len(down) - len(own), off, sorted(named), r.sim.other_bus, a)
    return (ok if off <= 2 and named == {sid} and a == 0 else bad)(detail, t=t_fault)


def _until_torque_off(r):
    """(t0, t_off): the instant of the fault of the servo and the first instant after it with the torque off."""
    sid, t0 = _silent(r)
    torque = r.series("torque")
    for i, on in enumerate(torque):
        if i / 20.0 >= t0 and not on:
            return t0, i / 20.0
    return t0, r.duration


@check("safe-sit", "stability", "From the fault until the torque is off the body stays inside its support, on four points or more")
def safe_sit(r):
    t0, t_off = _until_torque_off(r)
    rows = r.tick_rows(t0, t_off)
    low = min(rows, key=lambda x: x[3])
    torque = r.series("torque")
    pts = [(int(st.touch_feet.sum() + st.touch_corners.sum()), t) for t, st in r.frame_rows(t0, t_off) if torque[round(t * 20)]]
    few = min(pts) if pts else (0, t0)
    detail = "from %.2f s to the torque off at %.2f s: smallest margin %.1f mm at %.3f s (gate A wants %g), fewest points on the floor %d at %.2f s (wants %d)" % (
        t0, t_off, low[3], low[0] / 1e6, MARGIN_MIN_MM, few[0], few[1], POINTS_MIN)
    good = low[3] >= MARGIN_MIN_MM and few[0] >= POINTS_MIN
    return (ok if good else bad)(detail, t=low[0] / 1e6 if low[3] < MARGIN_MIN_MM else few[1])


@check("sit-no-slip", "feet", "From the fault until the torque is off no foot that carries weight slips")
def sit_no_slip(r):
    t0, t_off = _until_torque_off(r)
    slips = [e for e in r.sim.floor_events if e[2] == "feet" and t0 <= e[0] / 1e6 <= t_off]
    worst = max(r.tick_rows(t0, t_off), key=lambda x: x[2])
    detail = "%d slip events and a largest scrub of a loaded foot of %.2f mm (slips above %.1f) between %.2f s and %.2f s" % (
        len(slips), worst[2], floor.SLIP_THRESHOLD, t0, t_off)
    good = not slips and worst[2] <= floor.SLIP_THRESHOLD
    return (ok if good else bad)(detail, t=(slips[0][0] if slips else worst[0]) / 1e6)


@check("sit-refused", "safety", "A sit sent while the fault is there is refused")
def sit_refused(r):
    sid, t0 = _silent(r)
    t_fault = r.first_time("fault", t0)
    asks = [e for e in r.world.messages("in", "sit") if t_fault is not None and e["t_us"] / 1e6 > t_fault]
    if not asks:
        return skip("no sit was sent while the body was in `fault`")
    t = asks[0]["t_us"] / 1e6
    refused = [e for e in r.events("sit_refused") if t <= e["t"] <= t + REFUSE_WITHIN_S]
    still = r.state_at(t + 0.2)
    return (ok if refused and still == "fault" else bad)("sit at %.3f s: %s, state after it: %s" % (
        t, "refused %.0f ms later" % ((refused[0]["t"] - t) * 1000) if refused else "no sit_refused event", still), t=t)


@check("clears-to-rest", "body", "When the servo is back and the fault is gone, sit leads to rest")
def clears_to_rest(r):
    sid, t0 = _silent(r)
    back = r.injected("answers again")
    t_rest = r.first_time("rest", back[0]) if back else None
    if t_rest is None:
        return bad("the body did not reach `rest` after the servo answered again", t=back[0] if back else t0)
    i = round(r.duration * 20)
    torque, power = r.series("torque")[i], r.series("power")[i]
    detail = "servo back at %.3f s, `rest` at %.3f s, at the end torque %s, power %s" % (
        back[0], t_rest, "on" if torque else "off", "on" if power else "off")
    return (ok if not torque and not power else bad)(detail, t=t_rest)


@check("recovers", "body", "After the fault the body stands at the standing height again and ends at rest")
def recovers(r):
    sid, t0 = _silent(r)
    back = r.injected("answers again")
    t_rest = r.first_time("rest", back[0]) if back else None
    t_up = r.first_time("standing", t_rest) if t_rest is not None else None
    if t_up is None:
        return bad("the body did not stand up again after the fault", t=t_rest if t_rest is not None else t0)
    t_down = r.first_time("sitting down", t_up)
    rows = r.frame_rows(t_up + 0.5, t_down) if t_down is not None else []
    if not rows:
        return bad("the body stood up again at %.2f s and did not sit down" % t_up, t=t_up)
    want = r.model["body"]["underside_standing"]
    worst = max(rows, key=lambda x: abs(x[1].pose[2] - want))
    err = abs(worst[1].pose[2] - want)
    feet = min(int(st.touch_feet.sum()) for _, st in rows)
    t_end = r.first_time("rest", t_down)
    i = round(r.duration * 20)
    torque = r.series("torque")[i]
    detail = "standing again from %.2f s: belly %.1f mm against %.1f, at least %d feet down; at rest from %s, torque %s at the end" % (
        t_up, worst[1].pose[2], want, feet, "%.2f s" % t_end if t_end is not None else "never", "on" if torque else "off")
    good = err <= HEIGHT_TOL_MM and feet == 8 and t_end is not None and not torque and r.state_at(r.duration) == "rest"
    return (ok if good else bad)(detail, t=t_up)


CHECKS = [fault_detected, sits_then_fault, others_answer, safe_sit, sit_no_slip, sit_refused, clears_to_rest, recovers,
          joints_in_limits, no_overrun]
