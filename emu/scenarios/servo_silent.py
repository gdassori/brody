"""servo_silent: the body stands, then one servo stops answering; it sits down and ends in `fault`; a `sit` is refused
while the fault is there; when the servo answers again and the fault has cleared, `sit` leads to `rest`."""
import brodylib as bl
from scenario import bad, check, ok, skip
from scenarios.common import joints_in_limits, no_overrun

NAME = "servo_silent"
DESCRIPTION = "a servo of the standing body stops answering"
LEG = 1                    # the second leg of the model (R1, bus B) ...
JOINT = 1                  # ... and its femur
DETECT_WITHIN_S = 0.1
REFUSE_WITHIN_S = 0.1


def script(sim):
    sim.silent = sim.model["legs"][LEG]["servos"][JOINT]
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
    seq = [s for t, s in r.state_changes() if t >= t0]
    t_fault = r.first_time("fault", t0)
    if seq[:2] != ["sitting down", "fault"] or t_fault is None:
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
    rest = bl.servo_steps(bl.sequence_goals(0.0), r.world.lib)
    i = round(t_fault * 20)
    off = max(abs(r.series("position", servo=s)[i] - rest[s]) for s in rest if s != sid)
    named = {e["servo"] for e in r.events("bus_fault")}
    a = r.series("failed_packets", bus="A")[-1]
    detail = "the 23 others are %.1f steps from the rest pose when the body is in `fault`; faults name servo(s) %s; bus A: %d failed packets" % (
        off, sorted(named), a)
    return (ok if off <= 2 and named == {sid} and a == 0 else bad)(detail, t=t_fault)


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


CHECKS = [fault_detected, sits_then_fault, others_answer, sit_refused, clears_to_rest, joints_in_limits, no_overrun]
