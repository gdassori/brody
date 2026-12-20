"""tipped: the body stands; the environment lifts it and turns it over (the pose of the body is forced: roll 120 degrees,
pitch 10); later it puts it back. The inertial sensor reads the attitude beyond 45 degrees for 0.2 s: the core raises a fault of its
own kind and the torque of every servo goes off within 0.5 s of the moment the limit was passed. A `sit` sent while it is
turned over is refused. After it is put back and told to, the body goes to `rest` and stands again.

What this does not show: the first floor has no dynamics, so nothing falls, rolls or swings: the pose is forced the
instant the script says so, and the floor gives the feet no load and the joints no torque while the body is held. A
reading of the sensor that is old is a second case (the tests of the core and of the emulated body), not this run."""
import math

from scenario import bad, check, ok, skip
from scenarios.common import joints_in_limits, no_overrun
from scenarios.stand_sit import bus_clean

NAME = "tipped"
DESCRIPTION = "the environment turns the standing body over and later puts it back: fault, torque off, rest, stand again"
ROLL_DEG = 120.0
PITCH_DEG = 10.0
LIMIT_DEG = 45.0
TORQUE_OFF_WITHIN_S = 0.5
HOLD_S = 3.0


def script(sim):
    sim.keep_alive()
    sim.run_for(0.5)
    sim.send("stand")
    sim.wait_state("standing", 15)
    sim.run_for(1.5)
    sim.t_turn = sim.now
    sim.turn_over(ROLL_DEG, PITCH_DEG)
    on = lambda w: any(s.torque_on for s in w.servos.values())
    sim.wait_until(lambda w: not on(w), 2.0)
    sim.t_torque_off = sim.now if not on(sim.world) else None
    sim.wait_state("fault", 2.0)
    sim.run_for(0.5)
    sim.t_sit_in_fault = sim.now
    sim.send("sit")                      # refused while it lasts
    sim.run_for(HOLD_S - 0.5)
    sim.send("stand")                    # refused too: the body is in a fault
    sim.run_for(0.2)
    sim.t_put_back = sim.now
    sim.put_back()
    sim.run_for(1.0)                     # level again, long enough for the clear time
    sim.t_told = sim.now
    sim.send("sit")
    sim.wait_state("rest", 5)
    sim.run_for(0.5)
    sim.send("stand")
    sim.wait_state("standing", 15)
    sim.run_for(1.5)
    sim.send("sit")
    sim.wait_state("rest", 15)
    sim.run_for(0.5)
    sim.stop_keep_alive()


@check("fault-raised", "safety", "The turned-over body is a fault of its own kind, reported once")
def fault_raised(r):
    t0 = r.sim.t_turn
    ev = [e for e in r.events("tipped")]
    if len(ev) != 1:
        return bad("%d `tipped` events" % len(ev), t=t0)
    dt = ev[0]["t"] - t0
    other = [e for e in r.events() if e["event"] in ("servo_fault", "bus_fault")]
    states = [m for m in r.world.messages("out", "state") if m["t_us"] / 1e6 >= t0 and m["state"] == "fault"]
    fault = states[0]["fault"] if states else None
    good = fault == "tipped" and dt <= TORQUE_OFF_WITHIN_S and not other
    return (ok if good else bad)("the turn at %.3f s, the event %.0f ms later, the state says fault `%s`, %d servo or bus faults" % (
        t0, dt * 1000, fault, len(other)), t=ev[0]["t"])


@check("torque-off", "safety", "The torque of every servo is off within 0.5 s of the moment the limit was passed")
def torque_off(r):
    t0, t1 = r.sim.t_turn, r.sim.t_torque_off
    if t1 is None:
        return bad("the torque of some servo is still on 2 s after the turn at %.3f s" % t0, t=t0)
    dt = t1 - t0
    return (ok if dt <= TORQUE_OFF_WITHIN_S else bad)("the attitude passes %g degrees at %.3f s; every servo has its torque off at %.3f s, %.0f ms later (limit %.0f)" % (
        LIMIT_DEG, t0, t1, dt * 1000, TORQUE_OFF_WITHIN_S * 1000), t=t1)


@check("state-fault", "safety", "The state is fault while it is turned over")
def state_fault(r):
    a, b = r.sim.t_turn + TORQUE_OFF_WITHIN_S, r.sim.t_put_back
    seen = {s for t, s in r.state_changes() if a <= t <= b}
    now = r.state_at(a), r.state_at(b)
    return (ok if now == ("fault", "fault") and seen <= {"fault"} else bad)("state at %.2f s: %s, at %.2f s: %s" % (a, now[0], b, now[1]), t=a)


@check("sit-refused", "safety", "A sit sent while it is turned over is refused")
def sit_refused(r):
    t0 = r.sim.t_sit_in_fault
    ev = [e for e in r.events("sit_refused") if t0 <= e["t"] <= t0 + 0.5]
    after = r.state_at(t0 + 0.5)
    return (ok if ev and after == "fault" else bad)("the sit at %.3f s: %d `sit_refused` events, the state stays %s" % (t0, len(ev), after), t=t0)


@check("held-turned-over", "body", "The floor shows the body turned over and put back")
def held(r):
    t0, t1 = r.sim.t_turn + 0.3, r.sim.t_put_back
    up = [st for t, st in r.frame_rows(t0, t1)]
    back = [st for t, st in r.frame_rows(r.sim.t_put_back + 0.5, r.sim.t_told)]
    if not up or not back:
        return bad("no frames", t=t0)
    roll_up = min(abs(float(st.att[0])) for st in up)
    roll_back = max(abs(float(st.att[0])) for st in back)
    good = math.degrees(roll_up) > LIMIT_DEG and math.degrees(roll_back) < 5.0
    return (ok if good else bad)("while held the roll is at least %.0f degrees, 0.5 s after it is put back at most %.1f degrees" % (
        math.degrees(roll_up), math.degrees(roll_back)), t=t0)


@check("recovers", "body", "After it is put back and told to, it reaches rest and stands again")
def recovers(r):
    t = r.sim.t_told
    rest = r.first_time("rest", after=t)
    stand = r.first_time("standing", after=rest) if rest is not None else None
    refused = [e for e in r.events("stand_refused") if e["t"] < r.sim.t_put_back]
    good = rest is not None and stand is not None
    return (ok if good else bad)("told at %.2f s; rest at %s s, standing again at %s s; the stand sent in the fault was %s" % (
        t, "%.2f" % rest if rest is not None else "never", "%.2f" % stand if stand is not None else "never",
        "refused" if refused else "not refused"), t=t)


@check("no-other-event", "safety", "The only events are the turned-over fault and the sit refused")
def no_other(r):
    names = [e["event"] for e in r.events()]
    extra = [n for n in names if n not in ("tipped", "sit_refused", "stand_refused")]
    return (bad if extra else ok)("events: %s" % (", ".join(names) or "none"), t=None)


CHECKS = [fault_raised, torque_off, state_fault, sit_refused, held, recovers, no_other, joints_in_limits, bus_clean, no_overrun]
