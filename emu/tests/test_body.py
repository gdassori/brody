"""The C body (body/) on the world of the emulator, with no floor: stand, sit, walk, the watchdogs, the faults,
the time of the control loop and the speed of the emulator (task 2.12)."""
import pathlib
import random
import sys
import time

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import brodylib as bl  # noqa: E402
import bus as bus_mod  # noqa: E402
import servo as servo_mod  # noqa: E402
import world as world_mod  # noqa: E402
from clock import Clock  # noqa: E402

US = 1_000_000
PERIOD_US = 20_000
STAND = bl.servo_steps(bl.sequence_goals(bl.sequence_duration()))
REST = bl.servo_steps(bl.sequence_goals(0.0))
# the body after a fault: belly on the floor, every foot where it was, at the standing reach (a normal sit ends at REST)
DOWN = bl.servo_steps(bl.sequence_goals(bl.sequence_duration() - 2.0))


def standing_world(**kw):
    w = world_mod.World(**kw)
    w.send("hello", version=1)
    w.keep_alive()
    w.send("stand")
    assert w.run_while(lambda w: w.state() == "standing", 15), w.state()
    return w


def off_by(w, target):
    return max(abs(s.position - target[sid]) for sid, s in w.servos.items())


def state_names(w):
    """The states of the `state` messages, a repeat (a change of `moving` only) taken once."""
    out = []
    for e in w.messages("out", "state"):
        if not out or out[-1] != e["state"]:
            out.append(e["state"])
    return out


def t_of(events, name):
    return [e["t_us"] for e in events if e.get("event") == name]


# --- stand and sit ----------------------------------------------------------------------------------
def test_stand_then_sit():
    w = world_mod.World()
    assert off_by(w, REST) == 0 and not w.hub.main
    w.send("hello", version=1)
    w.keep_alive()
    first_torque = []

    def watch(w):
        if not first_torque and any(s.torque_on for s in w.servos.values()):
            first_torque.append(w.clock.now)
        return w.state() == "standing"

    w.send("stand")
    assert w.run_while(watch, 15)
    power_on = [e["t_us"] for e in w.messages("power") if e["on"]]
    assert power_on and first_torque
    assert power_on[0] < first_torque[0], "the power goes on, then the torque"
    assert first_torque[0] - power_on[0] >= 100_000, "the servos are given the time to wake"
    assert off_by(w, STAND) <= 2, "standing angles"
    # nothing jumps: no servo moves more than a planned step between two samples
    pos = w.series["position"]
    worst = max(abs(b - a) for sid in pos for a, b in zip(pos[sid], pos[sid][1:]))
    print("\nlargest move of a servo in %d ms while standing up: %.0f steps" % (w.sample_us // 1000, worst))
    assert worst <= 120
    w.send("sit")
    assert w.run_while(lambda w: w.state() == "rest", 15)
    w.run_for(0.3)
    assert off_by(w, REST) <= 2, "back on its belly"
    assert not w.hub.main and all(not s.powered for s in w.servos.values()), "the power is off at rest"
    off = [e["t_us"] for e in w.messages("power") if not e["on"]][-1]
    # the torque-off write was on the wires before the power went off
    wire_a = w.wires["A"].packet_log
    writes = [e for (e, who, sent, _h, _d) in wire_a if who == "host" and sent[4:5] == b"\x83" and sent[5] == 40]
    assert writes and writes[-1] <= off
    assert state_names(w) == ["rest", "standing up", "standing", "sitting down", "rest"]


# --- walking and the watchdogs ----------------------------------------------------------------------
def test_twist_valid_for_half_a_second():
    w = standing_world()
    t0 = w.clock.now
    w.send("twist", vx_m_s=0.05)
    assert w.run_while(lambda w: w.state() == "walking", 1)
    assert w.run_while(lambda w: w.state() == "standing", 2)
    dt = w.clock.now - t0
    print("\ntwist to standing again: %.3f s" % (dt / US))
    assert 500_000 <= dt <= 500_000 + PERIOD_US


def test_a_new_twist_keeps_it_walking():
    w = standing_world()
    w.send("twist", vx_m_s=0.05)
    for k in range(1, 12):
        w.send_at(w.clock.now + k * 300_000, "twist", vx_m_s=0.05)
    w.run_for(3.5)
    assert w.state() == "walking"


def test_silent_server_sits_the_body_down():
    w = standing_world()
    w.stop_keep_alive()
    last = [e["t_us"] for e in w.messages("in")][-1]
    w.run_until(last + 5 * US - 20_000)
    assert w.state() == "standing" and not w.events("link_lost")
    assert w.run_while(lambda w: bool(w.events("link_lost")), 1)
    lost = w.events("link_lost")[0]["t_us"]
    assert 5 * US <= lost - last <= 5 * US + PERIOD_US
    assert w.run_while(lambda w: w.state() == "rest", 15)
    w.run_for(0.2)
    assert off_by(w, REST) <= 2 and not w.hub.main
    print("\nthe server went silent: link lost after %.3f s, at rest %.1f s later" % ((lost - last) / US, (w.clock.now - lost) / US))


def test_stop_ends_walking_at_once():
    w = standing_world()
    w.send("twist", vx_m_s=0.05)
    w.run_for(0.2)
    assert w.state() == "walking"
    w.send("stop")
    w.run_for(0.05)
    assert w.state() == "standing"


# --- faults -----------------------------------------------------------------------------------------
def fault_to_event(w, t_fault, name):
    ev = t_of(w.events(), name)
    assert ev, "no %s event" % name
    return ev[0] - t_fault


def test_a_silent_servo_is_a_bus_fault():
    w = standing_world()
    t_fault = w.clock.now + 1_000
    w.faults.silence(33)
    w.clock.run_until(t_fault)
    assert w.run_while(lambda w: w.state() == "fault", 15)
    delay = fault_to_event(w, w.faults.events[0][0], "bus_fault")
    print("\nservo 33 silent -> bus_fault event after %.1f ms" % (delay / 1000))
    assert delay <= 100_000
    assert [e for e in w.events("bus_fault")][0]["servo"] == 33
    assert state_names(w)[-3:] == ["standing", "sitting down", "fault"]
    # the others lay the body down all the same; the leg of the silent servo took its foot out of the way (the femur, here,
    # went up: the tibia of that leg is the silent one)
    w.run_for(0.2)
    assert all(abs(s.position - DOWN[sid]) <= 2 for sid, s in w.servos.items() if sid not in (31, 32, 33))
    assert w.servos[32].position > STAND[32] + 100 and abs(w.servos[33].position - STAND[33]) <= 2
    # sit is refused while the cause is there, and stays so
    w.send("sit")
    w.run_for(0.2)
    assert w.state() == "fault" and w.events("sit_refused")
    w.faults.unsilence(33)
    w.run_for(0.2)
    w.send("sit")
    w.run_for(0.1)
    assert w.state() == "fault", "the fault is cleared only after the servos have been well for a while"
    w.run_for(1.0)
    w.send("sit")
    assert w.run_while(lambda w: w.state() == "rest", 2)
    assert not w.hub.main


def test_a_hot_servo_is_a_servo_fault():
    w = standing_world()
    limit = w.model["servo"]["temperature_limit"]
    w.faults.temperature(52, limit)
    t_fault = w.faults.events[-1][0]
    assert w.run_while(lambda w: w.state() == "fault", 15)
    delay = fault_to_event(w, t_fault, "servo_fault")
    print("\nservo 52 at %.0f C -> servo_fault event after %.1f ms" % (limit, delay / 1000))
    assert delay <= 100_000
    assert w.events("servo_fault")[0]["servo"] == 52
    assert not w.events("bus_fault")
    w.faults.temperature(52, 30.0)
    w.run_for(1.0)
    w.send("sit")
    assert w.run_while(lambda w: w.state() == "rest", 2)


def test_a_leg_without_power_and_the_others_sit_down():
    w = standing_world()
    leg = 3  # R2: servos 41, 42, 43, on bus A
    w.blow_fuse(leg)
    t_fault = w.faults.events[-1][0]
    assert w.run_while(lambda w: w.state() == "fault", 15)
    delay = fault_to_event(w, t_fault, "bus_fault")
    print("\nleg R2 without power -> bus_fault event after %.1f ms" % (delay / 1000))
    assert delay <= 100_000
    assert w.events("bus_fault")[0]["servo"] in (41, 42, 43)
    w.run_for(0.3)
    dead = {41, 42, 43}
    assert all(abs(s.position - DOWN[sid]) <= 2 for sid, s in w.servos.items() if sid not in dead)
    assert all(abs(w.servos[sid].position - STAND[sid]) <= 2 for sid in dead)


def test_a_low_battery_sits_the_body_down():
    w = standing_world()
    w.faults.supply_voltage(9.0)
    assert w.run_while(lambda w: bool(w.events("battery_low")), 1)
    assert w.run_while(lambda w: w.state() == "rest", 15)


def test_noise_on_the_line_is_counted_and_not_a_fault():
    w = standing_world()
    w.faults.noise("A", 0.0002, rng=w.rng)
    w.faults.noise("B", 0.0002, rng=random.Random(11))
    w.run_for(30)
    failed = list(w.body.status().failed_packets)
    damaged = {n: wire.damaged_bytes for n, wire in w.wires.items()}
    print("\n30 s of noise at 1 byte in 5000: failed packets A, B = %s; damaged bytes %s" % (failed, damaged))
    assert sum(failed) >= 1 and sum(failed) < 1000
    assert not w.events("bus_fault") and not w.events("servo_fault")
    assert w.state() == "standing"
    assert all(s.torque_on for s in w.servos.values())


# --- time ---------------------------------------------------------------------------------------------
def test_control_loop_ticks_every_20_ms_for_a_minute():
    w = standing_world()
    t0 = w.clock.now
    w.run_for(60)
    st = w.body.status()
    assert st.overruns == 0
    for name, wire in w.wires.items():
        starts = [end - len(sent) * wire.byte_us for (end, who, sent, _h, _d) in wire.packet_log
                  if who == "host" and sent[4:5] == b"\x82" and end - len(sent) * wire.byte_us >= t0]
        gaps = {b - a for a, b in zip(starts, starts[1:])}
        assert gaps == {PERIOD_US}, (name, sorted(gaps)[:5])
        assert abs(len(starts) - 3000) <= 1
    tel = w.messages("out", "telemetry")[-1]
    ex = {n: w.exchange_us[n] for n in w.wires}
    print("\ncontrol cycle time per bus (first read byte to last write byte), as the body measured it: %s us; "
          "as counted on the wire: %s us; overruns %d; cycles %d" % (tel["cycle_us"], [ex["A"], ex["B"]], st.overruns, st.cycles))
    assert all(0 < c < PERIOD_US for c in tel["cycle_us"])
    # telemetry ten times a second
    stamps = [e["t_us"] for e in w.messages("out", "telemetry") if e["t_us"] >= t0]
    assert {b - a for a, b in zip(stamps, stamps[1:])} == {100_000}


def run_script(seed):
    w = world_mod.World(noise_seed=seed)
    w.send("hello", version=1)
    w.keep_alive()
    w.send("stand")
    w.faults.noise("A", 0.0005, rng=w.rng, at=1 * US)
    w.send_at(8 * US, "twist", vx_m_s=0.04)
    w.faults.silence(63, at=10 * US)
    w.run_for(14)
    return w


def test_two_runs_give_the_same_bytes():
    a, b = run_script(5), run_script(5)
    assert a.wire_bytes() == b.wire_bytes()
    assert a.all_timeline() == b.all_timeline()
    assert a.series == b.series
    assert a.wires["A"].damaged_bytes > 0
    c = run_script(6)
    assert c.wire_bytes() != a.wire_bytes()
    print("\ntwo runs: %d + %d bytes on the wires, identical" % tuple(len(v) for v in a.wire_bytes().values()))


def test_a_minute_of_emulated_time_takes_seconds():
    w = standing_world()
    t = time.process_time()
    w.run_for(60)
    real = time.process_time() - t
    print("\n60 s of emulated time (standing, every servo, both buses): %.1f s of real time" % real)
    assert real < 20


# --- the fast wire is the plain wire, faster -----------------------------------------------------------
def build_plain_or_fast(fast):
    clock = Clock()
    model = world_mod.model_mod.load()
    cls = world_mod.FastWire if fast else bus_mod.Wire
    wires = {n: cls(clock, model["bus"], n) for n in model["bus"]["names"]}
    servos = servo_mod.build_servos(clock, wires, model)
    return clock, wires, servos


def traffic(fast, noise):
    clock, wires, servos = build_plain_or_fast(fast)
    ids_a = world_mod.model_mod.load()["derived"]["buses"]["A"]
    wire = wires["A"]
    if noise:
        wire.set_noise(0.01, random.Random(3))
    servos[ids_a[2]].set_silent(True)
    host = wire.host
    pk = servo_mod.checksum

    def packet(body):
        return b"\xff\xff" + bytes(body) + bytes([pk(bytes(body))])

    def sync_read(ids):
        return packet([0xFE, len(ids) + 4, 0x82, 56, 8] + list(ids))

    def goals(ids, base):
        rows = []
        for i, sid in enumerate(ids):
            rows += [sid, 0, (base + 10 * i) & 0xFF, (base + 10 * i) >> 8, 0, 0, 0, 0]
        return packet([0xFE, len(rows) + 4, 0x83, 41, 7] + rows)

    for k in range(6):
        clock.schedule(k * 20_000, lambda k=k: host.write(sync_read(ids_a)))
        clock.schedule(k * 20_000 + 7_000, lambda k=k: host.write(goals(ids_a, 1000 + 20 * k)))
    # a collision: a servo and the host talk at once
    clock.schedule(130_000, lambda: wire.transmit(servos[ids_a[0]], packet([ids_a[0], 2, 0])))
    clock.schedule(130_020, lambda: host.write(sync_read(ids_a[:3])))
    clock.run_until(200_000)
    return wire.wire_bytes(), (wire.bytes, wire.damaged_bytes, wire.packets), {i: bytes(s.table) for i, s in servos.items()}, \
        wire.exchange_end()


@pytest.mark.parametrize("noise", [False, True])
def test_fast_wire_is_the_plain_wire(noise):
    plain, fast = traffic(False, noise), traffic(True, noise)
    assert plain[0] == fast[0]
    assert plain[1] == fast[1]
    assert plain[2] == fast[2]
    assert plain[3] == fast[3]
    assert plain[1][1] > 0 or not noise
