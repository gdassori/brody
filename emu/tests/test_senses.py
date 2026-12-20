"""The senses of the emulated body (task 2.18, part a): eight fake pressure sensors and an inertial sensor fed by the
floor, and what the C body makes of them (touch, centre of pressure, trust in a sensor, attitude). The walk is the
tetrapod at 5 cm/s for 20 s; the floor is the quasi-static floor, which has no dynamics (docs/emulation.md)."""
import math
import pathlib
import sys

import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import brodylib as bl  # noqa: E402
import world as world_mod  # noqa: E402
from clock import Clock  # noqa: E402
from scenario import Sim  # noqa: E402
from senses import FakeSenses  # noqa: E402

LOG_US = 5_000          # the floor steps every 5 ms; the log is taken at the same rate
WALK_S = 20.0
TOUCH_AGREE_S = 0.050   # the sensed touch agrees with the floor's within this at every touchdown and lift-off
COP_STAND_MM = 15.0
COP_WALK_MM = 30.0
ATTITUDE_DEG = 1.0


def drive(seed=1, walk_s=WALK_S, leak=None, leak_after_s=3.0, wave=False):
    """Stand 2 s, walk `walk_s`, stop. Returns (sim, rows, t_walk, t_leak): a row every 5 ms with the floor's touch
    and forces, what the body senses, and the servo contact of the body."""
    sim = Sim(seed=seed)
    w = sim.world
    rows = []

    def tick():
        st, s, cs = sim.last, w.body.senses(), w.body.status()
        rows.append(dict(t=w.clock.now / 1e6, state=w.state(), true_touch=[bool(x) for x in st.touch_feet],
                         touch=[bool(x) for x in s.touch], trusted=[bool(x) for x in s.trusted],
                         contact=[bool(x) for x in cs.contact], force=st.foot_force.copy(), feet=st.feet[:, :2].copy(),
                         pose=st.pose.copy(), cop=(s.cop_x_mm, s.cop_y_mm) if s.cop_valid else None,
                         roll=s.roll_rad, pitch=s.pitch_rad, p=list(s.pressure_kpa), sat=list(s.saturated),
                         feet_age=s.feet_age_us, imu_age=s.imu_age_us))
        w.clock.schedule(w.clock.now + LOG_US, tick)
    w.clock.schedule(w.clock.now + LOG_US, tick)
    sim.keep_alive()
    sim.run_for(0.5)
    if wave:
        assert w.body.set_gait(True)
    sim.send("stand")
    assert sim.wait_state("standing", 15)
    sim.run_for(2.0)
    t_walk = sim.now
    t_leak = None
    if leak is not None:
        t_leak = t_walk + leak_after_s
        w.leak_hose(leak, at=int(round(t_leak * 1e6)))
    t_end = sim.now + walk_s
    while sim.now < t_end:
        sim.send("twist", vx_m_s=0.05)
        sim.run_for(0.2)
    sim.send("twist", vx_m_s=0.0)
    assert sim.wait_state("standing", 15)
    sim.run_for(1.0)
    return sim, rows, t_walk, t_leak


def body_frame_cop(row):
    """The centre of pressure of the floor in the body frame (x forward, y left): the feet's forces over their places."""
    f = row["force"]
    yaw, c, s = row["pose"][3], math.cos(row["pose"][3]), math.sin(row["pose"][3])
    rel = row["feet"] - row["pose"][:2]
    bx, by = c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1]
    return (f * bx).sum() / f.sum(), (f * by).sum() / f.sum()


@pytest.fixture(scope="module")
def walk():
    return drive()


def transitions(rows, key, leg, after):
    return [(rows[k]["t"], rows[k][key][leg]) for k in range(1, len(rows))
            if rows[k]["t"] > after and rows[k][key][leg] != rows[k - 1][key][leg]]


def test_sensed_touch_agrees_with_the_floor(walk):
    _sim, rows, t_walk, _ = walk
    n, worst = 0, 0.0
    for leg in range(8):
        true_t, sensed_t = transitions(rows, "true_touch", leg, t_walk - 1.0), transitions(rows, "touch", leg, t_walk - 1.0)
        assert true_t, "the walk has no touchdown"
        for t, v in true_t:   # every touchdown and lift-off of the floor has the same one in the sensed touch, soon after
            later = [ts for ts, sv in sensed_t if sv == v and t <= ts <= t + 1.0]
            assert later, "foot %d: no sensed %s after %.3f s" % (leg, v, t)
            worst, n = max(worst, later[0] - t), n + 1
        for t, v in sensed_t:  # and every sensed one has a true one before it
            before = [ts for ts, tv in true_t if tv == v and ts <= t]
            assert before and t - before[-1] <= TOUCH_AGREE_S + 1e-9, "foot %d: sensed %s at %.3f s with no floor event" % (leg, v, t)
    print("touch: %d transitions, the sensed one follows within %.0f ms at most" % (n, worst * 1e3))
    assert n >= 100
    assert worst <= TOUCH_AGREE_S


def test_centre_of_pressure(walk):
    sim, rows, t_walk, _ = walk
    weight = sim.floor.weight
    stand, move = [], []
    for r in rows:
        if r["cop"] is None or r["force"].sum() < 0.99 * weight or r["t"] < 1.0:
            continue
        err = math.hypot(r["cop"][0] - body_frame_cop(r)[0], r["cop"][1] - body_frame_cop(r)[1])
        if r["state"] == "standing" and all(r["true_touch"]):
            stand.append(err)
        elif r["state"] == "walking":
            move.append(err)
    print("centre of pressure: standing %d samples, worst %.1f mm; walking %d samples, worst %.1f mm"
          % (len(stand), max(stand), len(move), max(move)))
    assert len(stand) > 200 and len(move) > 2000
    assert max(stand) <= COP_STAND_MM
    assert max(move) <= COP_WALK_MM
    walking = [r for r in rows if r["state"] == "walking" and r["t"] > t_walk]
    assert sum(r["cop"] is not None for r in walking) > 0.95 * len(walking)   # it is valid nearly all the time


def test_attitude_within_a_degree(walk):
    _sim, rows, *_ = walk
    worst = 0.0
    for r in rows:
        if r["t"] < 0.1:
            continue
        worst = max(worst, abs(r["roll"] - r["pose"][5]), abs(r["pitch"] - r["pose"][4]))
    print("attitude: worst error %.3f deg" % math.degrees(worst))
    assert math.degrees(worst) <= ATTITUDE_DEG


def test_pressure_is_the_air_share_of_the_load(walk):
    """The sensors read (1 - wall share) of the load over the area: the pressures of the standing body sum to that
    share of its weight (this fails if the fake sensor ignored the wall share)."""
    sim, rows, t_walk, _ = walk
    m = sim.model["feet"]
    standing = [r for r in rows if r["state"] == "standing" and all(r["true_touch"]) and t_walk - 1.5 < r["t"] < t_walk]
    assert len(standing) > 100
    est = [sum(r["p"]) * m["bulb_area"] * 0.1 / (1.0 - m["wall_share"]) for r in standing]   # N
    print("weight %.2f N, from the pressures %.2f N (mean)" % (sim.floor.weight, sum(est) / len(est)))
    assert abs(sum(est) / len(est) - sim.floor.weight) < 0.05 * sim.floor.weight


def test_no_sensor_loses_trust_in_a_healthy_walk(walk):
    _sim, rows, t_walk, _ = walk
    assert all(all(r["trusted"]) for r in rows if r["t"] > 0.3)


def test_ages_are_those_of_the_sample_rates(walk):
    sim, rows, *_ = walk
    feet_us, imu_us = 1e6 / sim.model["feet"]["sample_rate"], 1e6 / sim.model["imu"]["sample_rate"]
    late = [r for r in rows if r["t"] > 1.0]
    assert max(r["feet_age"] for r in late) <= feet_us + 1
    assert max(r["imu_age"] for r in late) <= imu_us + 1


def test_the_hose_leak():
    leg = 2
    sim, rows, t_walk, t_leak = drive(leak=leg, walk_s=12.0, leak_after_s=3.0)
    w = sim.world
    after = [r for r in rows if r["t"] >= t_leak]
    lost = next(r["t"] for r in after if not r["trusted"][leg])
    print("hose leak: the sensor is reported as not trusted %.2f s after the leak begins" % (lost - t_leak))
    assert lost - t_leak <= 1.0   # F11: the fall of the pressure is the sign, not the threshold (0.3 s when the leak begins in a stance)
    assert all(r["trusted"][leg] for r in rows if 0.3 < r["t"] < t_leak)
    assert all(all(r["trusted"][k] for k in range(8) if k != leg) for r in rows if r["t"] > 0.3)   # the other seven are never doubted
    # from then on the touch of that foot is the load of its servos, and it is not the pressure (which says "no")
    follow = [r for r in rows if r["t"] > lost + 0.05 and r["t"] < rows[-1]["t"] - 2.0 and r["state"] == "walking"]
    assert follow and all(r["touch"][leg] == r["contact"][leg] for r in follow)
    assert any(r["touch"][leg] and r["p"][leg] < 1.5 for r in follow)
    # the walk goes on: no fault, no event of a fault, back to standing
    assert "fault" not in {r["state"] for r in rows}
    assert not [e for e in w.events() if e["event"] in ("servo_fault", "bus_fault", "tipped", "edge", "battery_low")]
    assert sim.pose()[0] > 500.0   # it walked on: 12 s at 5 cm/s is 0.6 m
    assert any("hose of foot" in text for _t, text in w.faults.events)
    # the sensed touch of the leaking foot still agrees with the floor's within 50 ms at every touchdown and lift-off
    true_t, sensed_t = transitions(rows, "true_touch", leg, lost), transitions(rows, "touch", leg, lost)
    for t, v in sensed_t:
        before = [ts for ts, tv in true_t if tv == v and ts <= t]
        assert before and t - before[-1] <= TOUCH_AGREE_S + 1e-9


def test_same_seed_same_readings_and_another_seed_other_noise():
    def readings(seed):
        w = world_mod.World(noise_seed=seed, floor_state=lambda: fake_state())
        w.run_for(1.0)
        s = w.senses
        return list(s.foot_counts), s.foot_seq, (s.roll, s.pitch, s.yaw), list(s.rate), list(s.gravity)

    a, b, c = readings(5), readings(5), readings(6)
    assert a == b
    assert a[0] != c[0] and a[2] != c[2]
    assert a[1] == 40 and a[1] == c[1]   # 40 samples of the feet in a second, whatever the seed


def test_the_noise_is_a_stream_of_its_own():
    """Drawing the readings changes nothing else of a run: the bytes on the wires are those of a world with no senses."""
    def wires(with_senses):
        w = world_mod.World(noise_seed=3, floor_state=(lambda: fake_state()) if with_senses else None)
        w.send("hello", version=1)
        w.keep_alive()
        w.send("stand")
        w.run_for(4.0)
        return {n: [(t, h) for t, h in v] for n, v in w.wire_bytes().items()}
    assert wires(True) == wires(False)


class _State:
    def __init__(self, force, pose=(0, 0, 0, 0, 0, 0)):
        self.foot_force = np.array(force, dtype=float)
        self.pose = np.array(pose, dtype=float)


def fake_state(force=(4.0,) * 8, pose=(0, 0, 0, 0, 0, 0)):
    return _State(force, pose)


def test_the_end_of_the_scale():
    clock = Clock()
    force = [0.0, 1.0, 5.0, 100.0, 0.0, 0.0, 0.0, 0.0]
    fs = FakeSenses(clock, world_mod.model_mod.load(), 1, lambda: fake_state(force))
    clock.run_until(100_000)
    top = fs.max_counts
    assert fs.foot_counts[3] == top                     # 100 N: cut at 40 kPa
    assert fs.foot_counts[2] < top and fs.foot_counts[1] < fs.foot_counts[2]
    assert fs.foot_counts[0] < 0.1 * top                # no load: only its own offset and noise
    sense = bl.Sense()
    fs.fill(sense)
    assert sense.foot_counts[3] == top and sense.foot_seq == fs.foot_seq == 4


def test_a_hose_that_leaks_falls_to_zero_with_its_time_constant():
    clock = Clock()
    model = world_mod.model_mod.load()
    model["feet"].update(noise=0.0, drift=0.0)
    fs = FakeSenses(clock, model, 1, lambda: fake_state([4.0] * 8))
    fs.leak(2, at_us=1_000_000)
    clock.run_until(1_000_000)
    base = fs.foot_counts[2] - fs.offset[2] * model["feet"]["counts_per_kpa"]
    clock.run_until(1_500_000)   # one time constant (0.5 s): 1/e of the load, whatever it is
    got = fs.foot_counts[2] - fs.offset[2] * model["feet"]["counts_per_kpa"]
    assert abs(got / base - math.exp(-1.0)) < 0.01
    assert abs(fs.foot_counts[1] - fs.offset[1] * model["feet"]["counts_per_kpa"] - base) < 2   # the others do not leak
    clock.run_until(5_000_000)
    assert abs(fs.foot_counts[2] - fs.offset[2] * model["feet"]["counts_per_kpa"]) < 1000   # e^-8 of the load


def test_a_machine_with_no_sensors_has_none():
    w = world_mod.World()
    w.send("hello", version=1)
    w.run_for(1.0)
    assert w.senses is None
    assert w.body.senses().have == 0
    assert all(not e.get("pressure_kpa") for e in w.messages("out", "telemetry"))
    with pytest.raises(ValueError):
        w.leak_hose(0)


@pytest.mark.parametrize("wave", [False, True], ids=["tetrapod", "wave"])
def test_no_false_distrust_standing_up_walking_and_sitting_down(wave):
    """F11: the rule that finds a leak by the fall of the pressure never doubts a healthy sensor: 60 s of walking
    (the noise and the drift of the parameters), the touchdowns and lift-offs, the weight that shifts between feet
    (the tetrapod and the wave), standing up and sitting down; and four more seeds for 10 s."""
    runs = [(1, 60.0)] + [(seed, 10.0) for seed in (2, 3, 4, 5)]
    for seed, secs in runs:
        sim, rows, *_ = drive(seed=seed, walk_s=secs, wave=wave)
        assert all(all(r["trusted"]) for r in rows if r["t"] > 0.3), (wave, seed)
        sim.send("sit")
        assert sim.wait_state("rest", 15)
        assert all(all(s) for s in [list(sim.world.body.senses().trusted)]), (wave, seed)
        print("%s seed %d: %.0f s of walking, no sensor doubted" % ("wave" if wave else "tetrapod", seed, secs))


def test_a_leak_is_found_within_a_second_when_the_foot_carries():
    """F11: the leak begins at the first touchdown of the foot (it carries for the stance after it), tetrapod and wave,
    five seeds: the sensor is not trusted within a second and no other is doubted."""
    leg = 5
    for wave in (False, True):
        for seed in (1, 2, 3, 4, 5):
            sim = Sim(seed=seed)
            w = sim.world
            sim.keep_alive()
            sim.run_for(0.5)
            if wave:
                assert w.body.set_gait(True)
            sim.send("stand")
            assert sim.wait_state("standing", 15)
            sim.run_for(2.0)
            t_walk, down, t_leak, t_lost = sim.now, True, None, None
            while sim.now < t_walk + 14.0 and t_lost is None:
                sim.send("twist", vx_m_s=0.05)
                for _ in range(8):
                    sim.run_for(0.025)
                    d = bool(sim.last.touch_feet[leg])
                    if t_leak is None and sim.now > t_walk + 1.0 and d and not down:
                        w.leak_hose(leg)
                        t_leak = sim.now
                    down = d
                    trusted = list(w.body.senses().trusted)
                    if t_leak is not None and not trusted[leg] and t_lost is None:
                        t_lost = sim.now
                    assert all(trusted[k] for k in range(8) if k != leg)
            assert t_leak is not None and t_lost is not None, (wave, seed)
            print("%s seed %d: the sensor of the leaking foot is not trusted %.2f s after the leak begins" % ("wave" if wave else "tetrapod", seed, t_lost - t_leak))
            assert t_lost - t_leak <= 1.0, (wave, seed, t_lost - t_leak)
