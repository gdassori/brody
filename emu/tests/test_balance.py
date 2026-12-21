"""Balance from the senses on the emulated body (task 2.19): the ramp of the first floor, the hand that turns the body over,
the turned-over fault, the levelling and the stale inertial sensor. The floor is the quasi-static one: it has no dynamics."""
import math
import pathlib
import sys

import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import floor as floor_mod  # noqa: E402
from scenario import Sim  # noqa: E402

DEG = math.pi / 180.0


def stand(sim, hold_s=0.0):
    sim.keep_alive()
    sim.run_for(0.5)
    sim.send("stand")
    assert sim.wait_state("standing", 15)
    sim.run_for(hold_s)


def level_state():
    fl = floor_mod.QuasiStaticFloor()
    q = np.array(_standing_angles())
    return fl, q


def _standing_angles():
    import brodylib as bl
    lib = bl.load()
    return list(bl.sequence_goals(bl.sequence_duration(lib), lib))


# --- the floor ----------------------------------------------------------------------------------------------

def test_a_level_floor_is_what_it_was():
    fl, q = level_state()
    a = fl.step(q)
    fl.set_ramp(0.0)
    b = fl.step(q)
    assert np.array_equal(a.pose, b.pose) and np.array_equal(a.foot_force, b.foot_force)
    assert a.att == (float(a.pose[5]), float(a.pose[4]))


@pytest.mark.parametrize("deg,axis", [(10.0, 0.0), (10.0, 90.0), (10.0, 30.0), (-8.0, 200.0)])
def test_a_ramp_tilts_gravity_and_the_weight_is_carried(deg, axis):
    fl, q = level_state()
    level = fl.step(q)
    fl.set_ramp(deg * DEG, axis * DEG)
    st = fl.step(q)
    # the body lies in the plane of the floor, as before: its pose against the floor hardly changes (the feet carry the normal part
    # of the weight only, so they give a little less: 1.5 % of a millimetre; and the part along the plane tilts it a few hundredths of a degree)
    assert abs(st.pose[2] - level.pose[2]) < 0.05 and np.allclose(st.pose[3:], level.pose[3:], atol=1e-3)
    # the feet carry the part of the weight that is normal to the plane; the rest is pulled along it
    assert st.foot_force.sum() + st.corner_force.sum() == pytest.approx(st.weight * math.cos(deg * DEG), rel=1e-6)
    # the inertial sensor reads the attitude against true vertical: the tilt is the angle of the ramp
    tilt = math.degrees(math.acos(math.cos(st.att[0]) * math.cos(st.att[1])))
    assert tilt == pytest.approx(abs(deg), abs=0.1)
    # the side that rises is the +y side for the axis at 0
    if axis == 0.0 and deg > 0:
        assert st.att[0] > 0.17 and abs(st.att[1]) < 1e-3   # a positive roll lifts the left side (the pitch: the body leans a hair under its own load)
    # the weight is on the downhill feet: more on the lower side
    up = fl.up_f
    downhill = -up[:2]
    s = st.feet[:, :2] @ downhill
    low, high = st.foot_force[s > np.median(s)].sum(), st.foot_force[s < np.median(s)].sum()
    assert low > high
    assert st.margin > 20.0


def test_a_hand_holds_the_body_in_the_air():
    fl, q = level_state()
    before = fl.step(q)
    fl.hold_pose(120 * DEG, 10 * DEG)
    st = fl.step(q)
    assert st.att == pytest.approx((120 * DEG, 10 * DEG))
    assert st.foot_force.sum() == 0 and not st.touch_feet.any() and not st.touch_corners.any()
    assert not st.tipped and st.slipped == ()
    assert np.all(st.joint_torque == 0.0)
    fl.release()
    after = fl.step(q)
    assert np.allclose(after.pose, before.pose, atol=1e-6) and not after.tipped and after.slipped == ()


# --- the emulated body --------------------------------------------------------------------------------------

def test_the_body_levels_itself_on_a_ramp_and_holds_it():
    sim = Sim(seed=3)
    sim.set_ramp(10.0, 30.0)
    stand(sim, 6.0)
    tilt0 = math.hypot(*sim.last.att)
    s = sim.world.body.senses()
    assert max(abs(s.roll_rad), abs(s.pitch_rad)) < 2 * DEG
    sim.run_for(5.0)
    s = sim.world.body.senses()
    assert max(abs(s.roll_rad), abs(s.pitch_rad)) < 2 * DEG
    assert max(abs(sim.last.att[0]), abs(sim.last.att[1])) < 2.5 * DEG
    assert sim.world.state() == "standing" and not sim.world.events()
    # the pose of the body against the floor is turned the other way, by about the slope
    assert math.degrees(math.hypot(sim.last.pose[4], sim.last.pose[5])) == pytest.approx(10.0, abs=2.0)
    assert tilt0 < 2.5 * DEG


def test_the_body_stands_level_on_a_level_floor_and_does_not_move_its_pose():
    sim = Sim(seed=3)
    stand(sim, 4.0)
    assert abs(sim.last.pose[4]) < 0.5 * DEG and abs(sim.last.pose[5]) < 0.5 * DEG


def test_turned_over_is_a_fault_and_clears_when_level():
    sim = Sim(seed=3)
    stand(sim, 1.0)
    t0 = sim.world.clock.now
    sim.turn_over(100.0, 0.0)
    assert sim.wait_until(lambda w: not any(sv.torque_on for sv in w.servos.values()), 2.0)
    assert (sim.world.clock.now - t0) / 1e6 <= 0.5
    assert sim.world.state() == "fault"
    assert [e["event"] for e in sim.world.events()] == ["tipped"]
    sim.send("sit")
    sim.run_for(0.5)
    assert sim.world.state() == "fault" and sim.world.events("sit_refused")
    sim.put_back()
    sim.run_for(1.0)
    sim.send("sit")
    assert sim.wait_state("rest", 5)
    sim.send("stand")
    assert sim.wait_state("standing", 15)


def test_a_turn_over_shorter_than_the_time_is_not_a_fault():
    sim = Sim(seed=3)
    stand(sim, 1.0)
    sim.turn_over(100.0, 0.0)
    sim.run_for(0.1)
    sim.put_back()
    sim.run_for(1.0)
    assert sim.world.state() == "standing" and not sim.world.events()


def test_a_sensor_that_stops_is_reported_and_is_not_a_turned_over_body():
    sim = Sim(seed=3)
    stand(sim, 1.0)
    sim.world.stop_imu()
    sim.turn_over(100.0, 0.0)          # the body is turned, the sensor does not say
    sim.run_for(3.0)
    assert sim.world.state() == "standing"
    names = [e["event"] for e in sim.world.events()]
    assert names.count("imu_stale") == 1 and "tipped" not in names
    # held in the air, no foot touches: that is reported too, with the legs told nothing of it
    assert set(names) <= {"imu_stale", "foot_no_floor"}
    # the sensor comes back: it says what it sees
    sim.world.start_imu()
    assert sim.wait_state("fault", 2.0)
    assert sim.world.events("tipped")


def test_the_levelling_does_not_start_with_no_sensor():
    sim = Sim(seed=3)
    sim.set_ramp(10.0, 0.0)
    sim.world.stop_imu()
    stand(sim, 6.0)
    # no reading at all: the pose stays what was asked
    assert abs(sim.last.pose[5]) < 0.5 * DEG
