"""The first floor (emu/floor.py): standing, rest, legs lifted, a leg that sags, tipping, the body that
advances and turns, the two kinematics, finite outputs, time. Run with `-s` to see the printed numbers."""
import math
import pathlib
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import brodylib  # noqa: E402
import floor as fl  # noqa: E402
import model as model_mod  # noqa: E402

M = model_mod.load()
LEG = M["leg"]
LIM = M["limits"]
LEG_NAMES = [s["name"] for s in M["legs"]]
BUS_A = [i for i, s in enumerate(M["legs"]) if s["bus"] == "A"]
G = fl.G


@pytest.fixture
def floor():
    return fl.QuasiStaticFloor(M)


def ik(floor, i, foot):
    """Angles of leg i that put the foot at `foot` (the core's frame), knee up: written here for the tests."""
    dx, dy = foot[0] - floor.mount[i, 0], foot[1] - floor.mount[i, 1]
    theta = math.atan2(dx, floor.side[i] * dy)
    coxa = (theta - floor.mount_angle[i] + math.pi) % (2 * math.pi) - math.pi
    u, v = math.hypot(dx, dy) - floor.l_coxa, foot[2]
    t = -math.acos((u * u + v * v - floor.l_femur ** 2 - floor.l_tibia ** 2) / (2 * floor.l_femur * floor.l_tibia))
    f = math.atan2(v, u) - math.atan2(floor.l_tibia * math.sin(t), floor.l_femur + floor.l_tibia * math.cos(t))
    return [coxa, f, t]


def feet_at(floor, reach, axis_height):
    out = []
    for i in range(floor.n_legs):
        a = floor.mount_angle[i]
        d = np.array([math.sin(a), floor.side[i] * math.cos(a)])
        out.append([*(floor.mount[i] + reach * d), -axis_height])
    return np.array(out)


def angles_for(floor, feet):
    return np.array([ik(floor, i, feet[i]) for i in range(floor.n_legs)]).reshape(-1)


def standing(floor):
    return feet_at(floor, LEG["foot_reach"], LEG["femur_axis_height"])


def settle(floor, angles, n=3):
    for _ in range(n):
        s = floor.step(angles)
    return s


def points_below(s):
    return min(s.legs[:, 3, 2].min(), s.corners[:, 2].min())


def test_standing(floor):
    feet = standing(floor)
    s = settle(floor, angles_for(floor, feet))
    print("\nstanding: z=%.3f mm roll=%.2e pitch=%.2e, margin %.1f mm" % (s.pose[2], s.pose[5], s.pose[4], s.margin))
    assert abs(s.pose[2] - M["body"]["underside_standing"]) < 0.1
    assert abs(s.pose[4]) < 1e-9 and abs(s.pose[5]) < 1e-9
    assert s.touch_feet.all() and not s.touch_corners.any() and s.events == ()
    assert abs(s.foot_force.sum() - s.weight) < 1e-6
    assert abs(s.weight - 3.46 * G) < 1e-9
    left, right = s.foot_force[0::2], s.foot_force[1::2]   # L1 R1 L2 R2 ...
    assert np.allclose(left, right, atol=1e-6)
    assert s.margin > 0
    # the torque on a femur joint against "Torque" of design.md: the weight share of a leg times the horizontal
    # distance from the femur axis to the foot (9 cm)
    design = M["mass"]["body"] + M["head"]["mass"] + 8 * (M["mass"]["coxa"] + M["mass"]["femur"] + M["mass"]["tibia"])
    design = design / 8 / 1000 * (LEG["foot_reach"] - LEG["coxa"]) / 10                    # kg.cm
    contact = []
    for i in range(8):
        reach = np.hypot(*(s.legs[i, 3, :2] - s.legs[i, 1, :2]))
        contact.append(s.foot_force[i] / G * reach / 10)
    femur = s.joint_torque[1::3]
    print("femur torque, kg.cm: design %.2f; the foot force alone %.2f (mean of 8, range %.2f to %.2f);"
          " with the weight of the leg's own parts %.2f (range %.2f to %.2f)"
          % (design, np.mean(contact), min(contact), max(contact), femur.mean(), femur.min(), femur.max()))
    print("  the whole leg is %.0f %% of the design number: the design leaves the weight of the leg out"
          % (100 * femur.mean() / design))
    assert abs(np.mean(contact) - design) < 0.2 * design
    assert np.all(femur > 0) and np.all(femur < design)       # the legs' own weight takes part of the load off the servo


def test_torque_is_the_virtual_work(floor):
    """The joint torque of a level standing body against the derivative of the potential energy, by finite
    differences: tau_j = (F dz_foot/dq_j - sum m g dz_part/dq_j) / 98.07 kg.cm (servo signs are +1)."""
    feet = standing(floor)
    q = angles_for(floor, feet)
    s = settle(floor, q)
    mass = np.array([M["mass"]["coxa"], M["mass"]["femur"], M["mass"]["tibia"]]) / 1000.0

    def zs(leg, qq):
        p = floor.leg_points(qq)[leg]
        return p[3, 2], np.array([(p[0, 2] + p[1, 2]) / 2, (p[1, 2] + p[2, 2]) / 2, (p[2, 2] + p[3, 2]) / 2])

    for leg in (0, 3, 6):
        for j in range(3):
            h = 1e-6
            qp, qm = q.copy(), q.copy()
            qp[3 * leg + j] += h
            qm[3 * leg + j] -= h
            zf_p, zc_p = zs(leg, qp)
            zf_m, zc_m = zs(leg, qm)
            w = s.foot_force[leg] * (zf_p - zf_m) / (2 * h) - G * float(mass @ (zc_p - zc_m)) / (2 * h)
            assert s.joint_torque[3 * leg + j] == pytest.approx(w / fl.KGCM_IN_NMM, abs=1e-6)


def test_centre_of_mass_is_the_masses(floor):
    q = angles_for(floor, standing(floor))
    s = settle(floor, q)
    pts = floor.leg_points(q) + [0, 0, floor.axis_above]
    parts = M["mass"]
    num = parts["body"] * np.array([0.0, 0.0, fl.BODY_COM_Z]) + M["head"]["mass"] * floor.head_body
    for i in range(8):
        num = num + parts["coxa"] * (pts[i, 0] + pts[i, 1]) / 2 + parts["femur"] * (pts[i, 1] + pts[i, 2]) / 2 \
            + parts["tibia"] * (pts[i, 2] + pts[i, 3]) / 2
    expect = num / 3460.0
    expect[2] += s.pose[2]
    print("centre of mass standing: x=%.2f z=%.2f mm" % (s.com[0], s.com[2]))
    assert np.allclose(s.com, expect, atol=1e-6)


def test_rest(floor):
    feet = feet_at(floor, LEG["rest_foot_reach"], LEG["rest_femur_axis_height"])
    s = floor.step(angles_for(floor, feet))
    carried = s.foot_force.sum() / s.weight
    print("\nrest: z=%.3f mm, belly touches=%s, the legs carry %.1f %% of the weight" % (s.pose[2], s.belly_touched, 100 * carried))
    assert abs(s.pose[2] - M["body"]["underside_rest"]) < 0.1 and s.corners[:, 2].max() < 1.0
    assert s.belly_touched and "the belly touches" in s.events
    assert s.touch_corners.all()
    assert carried < 0.15
    assert abs(s.foot_force.sum() + s.corner_force.sum() - s.weight) < 1e-6
    assert not floor.step(angles_for(floor, feet)).belly_touched   # an event, not a state


def test_four_legs_lifted(floor):
    feet = standing(floor)
    base = settle(floor, angles_for(floor, feet))
    up = feet.copy()
    up[BUS_A, 2] += LEG["foot_lift"]
    s = settle(floor, angles_for(floor, up))
    others = [i for i in range(8) if i not in BUS_A]
    print("\nfour legs lifted (%s): margin %.1f mm (standing: %.1f mm), the others carry %.1f N each (%.1f N)"
          % (",".join(LEG_NAMES[i] for i in BUS_A), s.margin, base.margin, s.foot_force[others].mean(), base.foot_force.mean()))
    assert not s.tipped and s.events == ()
    assert np.allclose(s.pose, base.pose, atol=1e-6)
    assert not s.touch_feet[BUS_A].any() and s.touch_feet[others].all()
    assert np.allclose(s.foot_force[BUS_A], 0)
    assert s.foot_force[others].sum() == pytest.approx(s.weight, abs=1e-6)
    assert s.margin > 0
    assert len(s.support) == 4


def test_leg_that_sags(floor):
    feet = standing(floor)
    base = settle(floor, angles_for(floor, feet))
    leg = 1                                                  # R1, the front right
    short = feet.copy()
    short[leg, 2] += 4.0                                     # 4 mm short of the floor
    s = settle(floor, angles_for(floor, short))
    others = [i for i in range(8) if i != leg]
    print("\nR1 short by 4 mm: tilt %.4f deg, R1 carries %.2f N (was %.2f), the others %.2f N on average (were %.2f)"
          % (math.degrees(max(abs(s.pose[4]), abs(s.pose[5]))), s.foot_force[leg], base.foot_force[leg],
             s.foot_force[others].mean(), base.foot_force[others].mean()))
    assert points_below(s) >= -1e-6
    assert not s.touch_feet[leg] and s.foot_force[leg] == 0
    assert s.foot_force.sum() == pytest.approx(s.weight, abs=1e-6)
    assert np.all(s.foot_force[others] > 0)
    # the load of R1 goes to the legs around it more than to the far ones
    shift = s.foot_force - base.foot_force
    assert shift[3] > shift[4] and shift[0] > shift[5]       # R2 and L1 against L3 and R3
    # within the give of the contact (1 mm) the leg still touches
    near = feet.copy()
    near[leg, 2] += 0.6
    t = settle(fl.QuasiStaticFloor(M), angles_for(floor, near))
    assert t.touch_feet[leg]
    # the other way, a leg a few mm long: the body rests on it and leans away from it
    long_ = feet.copy()
    long_[leg, 2] -= 4.0
    s2 = settle(fl.QuasiStaticFloor(M), angles_for(floor, long_))
    print("R1 long by 4 mm: roll %.3f pitch %.3f deg, R1 carries %.2f N, lowest point %.2e mm"
          % (math.degrees(s2.pose[5]), math.degrees(s2.pose[4]), s2.foot_force[leg], points_below(s2)))
    assert points_below(s2) >= -1e-6
    assert abs(s2.pose[5]) + abs(s2.pose[4]) > 1e-3
    assert s2.touch_feet[leg] and s2.foot_force.sum() == pytest.approx(s2.weight, abs=1e-6)
    assert np.hypot(s2.pose[5], s2.pose[4]) < math.radians(3)


def test_tipping(floor):
    feet = standing(floor)
    settle(floor, angles_for(floor, feet))
    right = [i for i, n in enumerate(LEG_NAMES) if n[0] == "R"]
    up = feet.copy()
    up[right, 2] += LEG["foot_lift"]
    before = floor.step(angles_for(floor, feet))
    s = floor.step(angles_for(floor, up))
    print("\ntipping (the four right legs lifted): tipped=%s events=%s, roll %.2f deg pitch %.2f deg, touching: feet %s corners %s, margin %.1f mm"
          % (s.tipped, s.events, math.degrees(s.pose[5]), math.degrees(s.pose[4]),
             [LEG_NAMES[i] for i in np.nonzero(s.touch_feet)[0]], list(np.nonzero(s.touch_corners)[0]), s.margin))
    assert s.tipped and "the body tips" in s.events
    assert points_below(s) >= -1e-6
    assert s.margin >= 0
    assert (s.touch_feet != before.touch_feet).any() or s.touch_corners.any()
    assert s.pose[5] > math.radians(3)                       # it fell towards the lifted (right) side: the left side rises, roll positive
    assert s.foot_force.sum() + s.corner_force.sum() == pytest.approx(s.weight, abs=1e-6)
    again = floor.step(angles_for(floor, up))
    assert not again.tipped                                  # it rests there


def advance(floor, targets_seq):
    s = None
    for feet in targets_seq:
        s = floor.step(angles_for(floor, feet))
    return s


def test_walking_on_the_spot_is_not_walking(floor):
    feet = standing(floor)
    settle(floor, angles_for(floor, feet))
    seq = []
    for k in range(1, 11):
        f = feet.copy()
        f[:, 0] -= k
        seq.append(f)
    worst, events = 0.0, []
    for f in seq:
        s = floor.step(angles_for(floor, f))
        worst = max(worst, s.scrub.max())
        events += list(s.events)
    print("\nfeet back by 10 mm: body x=%.4f y=%.4f yaw=%.2e, scrub at most %.2e mm" % (s.pose[0], s.pose[1], s.pose[3], worst))
    assert s.pose[0] == pytest.approx(10.0, abs=1e-6) and abs(s.pose[1]) < 1e-6 and abs(s.pose[3]) < 1e-9
    assert worst < 1e-6 and events == []
    assert abs(s.pose[2] - 60.0) < 0.1


def test_turning_on_the_spot(floor):
    feet = standing(floor)
    settle(floor, angles_for(floor, feet))
    alpha = math.radians(5.0)
    worst = 0.0
    for k in range(1, 11):
        a = -alpha * k / 10                                  # the feet turn the other way in the body frame
        c, sn = math.cos(a), math.sin(a)
        f = feet.copy()
        f[:, 0] = c * feet[:, 0] - sn * feet[:, 1]
        f[:, 1] = sn * feet[:, 0] + c * feet[:, 1]
        s = floor.step(angles_for(floor, f))
        worst = max(worst, s.scrub.max())
    print("\nfeet turned by 5 deg: body yaw %.4f deg, x=%.2e y=%.2e, scrub at most %.2e mm" % (math.degrees(s.pose[3]), s.pose[0], s.pose[1], worst))
    assert s.pose[3] == pytest.approx(alpha, abs=1e-8)
    assert abs(s.pose[0]) < 1e-6 and abs(s.pose[1]) < 1e-6 and worst < 1e-6


def test_feet_that_disagree_scrub(floor):
    feet = standing(floor)
    settle(floor, angles_for(floor, feet))
    events = []
    for k in range(1, 9):
        f = feet.copy()
        f[0, 0] -= 0.5 * k                                   # L1 goes back 4 mm; the seven others do not
        s = floor.step(angles_for(floor, f))
        events += [(k, e) for e in s.events]
    print("\nL1 4 mm against seven others: scrub of L1 at the end %.2f mm (the threshold is %.1f mm), events %s"
          % (s.scrub[0], fl.SLIP_THRESHOLD, events))
    assert any("slips: L1" in e for _, e in events)
    # a smaller disagreement: scrub shows, no event
    f2 = fl.QuasiStaticFloor(M)
    settle(f2, angles_for(f2, feet))
    ev = []
    for k in range(1, 5):
        g = feet.copy()
        g[0, 0] -= 0.5 * k
        s2 = f2.step(angles_for(f2, g))
        ev += list(s2.events)
    assert 1.0 < s2.scrub[0] < fl.SLIP_THRESHOLD and ev == []
    assert s2.scrub[1:].max() < s2.scrub[0] / 2


def test_two_kinematics_agree():
    floor = fl.QuasiStaticFloor(M)
    lib = brodylib.load()
    rng = np.random.default_rng(12)
    worst = 0.0
    lo = np.radians([LIM["coxa"][0], LIM["femur"][0], LIM["tibia"][0]])
    hi = np.radians([LIM["coxa"][1], LIM["femur"][1], LIM["tibia"][1]])
    for _ in range(300):
        q = rng.uniform(lo, hi, size=(8, 3))
        mine = floor.leg_points(q)
        for i in range(8):
            p = brodylib.leg_fk(i, q[i].astype(np.float32).tolist(), lib)
            theirs = np.array([p.mount.tuple(), p.femur_axis.tuple(), p.tibia_axis.tuple(), p.foot.tuple()])
            worst = max(worst, np.abs(mine[i] - theirs).max())
    print("\nthe two kinematics: largest difference over 300 x 8 random legs %.2e mm" % worst)
    assert worst < 0.01


def random_angles(rng):
    lo = np.radians([LIM["coxa"][0], LIM["femur"][0], LIM["tibia"][0]])
    hi = np.radians([LIM["coxa"][1], LIM["femur"][1], LIM["tibia"][1]])
    return rng.uniform(lo, hi, size=(8, 3)).reshape(-1)


def all_finite(s):
    for name in ("pose", "corners", "head", "legs", "foot_force", "corner_force", "scrub", "joint_torque", "com", "support"):
        if not np.all(np.isfinite(getattr(s, name))):
            return False
    return math.isfinite(s.margin)


def test_finite_and_deterministic():
    rng = np.random.default_rng(5)
    qs = [random_angles(rng) for _ in range(400)]
    outs = []
    for _ in range(2):
        floor = fl.QuasiStaticFloor(M)
        outs.append([floor.step(q) for q in qs])
    for s in outs[0]:
        assert all_finite(s)
        assert points_below(s) >= -1e-6
        assert s.foot_force.sum() + s.corner_force.sum() >= 0
    for a, b in zip(*outs):
        for name in ("pose", "legs", "foot_force", "joint_torque", "com", "scrub"):
            assert np.array_equal(getattr(a, name), getattr(b, name))
        assert a.events == b.events and a.margin == b.margin
    # non-finite input does not make a non-finite output
    floor = fl.QuasiStaticFloor(M)
    bad = np.full(24, np.nan)
    bad[3] = np.inf
    assert all_finite(floor.step(bad))
    with pytest.raises(ValueError):
        floor.step(np.zeros(23))


def test_step_time():
    floor = fl.QuasiStaticFloor(M)
    feet = standing(floor)
    seq = []
    for k in range(300):
        f = feet.copy()
        f[:, 0] -= 0.1 * k
        f[BUS_A, 2] += LEG["foot_lift"] * (0.5 + 0.5 * math.sin(k / 10.0)) * (k > 50)
        seq.append(angles_for(floor, f))
    t0 = time.perf_counter()
    for q in seq:
        floor.step(q)
    walk = (time.perf_counter() - t0) / len(seq) * 1e3
    rng = np.random.default_rng(3)
    qs = [random_angles(rng) for _ in range(300)]
    floor.reset()
    t0 = time.perf_counter()
    for q in qs:
        floor.step(q)
    rand = (time.perf_counter() - t0) / len(qs) * 1e3
    print("\nstep time: %.2f ms on a walk-like sequence, %.2f ms on random angles" % (walk, rand))
    assert walk < 2.0 and rand < 2.0
