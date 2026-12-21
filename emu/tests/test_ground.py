"""The ground of pieces (emu/ground.py) and the first floor on it: the height and the softness of each piece and at its edges, a
body that stands with two feet on a step, a foot lowered on a sill, a carpet that gives, the events, and a run with and without
ground (task 2.20). The scenarios sill_15, step_20 and ramp_10 are run by the tests of run.py and by CI."""
import importlib.util
import json
import math
import pathlib
import subprocess
import sys

import numpy as np
import pytest

EMU = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(EMU))
sys.path.insert(0, str(EMU / "tests"))
import floor as fl  # noqa: E402
import ground as gd  # noqa: E402
import model as model_mod  # noqa: E402
from test_floor import LEG, M, angles_for, ik, standing  # noqa: E402

PY = sys.executable
STARTED = "2026-12-20T08:00:00Z"


def _checker():
    spec = importlib.util.spec_from_file_location("check_run_json", EMU / "check-run-json.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


checker = _checker()


def on(ground):
    f = fl.QuasiStaticFloor(M)
    f.set_ground(ground)
    return f


def settle(floor, angles, n=4):
    for _ in range(n):
        s = floor.step(angles)
    return s


# --- the height and the softness of each piece --------------------------------------------------------------------
def test_flat_ground_is_flat():
    g = gd.Ground()
    assert g.flat and g.height(123.0, -4.0) == 0.0 and g.kind(0.0) == "rigid" and g.faces() == ()
    assert gd.Ground([]).describe() == []
    assert float(np.asarray(g.height(np.array([1.0, 2.0]))).max()) == 0.0


def test_sill_height_and_edges():
    g = gd.Ground([gd.Sill(x=100.0, width=30.0, height=15.0)])
    assert [g.height(x) for x in (99.999, 100.0, 115.0, 129.999, 130.0, 500.0)] == [0.0, 15.0, 15.0, 15.0, 0.0, 0.0]
    assert g.faces() == (100.0, 130.0)
    assert g.kind(115.0) == "rigid" and g.softness(115.0) is None


def test_step_up_and_down():
    up, down = gd.Ground([gd.Step(x=200.0, height=20.0)]), gd.Ground([gd.Step(x=200.0, height=-20.0)])
    assert [up.height(x) for x in (-1e6, 199.999, 200.0, 1e6)] == [0.0, 0.0, 20.0, 20.0]
    assert [down.height(x) for x in (199.999, 200.0)] == [0.0, -20.0]
    assert up.faces() == (200.0,)


def test_ramp_starts_at_its_line_and_has_no_face():
    g = gd.Ground([gd.Ramp(x=300.0, angle=10.0)])
    t = math.tan(math.radians(10.0))
    assert g.height(299.0) == 0.0 and g.height(300.0) == 0.0
    assert g.height(400.0) == pytest.approx(100.0 * t)
    assert g.faces() == ()
    cut = gd.Ground([gd.Ramp(x=300.0, angle=10.0, length=100.0)])           # it stops climbing at its top
    assert cut.height(400.0) == pytest.approx(100.0 * t) and cut.height(900.0) == pytest.approx(100.0 * t)
    arr = g.height(np.array([0.0, 300.0, 400.0]))
    assert np.allclose(arr, [0.0, 0.0, 100.0 * t])


def test_carpet_is_soft_inside_and_adds_no_height():
    g = gd.Ground([gd.Carpet(x=0.0, width=200.0, stiffness=2.0, limit=3.0)])
    assert g.kind(0.0) == "soft" and g.kind(199.9) == "soft" and g.kind(200.0) == "rigid" and g.kind(-0.1) == "rigid"
    assert g.softness(100.0) == (2.0, 3.0) and g.softness(300.0) is None
    assert g.height(100.0) == 0.0
    c = g.carpet_at(100.0)
    assert c.sink(4.0) == pytest.approx(2.0) and c.sink(100.0) == 3.0 and c.sink(-5.0) == 0.0   # a limit, and no pull


def test_pieces_add_up_and_pieces_are_checked():
    g = gd.Ground([gd.Step(x=0.0, height=20.0), gd.Sill(x=100.0, width=10.0, height=5.0)])
    assert g.height(50.0) == 20.0 and g.height(105.0) == 25.0 and g.height(110.0) == 20.0
    for bad in (lambda: gd.Sill(0, 0, 5), lambda: gd.Step(0, 0), lambda: gd.Ramp(0, 60), lambda: gd.Carpet(0, 10, 0, 1)):
        with pytest.raises(ValueError):
            bad()


def test_description_in_metres_and_degrees_round_trips():
    g = gd.Ground([gd.Sill(300.0, 30.0, 15.0), gd.Step(500.0, -20.0), gd.Ramp(700.0, 10.0), gd.Carpet(0.0, 200.0, 2.0, 3.0)])
    d = g.describe()
    assert d[0] == {"kind": "sill", "x": 0.3, "width": 0.03, "height": 0.015}
    assert d[2] == {"kind": "ramp", "x": 0.7, "angle": 10.0}
    assert d[3] == {"kind": "carpet", "x": 0.0, "width": 0.2, "stiffness": 2000.0, "limit": 0.003}
    assert gd.Ground.from_description(json.loads(json.dumps(d))).pieces == g.pieces


# --- the floor on it ----------------------------------------------------------------------------------------------
def test_flat_ground_gives_the_same_floor():
    """A floor with a ground of no piece answers exactly as one with none."""
    a, b = on(None), on(gd.Ground())
    q = angles_for(a, standing(a))
    for _ in range(3):
        sa, sb = a.step(q), b.step(q)
        assert np.array_equal(sa.pose, sb.pose) and np.array_equal(sa.foot_force, sb.foot_force) and sa.ground_events == ()


def test_two_feet_on_a_step_tilt_by_the_angle_of_the_geometry():
    flat = fl.QuasiStaticFloor(M)
    q = angles_for(flat, standing(flat))
    xs = flat.leg_points(q)[:, 3, 0]                    # the feet in the plate frame, forward
    front, rear = xs.max(), xs.min()
    nxt = np.sort(np.unique(np.round(xs, 6)))[-2]
    f = on(gd.Ground([gd.Step(x=(front + nxt) / 2.0, height=20.0)]))
    s = settle(f, q)
    up = np.nonzero(xs > front - 1e-6)[0]
    assert len(up) == 2
    # the two front feet 20 mm up, the two rear feet on the floor: the body is the plane through them
    want = -math.asin(20.0 / (front - rear))            # negative pitch raises the nose
    print("\nstep of 20 mm: pitch %.3f degrees, wanted %.3f; roll %.4f" % (math.degrees(s.pose[4]), math.degrees(want), math.degrees(s.pose[5])))
    assert s.pose[4] == pytest.approx(want, abs=math.radians(0.02))
    assert abs(s.pose[5]) < math.radians(0.01)
    assert math.degrees(s.tilt) == pytest.approx(abs(math.degrees(want)), abs=0.02)
    assert s.touch_feet[up].all() and s.touch_feet.sum() == 4 and not s.touch_corners.any()
    assert np.allclose(s.foot_ground[up], 20.0) and np.allclose(np.delete(s.foot_ground, up), 0.0)
    assert s.margin > 0 and abs(s.foot_force.sum() - s.weight) < 1e-6


def test_four_feet_on_a_step_of_20_mm_all_carry():
    """Four feet down (a tetrapod: L1 R2 L3 R4 are in the air), the step of 20 mm under the two in front of them: the body leans
    by the angle of the step, and all four carry, each as a spring."""
    flat = fl.QuasiStaticFloor(M)
    feet = standing(flat)
    q = angles_for(flat, feet)
    xs = flat.leg_points(q)[:, 3, 0]
    air = [i for i, leg in enumerate(M["legs"]) if leg["bus"] == "A"]
    down = [i for i in range(8) if i not in air]
    order = sorted(down, key=lambda i: xs[i])
    f = on(gd.Ground([gd.Step(x=(xs[order[1]] + xs[order[2]]) / 2.0, height=20.0)]))
    up = feet.copy()
    up[air, 2] += 40.0
    s = settle(f, angles_for(f, up), 6)
    k = flat.weight / 8.0 / M["feet"]["squash"]
    want = -math.atan(20.0 / (xs[order[2:]].mean() - xs[order[:2]].mean()))   # the plane through the two pairs
    print("\nfour feet on a step of 20 mm: %s N, pitch %.3f deg (the plane through the feet: %.3f)"
          % (np.round(s.foot_force[down], 2), math.degrees(s.pose[4]), math.degrees(want)))
    assert s.touch_feet[down].all() and not s.touch_feet[air].any() and not s.tipped
    assert np.all(s.foot_force[down] > 0.1 * s.weight / 4)           # every one of the four carries a real share
    assert s.foot_force.sum() == pytest.approx(s.weight, abs=1e-6 * s.weight)
    assert s.foot_force[down] == pytest.approx(k * np.maximum(0.0, s.foot_ground[down] - s.legs[down, 3, 2]), abs=1e-6)
    assert s.pose[4] == pytest.approx(want, abs=math.radians(0.5))
    assert s.margin > 0


def test_a_foot_lowered_on_a_sill_touches_at_the_height_of_the_sill():
    flat = fl.QuasiStaticFloor(M)
    feet = standing(flat)
    foot = flat.leg_points(angles_for(flat, feet))[0, 3]
    f = on(gd.Ground([gd.Sill(x=foot[0] - 12.0, width=30.0, height=15.0)]))
    raised, touched = feet.copy(), None
    raised[0, 2] += 40.0                                 # leg 0 in the air, 40 mm above where it stands
    settle(f, angles_for(f, raised))
    for k in range(200):
        raised[0, 2] -= 0.25
        s = f.step(angles_for(f, raised))
        if s.touch_feet[0]:
            touched = s
            break
    assert touched is not None
    z = float(touched.legs[0, 3, 2])
    print("\nthe foot meets the sill at %.2f mm (the sill is 15)" % z)
    assert 15.0 - 0.3 <= z <= 15.0 + fl.TOUCH_TOL      # one step of 0.25 mm and the tolerance of the touch
    ev = [e for e in touched.ground_events if e[0] == "early_touch"]
    assert [(e[0], e[1], e[2]) for e in ev] == [("early_touch", 0, 15.0)]
    assert any("touches early" in t for t in touched.events)
    assert touched.foot_ground[0] == 15.0


def test_a_foot_that_finds_nothing_is_an_event():
    flat = fl.QuasiStaticFloor(M)
    feet = standing(flat)
    foot = flat.leg_points(angles_for(flat, feet))[0, 3]
    f = on(gd.Ground([gd.Step(x=foot[0] - 20.0, height=-20.0)]))     # beyond the line the ground is 20 mm lower
    raised = feet.copy()
    raised[0, 2] += 30.0
    settle(f, angles_for(f, raised))
    found = []
    for z in np.arange(raised[0, 2], feet[0, 2] - 0.5, -0.5):          # the gait lowers the foot to its stance and stops
        raised[0, 2] = z
        found += [e for e in f.step(angles_for(f, raised)).ground_events if e[0] == "no_touch"]
    s = settle(f, angles_for(f, raised))
    assert not s.touch_feet[0]
    assert len(found) == 1 and found[0][1] == 0 and found[0][2] > 15.0, found


def test_a_foot_crossing_a_side_face_below_its_top_is_a_hit_and_is_not_stopped():
    flat = fl.QuasiStaticFloor(M)
    feet = standing(flat)
    foot = flat.leg_points(angles_for(flat, feet))[0, 3]
    f = on(gd.Ground([gd.Sill(x=foot[0] + 10.3, width=30.0, height=15.0)]))
    raised = feet.copy()
    raised[0, 2] += 8.0                                   # 8 mm up: below the top of the sill (15), above the ground
    settle(f, angles_for(f, raised))
    hits = []
    for x in np.arange(foot[0], foot[0] + 30.0, 1.0):    # the foot swings forward into the face
        raised[0, 0] = x
        s = f.step(angles_for(f, raised))
        hits += [e for e in s.ground_events if e[0] == "hit"]
    assert len(hits) == 1 and hits[0][1] == 0
    assert 0.0 < hits[0][2] <= 15.0
    assert s.legs[0, 3, 0] > foot[0] + 10.3              # it is not stopped: it went through the face and stands on the top
    over = on(gd.Ground([gd.Sill(x=foot[0] + 10.3, width=30.0, height=15.0)]))
    raised[0, 0], raised[0, 2] = foot[0], feet[0, 2] + 25.0   # 25 mm up: it passes over the top
    settle(over, angles_for(over, raised))
    for x in np.arange(foot[0], foot[0] + 30.0, 1.0):
        raised[0, 0] = x
        assert not [e for e in over.step(angles_for(over, raised)).ground_events if e[0] == "hit"]


def test_the_carpet_gives_the_depth_of_the_force_and_no_more_than_its_limit():
    flat = fl.QuasiStaticFloor(M)
    q = angles_for(flat, standing(flat))
    stand_z = M["body"]["underside_standing"]
    weight = flat.weight
    k = 2.0
    per_foot = weight / 8.0
    soft = on(gd.Ground([gd.Carpet(x=-500.0, width=1000.0, stiffness=k, limit=10.0)]))
    s = settle(soft, q, 8)
    sink = per_foot / k
    print("\ncarpet: %.2f N a foot, sinks %.3f mm; belly at %.3f against %.3f" % (per_foot, sink, s.pose[2], stand_z))
    give = M["feet"]["squash"]                                         # the foot and the carpet are springs in series: both give
    assert s.pose[2] == pytest.approx(stand_z - give - sink, abs=0.1)  # the feet do not carry exactly the same, so the body leans a little
    assert np.allclose(s.foot_ground, -s.foot_force / k, atol=0.01)    # each foot sinks by its own force over the stiffness
    assert s.foot_force.mean() == pytest.approx(per_foot)
    cut = on(gd.Ground([gd.Carpet(x=-500.0, width=1000.0, stiffness=k, limit=1.0)]))   # its limit is less than the load asks
    s = settle(cut, q, 8)
    assert s.pose[2] == pytest.approx(stand_z - give - 1.0, abs=0.02)  # the carpet is at its limit: the foot gives the rest
    assert np.allclose(s.foot_ground, -1.0, atol=0.001)
    hard = on(gd.Ground([gd.Carpet(x=-500.0, width=1000.0, stiffness=1e6, limit=1.0)]))  # a stiff one gives next to nothing
    assert settle(hard, q, 8).pose[2] == pytest.approx(stand_z - give, abs=0.01)


def test_the_tilt_beyond_five_degrees_is_one_event():
    flat = fl.QuasiStaticFloor(M)
    q = angles_for(flat, standing(flat))
    xs = flat.leg_points(q)[:, 3, 0]
    f = on(gd.Ground([gd.Step(x=(xs.max() + np.sort(np.unique(np.round(xs, 6)))[-2]) / 2.0, height=40.0)]))
    first = f.step(q)
    ev = [e for e in first.ground_events if e[0] == "tilt"]
    assert len(ev) == 1 and ev[0][2] > 5.0 and "tilts beyond 5" in ev[0][3]
    assert not [e for e in f.step(q).ground_events if e[0] == "tilt"]      # once, when it crosses


def test_the_global_ramp_and_a_ground_do_not_go_together():
    f = fl.QuasiStaticFloor(M)
    f.set_ramp(math.radians(10.0))
    with pytest.raises(ValueError):
        f.set_ground(gd.Ground([gd.Step(x=0.0, height=5.0)]))


# --- the run -----------------------------------------------------------------------------------------------------
def run_cli(name, out, *extra):
    p = subprocess.run([PY, str(EMU / "run.py"), "--scenario", name, "--out", str(out), "--started", STARTED, *extra],
                       capture_output=True, text=True)
    return p.returncode, p.stdout, p.stderr


@pytest.fixture(scope="module")
def sill_runs(tmp_path_factory):
    d = tmp_path_factory.mktemp("sill")
    res = {"a": run_cli("sill_15", d / "a", "--check"), "b": run_cli("sill_15", d / "b", "--check"),
           "flat": run_cli("sill_15", d / "flat", "--check", "--param", "flat=1")}
    return d, res


def test_a_run_with_ground_validates_and_says_what_the_ground_is(sill_runs):
    d, res = sill_runs
    code, out, err = res["a"]
    print(out)
    assert code == 0, out + err
    assert checker.check_run_dir(d / "a") == []
    doc = json.loads((d / "a" / "run.json").read_text())
    assert doc["ground"] == {"pieces": [{"kind": "sill", "x": 0.3, "width": 0.03, "height": 0.015}]}
    assert "body_tilt" in doc["series"]
    skipped = [c["id"] for c in doc["checks"] if c["status"] == "skip"]
    assert skipped and all(c["detail"].startswith("known to fail") for c in doc["checks"] if c["status"] == "skip")
    assert any("touches early" in e["what"] for e in doc["timeline"])


def test_the_same_seed_gives_the_same_bytes_on_ground(sill_runs):
    d, _ = sill_runs
    for name in ("trace.json", "run.json", "console.log"):
        assert (d / "a" / name).read_bytes() == (d / "b" / name).read_bytes()


def test_a_run_on_flat_ground_has_no_ground_member(sill_runs):
    d, res = sill_runs
    assert res["flat"][0] == 0, res["flat"][1]
    assert checker.check_run_dir(d / "flat") == []
    doc = json.loads((d / "flat" / "run.json").read_text())
    assert "ground" not in doc and "body_tilt" not in doc["series"]
    assert not any("touches early" in e["what"] for e in doc["timeline"])


def test_the_validator_judges_the_ground(sill_runs, tmp_path):
    d, _ = sill_runs
    doc = json.loads((d / "a" / "run.json").read_text())

    def problems(mutate):
        x = json.loads(json.dumps(doc))
        mutate(x)
        out = tmp_path / ("r%d" % len(list(tmp_path.iterdir())))
        out.mkdir()
        for name in ("trace.json", "console.log"):
            (out / name).write_bytes((d / "a" / name).read_bytes())
        (out / "run.json").write_text(json.dumps(x))
        return checker.check_run_dir(out)

    assert problems(lambda x: None) == []
    assert any("ground.pieces[0].height" in p for p in problems(lambda x: x["ground"]["pieces"][0].update(height=-0.01)))
    assert any("ground.pieces[0].kind" in p for p in problems(lambda x: x["ground"]["pieces"][0].update(kind="hole")))
    assert any("ground.pieces[0].width" in p for p in problems(lambda x: x["ground"]["pieces"][0].pop("width")))
    assert any("ground.pieces" in p for p in problems(lambda x: x["ground"].update(pieces=[])))
    assert any("no `ground`" in p for p in problems(lambda x: x.pop("ground")))
    assert any("ramp" in p or "angle" in p for p in problems(lambda x: x["ground"]["pieces"].append({"kind": "ramp", "x": 0.0, "angle": 80.0})))
