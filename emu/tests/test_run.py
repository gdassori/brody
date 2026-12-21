"""emu/run.py: the scenarios on the first floor, the run folder they write, the shared encoder (task 2.12, part 3)."""
import dataclasses
import hashlib
import importlib.util
import json
import pathlib
import subprocess
import sys
import types

import pytest

EMU = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(EMU))
sys.path.insert(0, str(EMU / "site"))
import run as run_mod  # noqa: E402
import scenario as scn  # noqa: E402

PY = sys.executable
STARTED = "2026-12-20T08:00:00Z"


def _checker():
    spec = importlib.util.spec_from_file_location("check_run_json", EMU / "check-run-json.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


checker = _checker()


def run_cli(name, out, *extra):
    p = subprocess.run([PY, str(EMU / "run.py"), "--scenario", name, "--out", str(out), *extra],
                       capture_output=True, text=True)
    return p.returncode, p.stdout, p.stderr


def doc(folder):
    return json.loads((pathlib.Path(folder) / "run.json").read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def stand_sit(tmp_path_factory):
    d = tmp_path_factory.mktemp("stand_sit")
    out = {"a": d / "a", "b": d / "b", "c": d / "c"}
    res = {"a": run_cli("stand_sit", out["a"], "--check", "--started", STARTED)}
    res["b"] = run_cli("stand_sit", out["b"], "--started", STARTED)                 # the same, again
    res["c"] = run_cli("stand_sit", out["c"], "--started", "2026-12-20T09:30:00Z")  # the same, at another time
    return out, res


SILENT_SERVOS = (22, 23, 21, 32)   # the femur and the tibia of R1, its coxa, the femur of a middle leg (L2)


@pytest.fixture(scope="module", params=SILENT_SERVOS)
def servo_silent(request, tmp_path_factory):
    out = tmp_path_factory.mktemp("servo_silent") / "r"
    return out, run_cli("servo_silent", out, "--check", "--param", "servo=%d" % request.param)


@pytest.fixture(scope="module")
def leg_stuck(tmp_path_factory):
    out = tmp_path_factory.mktemp("leg_stuck") / "r"
    return out, run_cli("leg_stuck", out, "--check")


def test_stand_sit_passes(stand_sit):
    out, res = stand_sit
    code, stdout, err = res["a"]
    print(stdout)
    assert code == 0, stdout + err
    assert checker.check_run_dir(out["a"]) == []
    assert [c["status"] for c in doc(out["a"])["checks"]].count("pass") == len(scn.load_scenario("stand_sit").CHECKS)


def test_servo_silent_passes(servo_silent):
    out, (code, stdout, err) = servo_silent
    print(stdout)
    assert code == 0, stdout + err
    assert checker.check_run_dir(out) == []
    tl = doc(out)["timeline"]
    silent = next(e["t"] for e in tl if "silent" in e["what"])
    fault = next(e["t"] for e in tl if e["what"].startswith("event: bus_fault"))
    assert 0 < fault - silent <= 0.1
    st = {c["id"]: c["status"] for c in doc(out)["checks"]}
    assert st["safe-sit"] == "pass" and st["sit-no-slip"] == "pass"


def test_leg_stuck_reports_and_exits_0(leg_stuck):
    out, (code, stdout, err) = leg_stuck
    print(stdout)
    assert code == 0, stdout + err
    assert checker.check_run_dir(out) == []
    st = {c["id"]: c for c in doc(out)["checks"]}
    assert st["stuck-leg-margin"]["status"] == "skip" and "smallest margin" in st["stuck-leg-margin"]["detail"]
    assert st["recovers"]["status"] == "pass" and st["ends-in-fault"]["status"] == "pass"


def test_same_seed_same_bytes(stand_sit):
    out, _ = stand_sit
    a, b, c = (pathlib.Path(out[k]) for k in "abc")
    for f in ("run.json", "trace.json", "console.log"):
        assert (a / f).read_bytes() == (b / f).read_bytes(), f
    assert (a / "trace.json").read_bytes() == (c / "trace.json").read_bytes()
    assert (a / "run.json").read_bytes() != (c / "run.json").read_bytes()   # the start time and the id differ
    same = subprocess.run([PY, str(EMU / "check-run-json.py"), "--same", str(a), str(c)], capture_output=True, text=True)
    assert same.returncode == 0, same.stdout + same.stderr


def test_the_run_says_what_it_is(stand_sit):
    d = doc(stand_sit[0]["a"])
    assert d["run"]["scenario"] == "stand_sit" and d["run"]["floor"] == "quasi-static" and d["run"]["seed"] == 1
    assert d["run"]["commit"] is None or len(d["run"]["commit"]) == 40
    assert len(d["robot"]["legs"]) == 8 and d["robot"]["params_sha256"]
    assert {"state", "stability_margin", "voltage", "power", "servo_12_load", "bus_a_failed"} <= set(d["series"])
    volt = [p[1] for p in d["series"]["voltage"]["points"]]
    assert max(volt) == 12.0 and 11.0 < min(volt) < 11.9, "the battery sags under the load of the servos: %s" % min(volt)
    amps = max(p[1] for p in d["series"]["power"]["points"]) / min(volt)
    assert 1.0 < amps < 10.0, "the 24 servos draw some amperes while the body stands up or stands: %.1f A" % amps
    cur = [p[1] for p in d["series"]["servo_12_current"]["points"]]
    assert 20 < max(cur) < 3000, "the current of a servo is in mA: %s" % max(cur)


def test_the_trace_is_in_whole_units(stand_sit):
    tr = json.loads((pathlib.Path(stand_sit[0]["a"]) / "trace.json").read_text(encoding="utf-8"))
    assert all(isinstance(v, int) for fr in tr["frames"] for v in fr)
    assert tr["frame_count"] == len(tr["frames"]) and tr["rate_hz"] == 20


def _tiny(monkeypatch, name, ok_check):
    @scn.check("always", "system", "A check that passes or fails as told")
    def always(r):
        return scn.ok("fine") if ok_check else scn.bad("it did not hold, said the scenario", t=0.1)

    @scn.check("later", "system")
    def later(r):
        return scn.skip("not run here")
    mod = types.ModuleType("scenarios." + name)
    mod.NAME, mod.CHECKS = name, [always, later]
    mod.script = lambda sim: sim.run_for(0.3)
    monkeypatch.setitem(sys.modules, "scenarios." + name, mod)


def test_a_failed_check_makes_check_exit_1_and_the_run_is_still_written(tmp_path, monkeypatch, capsys):
    _tiny(monkeypatch, "tiny_fail", False)
    out = tmp_path / "r"
    assert run_mod.main(["--scenario", "tiny_fail", "--out", str(out), "--check", "--started", STARTED]) == 1
    printed = capsys.readouterr().out
    assert "fail  always" in printed and "skip  later" in printed and str(out) in printed
    assert checker.check_run_dir(out) == []
    checks = doc(out)["checks"]
    assert [c["status"] for c in checks] == ["fail", "skip"] and checks[0]["t"] == 0.1 and "t" not in checks[1]
    # without --check a failed check does not change the exit status
    assert run_mod.main(["--scenario", "tiny_fail", "--out", str(tmp_path / "s"), "--started", STARTED]) == 0


def test_a_passed_tiny_scenario_exits_0(tmp_path, monkeypatch):
    _tiny(monkeypatch, "tiny_ok", True)
    assert run_mod.main(["--scenario", "tiny_ok", "--out", str(tmp_path / "r"), "--check", "--started", STARTED]) == 0


def test_the_second_floor_does_not_exist_yet(tmp_path, capsys):
    assert run_mod.main(["--scenario", "stand_sit", "--floor", "mujoco", "--out", str(tmp_path / "r")]) == 2
    assert "2.6" in capsys.readouterr().err and not (tmp_path / "r").exists()


def test_the_time_of_a_check_is_validated_and_used_by_the_site(tmp_path, monkeypatch):
    import runmodel
    _tiny(monkeypatch, "tiny_t", False)
    out = tmp_path / "r"
    run_mod.main(["--scenario", "tiny_t", "--out", str(out), "--started", STARTED])
    assert runmodel.Run(out).first_failure_time() == 0.1
    d = doc(out)
    for bad_t in (-1, 99, "soon"):
        d["checks"][0]["t"] = bad_t
        (out / "run.json").write_text(json.dumps(d), encoding="utf-8")
        assert any("checks[0].t" in p for p in checker.check_run_dir(out)), bad_t


def test_zero_torques_from_the_floor_are_noticed(monkeypatch):
    """A floor that carries no weight leaves the femur servos at no load: a check of stand_sit fails."""
    import floor as floor_mod
    plain = floor_mod.QuasiStaticFloor.step

    def limp(self, a, dt=None):
        st = plain(self, a, dt)
        return dataclasses.replace(st, joint_torque=0 * st.joint_torque)
    monkeypatch.setattr(floor_mod.QuasiStaticFloor, "step", limp)
    sc = scn.load_scenario("stand_sit")
    sim = scn.Sim(1)
    sc.script(sim)
    run = sim.finish()
    status = {c.id: c(run).status for c in sc.CHECKS}
    assert status["femur-load"] == "fail", status


# the three variants of the fixture, built at the commit of `plan` (before the encoder moved to emu/runfmt.py), with
# --started 2026-12-20T08:00:00Z: sha256 of run.json, trace.json, console.log (the failed variant with --seed 2 in the Makefile; here the default seed).
# The hash of run.json of each changed once, with task 2.24 (the parameter `feet.squash` changed the sha256 of the parameter file that run.json
# carries); the traces and the consoles of these synthetic runs, which do not use the floor, did not.
FIXTURE_SHA = {
    "walk": ("2cc62f13de1e69866de122b96129daa18599f45b88e846cc14e8c3499d170b10",
             "caae7f75b683aae6d8f5b7cabac885fcd1d82ff105c70f315a762bba2876db9c",
             "1f671d83602cdb50f6c40492d16f2c4b75bc8e6c554247703adb181e1804494b"),
    "walk-failed": ("2e75ba1d49688a3a6efb372510930f155877cd94c65f31af4906474c4adb6ce7",
                    "3e95fb5c8fd57e85cb015223b0feea4556810631de558a0068da97e573a43fd4",
                    "00846444c951243a6f4ca1b259aa9168b752bf95351cfc37f2ba34220ccfc899"),
    "walk-senses": ("4ca505ba3932d58817cf7067d5fc31bf8764c509ff3b777477fd49fc9d3c5b80",   # added with the senses (task 2.18, part b)
                    "c260f6b3151a2416c4955ba7cf6efa420ca2b3ac6a816e07527ed11ae524286e",
                    "0780189641ff15901ee8f31905ee714300b1b2d087f58207c4fb7900eda2f359"),
    "empty": ("3bda1b31f791884cf37b087916a23b89f87acf091cee7b30996f0f6421e82499",
              "5592ec6bd0dc7ea438b60b9b86f21639428af2b3b831fac56d2b59ad204eedee",
              "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"),
}


@pytest.mark.parametrize("variant", sorted(FIXTURE_SHA))
def test_the_fixture_bytes_did_not_change(variant, tmp_path):
    subprocess.run([PY, str(EMU / "site" / "make-fixture.py"), str(tmp_path), "--variant", variant, "--started", STARTED],
                   check=True)
    got = tuple(hashlib.sha256((tmp_path / f).read_bytes()).hexdigest() for f in ("run.json", "trace.json", "console.log"))
    assert got == FIXTURE_SHA[variant]


def test_the_encoder_is_one():
    import runfmt
    spec = importlib.util.spec_from_file_location("make_fixture", EMU / "site" / "make-fixture.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    assert mod.trace_text is runfmt.trace_text and run_mod.runfmt is runfmt


def test_hose_leak_records_the_senses_and_is_the_same_twice(tmp_path):
    a, b = tmp_path / "a", tmp_path / "b"
    for out in (a, b):
        code, stdout, stderr = run_cli("hose_leak", out, "--check", "--started", STARTED)
        assert code == 0, stdout + stderr
    d = doc(a)
    assert "senses" in d and "pressure_L2" in d["series"] and d["senses"]["feet_range_kpa"] == 40.0
    assert {c["id"]: c["status"] for c in d["checks"]}["leak-found"] == "pass"
    assert [e["what"] for e in d["timeline"] if "sensor of foot" in e["what"]] == ["sensor of foot L2 is not trusted"]
    assert checker.check_run_dir(a) == []
    r = subprocess.run([PY, str(EMU / "check-run-json.py"), "--same", str(a), str(b)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_a_foot_carries_what_the_body_senses_for_the_page():
    import proj
    sn = {"touch": [1, 1, 0], "trusted": [1, 0, 1], "kpa": [20.0, 40.0, -0.2], "full": [0, 1, 0], "range": 40.0}
    a = proj.sensed_attrs(sn, 0, True)
    assert a == {"data-sensed": "1", "data-trusted": "1", "data-dis": "0", "data-full": "0", "style": "--p:0.50"}
    b = proj.sensed_attrs(sn, 1, False)
    assert b["data-dis"] == "1" and b["data-full"] == "1" and b["data-trusted"] == "0" and b["style"] == "--p:1.00"
    assert proj.sensed_attrs(sn, 2, False)["style"] == "--p:0.00"
