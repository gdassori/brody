"""The contract of a run (docs/campaign/run-json.md): the fixture, the validator, the comparison."""
import copy
import importlib.util
import json
import math
import pathlib
import shutil
import subprocess
import sys
import tomllib

import pytest

EMU = pathlib.Path(__file__).resolve().parents[1]
ROOT = EMU.parent
STARTED = "2026-12-20T08:00:00Z"


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


checker = load("check_run_json", EMU / "check-run-json.py")
fixture = load("make_fixture", EMU / "site" / "make-fixture.py")


def make(out, variant="walk", **kw):
    kw.setdefault("started", STARTED)
    fixture.make_run(out, variant, **kw)
    return out


@pytest.fixture(scope="module")
def good(tmp_path_factory):
    return make(tmp_path_factory.mktemp("good"), seconds=8)


def read(run, name):
    return json.loads((run / name).read_text())


def write(run, name, doc):
    (run / name).write_text(json.dumps(doc, separators=(",", ":")) + "\n")


def damaged(good, tmp_path, name, edit):
    """A copy of the good run in which edit(doc) has damaged the file `name`."""
    run = tmp_path / "bad"
    shutil.copytree(good, run)
    if name == "console.log":
        edit(run)
    else:
        doc = read(run, name)
        edit(doc)
        write(run, name, doc)
    return run


# ---------------------------------------------------------------- good runs

@pytest.mark.parametrize("variant", ["walk", "walk-failed", "empty", "walk-senses", "walk-ground"])
def test_every_variant_is_valid(tmp_path, variant):
    run = make(tmp_path / variant, variant, seconds=8 if variant != "empty" else None)
    assert checker.check_run_dir(run) == []


def test_cli_exit_codes(tmp_path, good):
    py = sys.executable
    ok = subprocess.run([py, str(EMU / "check-run-json.py"), str(good)], capture_output=True, text=True)
    assert ok.returncode == 0 and ok.stderr == ""
    bad = damaged(good, tmp_path, "run.json", lambda d: d.pop("checks"))
    r = subprocess.run([py, str(EMU / "check-run-json.py"), str(bad)], capture_output=True, text=True)
    assert r.returncode == 1 and r.stderr.startswith("checks: missing")


def test_variants_say_what_they_are(tmp_path):
    ok = read(make(tmp_path / "w", "walk", seconds=8), "run.json")
    assert {c["status"] for c in ok["checks"]} == {"pass"}
    failed = read(make(tmp_path / "f", "walk-failed", seconds=8), "run.json")
    assert [c["id"] for c in failed["checks"] if c["status"] == "fail"] == ["no-slip"]
    assert any("slipped" in e["what"] for e in failed["timeline"])
    empty = read(make(tmp_path / "e", "empty"), "run.json")
    assert [c["status"] for c in empty["checks"]] == ["skip"] and empty["series"] == {}


# ---------------------------------------------------------------- broken runs

def set_path(doc, path, value):
    for k in path[:-1]:
        doc = doc[k]
    doc[path[-1]] = value


def trace_field(trace, name):
    return next(o for n, o, _, _ in checker.layout_slices(trace["layout"])[0] if n == name)


BROKEN = [
    ("missing field", "run.json", lambda d: d["run"].pop("commit"), "run.commit"),
    ("missing section", "run.json", lambda d: d.pop("series"), "series"),
    ("wrong type", "run.json", lambda d: set_path(d, ["checks", 0, "detail"], 5), "checks[0].detail"),
    ("unknown status", "run.json", lambda d: set_path(d, ["checks", 1, "status"], "maybe"), "checks[1].status"),
    ("duplicate check id", "run.json", lambda d: set_path(d, ["checks", 2, "id"], d["checks"][0]["id"]),
     "checks[2].id"),
    ("timeline backwards", "run.json", lambda d: set_path(d, ["timeline", 3, "t"], 0.0), "timeline[3].t"),
    ("unknown actor", "run.json", lambda d: set_path(d, ["timeline", 0, "actor"], "ghost"), "timeline[0].actor"),
    ("series backwards", "run.json", lambda d: d["series"]["state"]["points"].__setitem__(5, [0.0, 1]),
     "series.state.points[5]"),
    ("series point outside the run", "run.json",
     lambda d: d["series"]["power"]["points"].append([d["run"]["duration_s"] + 5, 1.0]), "series.power.points"),
    ("unknown floor", "run.json", lambda d: set_path(d, ["run", "floor"], "moon"), "run.floor"),
    ("wrong schema number", "run.json", lambda d: set_path(d, ["schema"], 2), "schema"),
    ("wrong leg name in the trace", "trace.json", lambda d: set_path(d, ["legs", 2], "X9"), "trace.legs[2]"),
    ("wrong rate", "trace.json", lambda d: set_path(d, ["rate_hz"], 25), "trace.rate_hz"),
    ("frame too short", "trace.json", lambda d: d["frames"][4].pop(), "trace.frames[4]"),
    ("frame too long", "trace.json", lambda d: d["frames"][6].append(0), "trace.frames[6]"),
    ("a float in a frame", "trace.json", lambda d: d["frames"][3].__setitem__(10, 1.5), "trace.frames[3][10]"),
    ("touch flag of 2", "trace.json",
     lambda d: d["frames"][5].__setitem__(trace_field(d, "touch") + 3, 2), "trace.frames[5].touch[3]"),
    ("time of a frame wrong", "trace.json", lambda d: d["frames"][7].__setitem__(0, 1), "trace.frames[7].t_ms"),
    ("trace longer than the run", "trace.json",
     lambda d: (d["frames"].extend([list(d["frames"][-1])] * 40), d.__setitem__("frame_count", len(d["frames"]))),
     "trace.frames"),
    ("frame count wrong", "trace.json", lambda d: set_path(d, ["frame_count"], 3), "trace.frame_count"),
    ("layout without a field", "trace.json", lambda d: d["layout"].pop(4), "trace.layout"),
    ("no console.log", "console.log", lambda run: (run / "console.log").unlink(), "console.log"),
]


@pytest.mark.parametrize("what,name,edit,field", BROKEN, ids=[b[0] for b in BROKEN])
def test_broken_run_is_refused_and_the_field_is_named(good, tmp_path, what, name, edit, field):
    problems = checker.check_run_dir(damaged(good, tmp_path, name, edit))
    assert problems, what
    assert any(p.startswith(field) for p in problems), (field, problems)


def test_a_trace_shorter_than_the_run_is_refused(good, tmp_path):
    def cut(d):
        del d["frames"][-30:]
        d["frame_count"] = len(d["frames"])
    problems = checker.check_run_dir(damaged(good, tmp_path, "trace.json", cut))
    assert any(p.startswith("trace.frames: the trace lasts") for p in problems)


def test_missing_files_are_named(tmp_path):
    assert checker.check_run_dir(tmp_path) == [
        "run.json: missing", "trace.json: missing", "console.log: missing (it may be empty, but it must exist)"]


def test_extra_fields_are_ignored(good, tmp_path):
    run = damaged(good, tmp_path, "run.json", lambda d: d.update(extra={"a": 1}))
    assert checker.check_run_dir(run) == []


# ---------------------------------------------------------------- the same run twice

def test_same_seed_is_the_same_run_outside_the_volatile_fields(tmp_path):
    a = make(tmp_path / "a", seconds=8, seed=3, started="2026-12-20T08:00:00Z")
    b = make(tmp_path / "b", seconds=8, seed=3, started="2026-12-21T19:30:05Z")
    assert read(a, "run.json")["run"]["id"] != read(b, "run.json")["run"]["id"]
    assert checker.same(a, b) == []
    r = subprocess.run([sys.executable, str(EMU / "check-run-json.py"), "--same", str(a), str(b)],
                       capture_output=True, text=True)
    assert r.returncode == 0


def test_different_seeds_are_different_runs(tmp_path):
    a = make(tmp_path / "a", seconds=8, seed=3)
    b = make(tmp_path / "b", seconds=8, seed=4)
    r = subprocess.run([sys.executable, str(EMU / "check-run-json.py"), "--same", str(a), str(b)],
                       capture_output=True, text=True)
    assert r.returncode == 1
    assert "run.seed: 3 against 4" in r.stderr


def test_a_difference_in_the_trace_is_named(tmp_path):
    a = make(tmp_path / "a", seconds=8)
    b = make(tmp_path / "b", seconds=8)
    t = read(b, "trace.json")
    t["frames"][9][20] += 1
    write(b, "trace.json", t)
    assert checker.same(a, b) == ["trace.frames[9][20]: %d against %d" % (read(a, "trace.json")["frames"][9][20],
                                                                          t["frames"][9][20])]


def test_same_arguments_same_bytes(tmp_path):
    a = make(tmp_path / "a", "walk-failed", seconds=8, seed=5)
    b = make(tmp_path / "b", "walk-failed", seconds=8, seed=5)
    for f in ("run.json", "trace.json", "console.log"):
        assert (a / f).read_bytes() == (b / f).read_bytes()


# ---------------------------------------------------------------- what the trace says

def test_one_minute_of_walking_is_under_one_megabyte(tmp_path):
    run = make(tmp_path / "min", seconds=60)
    assert checker.check_run_dir(run) == []
    size = (run / "trace.json").stat().st_size
    print("one minute of walking: trace.json %d bytes, run.json %d bytes"
          % (size, (run / "run.json").stat().st_size))
    assert size < 1_000_000
    assert read(run, "trace.json")["frame_count"] == 60 * 20 + 1


def test_default_walk_is_about_two_metres(tmp_path):
    run = make(tmp_path / "w")
    t = read(run, "trace.json")
    fr = checker.decode_frames(t)
    x0, x1 = checker.field(t, fr[0], "pose")[0], checker.field(t, fr[-1], "pose")[0]
    assert 19000 <= x1 - x0 <= 21000      # tenths of a millimetre


@pytest.mark.parametrize("variant", ["walk", "walk-failed"])
def test_segments_have_the_lengths_of_the_parameter_file(tmp_path, variant):
    leg = tomllib.loads((ROOT / "params" / "robot.toml").read_text())["leg"]
    want = [leg["coxa"], leg["femur"], leg["tibia"]]
    run = make(tmp_path / variant, variant, seconds=12)
    t = read(run, "trace.json")
    rb = read(run, "run.json")["robot"]
    assert [rb["lengths"][k] / 10 for k in ("coxa", "femur", "tibia")] == want
    worst = 0.0
    for fr in checker.decode_frames(t):
        pts = checker.field(t, fr, "legs")
        for li in range(8):
            p = [pts[li * 12 + 3 * k: li * 12 + 3 * k + 3] for k in range(4)]
            for k in range(3):
                d = math.dist(p[k], p[k + 1]) / 10
                worst = max(worst, abs(d - want[k]))
    assert worst <= 0.2, worst


def test_alternating_gait_and_feet_that_stay_put(tmp_path):
    run = make(tmp_path / "w", seconds=12)
    t = read(run, "trace.json")
    fr = checker.decode_frames(t)
    touch = [checker.field(t, f, "touch") for f in fr]
    foot = [[checker.field(t, f, "legs")[li * 12 + 9: li * 12 + 12] for li in range(8)] for f in fr]
    counts = [sum(x) for x in touch]
    assert min(counts) == 4 and max(counts) == 8          # four in the air at the most, never fewer than four down
    assert counts.count(4) > len(counts) / 4
    for i in range(1, len(fr)):
        for li in range(8):
            if touch[i][li] and touch[i - 1][li]:
                assert foot[i][li] == foot[i - 1][li]     # a foot on the floor does not move
            if touch[i][li]:
                assert foot[i][li][2] == 0                # and it is on the floor


def test_the_slip_moves_a_foot_on_the_floor(tmp_path):
    run = make(tmp_path / "f", "walk-failed", seconds=12)
    t = read(run, "trace.json")
    fr = checker.decode_frames(t)
    slid = 0
    for i in range(1, len(fr)):
        a, b = checker.field(t, fr[i - 1], "legs"), checker.field(t, fr[i], "legs")
        c, d = checker.field(t, fr[i - 1], "touch"), checker.field(t, fr[i], "touch")
        slid += sum(1 for li in range(8) if c[li] and d[li] and a[li * 12 + 9] != b[li * 12 + 9])
    assert slid > 0


def test_robot_section_follows_the_parameter_file(tmp_path):
    p = tomllib.loads((ROOT / "params" / "robot.toml").read_text())
    rb = read(make(tmp_path / "w", seconds=8), "run.json")["robot"]
    assert [lg["name"] for lg in rb["legs"]] == [lg["name"] for lg in p["legs"]]
    assert [lg["mount"] for lg in rb["legs"]] == [[round(c * 10) for c in lg["mount"]] for lg in p["legs"]]
    assert [lg["angle"] for lg in rb["legs"]] == [round(lg["angle"] * 100) for lg in p["legs"]]


# ---------------------------------------------------------------- the page

def test_the_example_of_the_page_is_a_valid_run(tmp_path):
    import re
    page = (ROOT / "docs" / "campaign" / "run-json.md").read_text()
    for name in ("run.json", "trace.json", "console.log"):
        m = re.search(r"<!-- example: %s -->\n```\w+\n(.*?)\n```" % re.escape(name), page, re.S)
        assert m, name
        (tmp_path / name).write_text(m.group(1) + "\n")
    assert checker.check_run_dir(tmp_path) == []


# ---------------------------------------------------------------- a run that records the senses

@pytest.fixture(scope="module")
def sensed(tmp_path_factory):
    return make(tmp_path_factory.mktemp("sensed"), "walk-senses", seconds=12)


def sensed_field(d, name):
    o = 0
    for e in d["layout"]:
        if e["name"] == name:
            return o
        o += e["size"]
    raise KeyError(name)


def test_a_run_with_senses_is_valid_and_a_run_without_them_still_is(sensed, good):
    assert checker.check_run_dir(sensed) == []
    assert "senses" in read(sensed, "run.json") and "senses" not in read(good, "run.json")
    assert "touch_sensed" not in [e["name"] for e in read(good, "trace.json")["layout"]]
    assert checker.check_run_dir(good) == []


SENSE_BROKEN = [
    ("a sensed touch of 2", "trace.json", lambda d: d["frames"][5].__setitem__(sensed_field(d, "touch_sensed") + 3, 2),
     "trace.frames[5].touch_sensed[3]"),
    ("a trusted flag of 3", "trace.json", lambda d: d["frames"][2].__setitem__(sensed_field(d, "trusted") + 1, 3),
     "trace.frames[2].trusted[1]"),
    ("a centre of pressure that is valid by 7", "trace.json", lambda d: d["frames"][4].__setitem__(sensed_field(d, "cop_sensed"), 7),
     "trace.frames[4].cop_sensed[0]"),
    ("one field of the senses only", "trace.json", lambda d: d["layout"].pop(), "trace.layout"),
    ("the fields of the senses with no `senses`", "run.json", lambda d: d.pop("senses"), "trace.layout"),
    ("no series of a pressure", "run.json", lambda d: d["series"].pop("pressure_L2"), "series"),
    ("the unit of a pressure", "run.json", lambda d: set_path(d, ["series", "pressure_R1", "unit"], "bar"), "series.pressure_R1.unit"),
    ("no range", "run.json", lambda d: d["senses"].pop("feet_range_kpa"), "senses.feet_range_kpa"),
    ("an event of a foot that does not exist", "run.json",
     lambda d: d["timeline"].append({"t": d["run"]["duration_s"], "actor": "body", "part": "feet", "what": "sensor of foot X9 is not trusted"}),
     "timeline["),
    ("an event that does not agree with the trace", "run.json",
     lambda d: d["timeline"].append({"t": d["run"]["duration_s"], "actor": "body", "part": "feet", "what": "sensor of foot L1 is not trusted"}),
     "trace.frames["),
    ("a sensor not trusted twice", "run.json",
     lambda d: d["timeline"].append({"t": d["run"]["duration_s"], "actor": "body", "part": "feet", "what": "sensor of foot L2 is not trusted"}),
     "timeline["),
]


@pytest.mark.parametrize("what,name,edit,field", SENSE_BROKEN, ids=[b[0] for b in SENSE_BROKEN])
def test_a_broken_run_with_senses_is_refused_and_the_field_is_named(sensed, tmp_path, what, name, edit, field):
    problems = checker.check_run_dir(damaged(sensed, tmp_path, name, edit))
    assert any(p.startswith(field) for p in problems), (field, problems)


def test_the_trust_events_follow_the_trace(sensed):
    d, t = read(sensed, "run.json"), read(sensed, "trace.json")
    lost = [e for e in d["timeline"] if e["what"].endswith("is not trusted")]
    assert len(lost) == 1
    last = checker.decode_frames(t)[-1]
    o = sensed_field(t, "trusted")
    assert sum(last[o:o + 8]) == 7 and last[o + 2] == 0   # foot L2 (index 2) is the one that leaks
