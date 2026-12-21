#!/usr/bin/env python3
"""Runs a scenario of the emulator with the floor under the body and writes the run folder of the contract
(docs/campaign/run-json.md): run.json, trace.json, console.log.

usage: run.py --scenario NAME [--param KEY=VALUE ...] [--seed N] [--out DIR] [--floor quasi-static] [--started 2026-12-20T08:00:00Z] [--check]

It runs without a display, validates the folder with emu/check-run-json.py, prints one line for each check and the
path of the folder. Default output: build/runs/<run id>/. With --check the exit status is 0 only if no check failed
(a skip is not a failure) and the folder is valid; 1 otherwise; 2 for a floor that does not exist yet.
"""
import argparse
import datetime
import hashlib
import importlib.util
import json
import math
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
import runfmt  # noqa: E402
import scenario as scn  # noqa: E402

SERIES_EVERY = 2          # frames between two points of a series: 10 a second
SERVO_EVERY = 10          # frames between two points of a servo series: 2 a second (72 of them)
STATE_FAULT = 5           # the contract numbers the states 0 to 4; the body also has `fault`
STATE_NUMBER = {"rest": 0, "standing up": 1, "standing": 2, "walking": 3, "sitting down": 4, "fault": STATE_FAULT}
U, CD = 10, 100           # tenths of a millimetre, hundredths of a degree


def _checker():
    spec = importlib.util.spec_from_file_location("check_run_json", HERE / "check-run-json.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def git(*args):
    try:
        out = subprocess.run(["git", "-C", str(ROOT), *args], capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None
    return out or None


# --- run.json ---------------------------------------------------------------------------------------
def robot_block(model, mass_kg):
    sha = hashlib.sha256((ROOT / "params" / "robot.toml").read_bytes()).hexdigest()
    leg = model["leg"]
    return {
        "legs": [{"name": s["name"], "number": s["number"], "bus": s["bus"],
                  "mount": [round(c * U) for c in s["mount"]], "angle": round(s["angle"] * CD)} for s in model["legs"]],
        "lengths": {"coxa": round(leg["coxa"] * U), "femur": round(leg["femur"] * U), "tibia": round(leg["tibia"] * U),
                    "body_length": round(model["body"]["length"] * U), "body_width": round(model["body"]["width"] * U)},
        "masses": {"servo": round(model["servo"]["mass"]), "head": round(model["head"]["mass"]),
                   "total": round(mass_kg * 1000)},
        "params_sha256": sha,
    }


def series_block(run):
    """The series the contract names, from what the world and the floor recorded (every 50 ms)."""
    sim, w = run.sim, run.world
    ws = w.series
    n = len(sim.frames)
    assert len(ws["t_us"]) == n, "the world and the floor sampled at different instants"
    t = [round(i / runfmt.RATE, 3) for i in range(n)]

    def pts(vals, every=SERIES_EVERY, nd=None):
        return [[t[i], vals[i] if nd is None or vals[i] is None else round(vals[i], nd)] for i in range(0, n, every)]
    out = {}

    def add(name, title, unit, part, points):
        out[name] = {"title": title, "unit": unit, "part": part, "points": points}
    add("state", "State", "state", "body", pts([STATE_NUMBER[s] for s in ws["state"]]))
    add("stability_margin", "Stability margin", "mm", "stability", pts([f[1].margin for f in sim.frames], nd=2))
    add("belly_height", "Height of the belly", "mm", "body", pts([f[1].pose[2] for f in sim.frames], nd=2))
    scrub = [max((float(f[1].scrub[k]) for k in range(8) if f[1].foot_force[k] > 0), default=0.0) for f in sim.frames]
    add("scrub", "Largest scrub of a foot that carries weight", "mm", "feet", pts(scrub, nd=2))
    for leg in w.legs:
        for sid in leg["servos"]:
            tag = "servo_%d" % sid
            add(tag + "_load", "Servo %d, load" % sid, "%", "servo", pts([100.0 * x for x in ws["load"][sid]], SERVO_EVERY, 1))
            add(tag + "_current", "Servo %d, current" % sid, "mA", "servo", pts([1000.0 * x for x in ws["current"][sid]], SERVO_EVERY, 0))
            add(tag + "_temperature", "Servo %d, temperature" % sid, "C", "servo", pts(ws["temperature"][sid], SERVO_EVERY, 2))
    for name in w.wires:
        b = name.lower()
        add("bus_%s_exchange_ms" % b, "Bus %s, time of an exchange" % name, "ms", "bus",
            pts([x / 1000.0 if x else None for x in ws["exchange_us"][name]], nd=3))
        add("bus_%s_failed" % b, "Bus %s, failed packets" % name, "count", "bus", pts(ws["failed_packets"][name]))
    add("voltage", "Battery voltage", "V", "power", pts([f[2] for f in sim.frames], nd=3))
    add("power", "Power", "W", "power", pts([f[2] * f[3] for f in sim.frames], nd=2))
    if sim.ground is not None:          # a run on flat ground has no series of the ground
        add("body_tilt", "Tilt of the body against true vertical", "deg", "stability", pts([math.degrees(f[1].tilt) for f in sim.frames], nd=3))
    sf = sim.sense.frames
    assert len(sf) == n, "the senses and the floor sampled at different instants"
    for k, leg in enumerate(w.legs):
        add("pressure_%s" % leg["name"], "Pressure of foot %s over its zero" % leg["name"], "kPa", "feet",
            pts([f["pressure"][k] for f in sf], nd=2))
    add("cop_x", "Centre of pressure as sensed, forward", "mm", "stability",
        pts([f["cop"][0] if f["cop"] else None for f in sf], nd=1))
    add("cop_y", "Centre of pressure as sensed, to the left", "mm", "stability",
        pts([f["cop"][1] if f["cop"] else None for f in sf], nd=1))
    add("cop_valid", "The centre of pressure as sensed is valid", "flag", "stability", pts([1 if f["cop"] else 0 for f in sf]))
    add("cop_floor_x", "Centre of pressure of the floor, forward", "mm", "stability",
        pts([f["floor_cop"][0] if f["floor_cop"] else None for f in sf], nd=1))
    add("cop_floor_y", "Centre of pressure of the floor, to the left", "mm", "stability",
        pts([f["floor_cop"][1] if f["floor_cop"] else None for f in sf], nd=1))
    add("roll_sensed", "Roll as sensed", "deg", "body", pts([math.degrees(f["roll"]) for f in sf], nd=3))
    add("pitch_sensed", "Pitch as sensed", "deg", "body", pts([math.degrees(f["pitch"]) for f in sf], nd=3))
    return out


def senses_block(model):
    f = model["feet"]
    return {"feet_range_kpa": f["range"], "touch_on_kpa": f["touch_on"], "touch_off_kpa": f["touch_off"]}


def check_blocks(results, checks):
    out = []
    for c, r in zip(checks, results):
        d = {"id": c.id, "part": c.part}
        if c.title:
            d["title"] = c.title
        d.update(status=r.status, detail=" ".join(str(r.detail).split()))
        if r.t is not None:
            d["t"] = round(float(r.t), 3)
        out.append(d)
    return out


# --- trace.json -------------------------------------------------------------------------------------
def _area(poly):
    return sum(poly[i][0] * poly[(i + 1) % len(poly)][1] - poly[(i + 1) % len(poly)][0] * poly[i][1]
               for i in range(len(poly))) / 2.0


def _clip(poly, n):
    """A polygon with more than n vertices loses, one at a time, the vertex that costs the least area."""
    poly = list(poly)
    while len(poly) > n:
        k = min(range(len(poly)), key=lambda i: _area(poly[:i] + poly[i + 1:]) * -1)
        del poly[k]
    return poly


def ints(a, k):
    return [round(float(v) * k) for v in a]


def frame_row(i, st, sf=None):
    row = [i * (1000 // runfmt.RATE)]
    x, y, z, yaw, pitch, roll = st.pose
    row += ints([x, y, z], U) + [round(math.degrees(a) * CD) for a in (yaw, pitch, roll)]
    legs = st.legs.copy()
    for k, down in enumerate(st.touch_feet):    # a foot that carries is drawn where its bulb meets the ground: the give of the foot (a millimetre or more) is not drawn
        if down:
            legs[k, 3, 2] = 0.0 if st.foot_ground is None else st.foot_ground[k]
    row += ints(st.corners.reshape(-1), U) + ints(st.head, U) + ints(legs.reshape(-1), U)
    row += [int(v) for v in st.touch_feet]
    row += ints(st.com, U)
    poly = _clip([(round(px * U), round(py * U)) for px, py in st.support], runfmt.MAX_SUPPORT)
    row += [len(poly)] + [c for p in poly for c in p] + [0] * (2 * (runfmt.MAX_SUPPORT - len(poly)))
    row += [0] * runfmt.MAX_PEOPLE + [0] * (3 * runfmt.MAX_PEOPLE)
    if sf is not None:   # the senses: the touch and the trust as sensed, the centre of pressure as sensed in the room
        row += sf["touch"] + sf["trusted"]
        if sf["cop"]:
            cx, cy, c, s = sf["cop"][0], sf["cop"][1], math.cos(yaw), math.sin(yaw)
            row += [1, round((x + c * cx - s * cy) * U), round((y + s * cx + c * cy) * U)]
        else:
            row += [0, 0, 0]
        row += [round(p * 100) for p in sf["pressure"]] + sf["full"]
    return row


# --- the whole run ----------------------------------------------------------------------------------
def build(sc, run, results, seed, floor, started, ident=None, url=None, commit=None, branch=None):
    model = run.model
    n = len(run.sim.frames)
    duration = (n - 1) / runfmt.RATE
    started = started or datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    doc = {
        "schema": 1,
        "run": {
            "id": ident or "local-%s-%s" % (started.replace("-", "").replace(":", ""), sc.NAME),
            "started_utc": started,
            "duration_s": duration,
            "commit": commit or git("rev-parse", "HEAD"),
            "branch": branch or git("branch", "--show-current"),
            "url": url,
            "scenario": sc.NAME,
            "seed": seed,
            "floor": floor,
            "controllers": [{"name": "legs", "kind": "native"}, {"name": "link", "kind": "native"}],
        },
        "robot": robot_block(model, run.sim.floor.mass),
        "checks": check_blocks(results, sc.CHECKS),
        "timeline": [dict(e, t=round(e["t"], 6)) for e in run.timeline],
        "senses": senses_block(model),
        "series": series_block(run),
    }
    if run.sim.ground is not None:       # optional: a run on flat ground has no such member (run-json.md, "The ground")
        doc["ground"] = {"pieces": run.sim.ground.describe()}
    for e in doc["timeline"]:
        e["t"] = min(e["t"], duration)
    frames = [frame_row(i, f[1], run.sim.sense.frames[i]) for i, f in enumerate(run.sim.frames)]
    trace = runfmt.trace_text([s["name"] for s in model["legs"]], frames, senses=True)
    console = "".join("[%7.3f] %s %s\n" % (e["t"], e["actor"], e["what"]) for e in doc["timeline"])
    return doc, trace, console


def write(out, doc, trace, console):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "run.json").write_text(json.dumps(doc, separators=(",", ":")) + "\n", encoding="utf-8")
    (out / "trace.json").write_text(trace, encoding="utf-8")
    (out / "console.log").write_text(console, encoding="utf-8")


def main(argv):
    ap = argparse.ArgumentParser(description="Runs a scenario and writes the run folder (schema 1).")
    ap.add_argument("--scenario", required=True)
    ap.add_argument("--param", action="append", default=[], metavar="KEY=VALUE",
                    help="a parameter of the scenario (a number), e.g. servo=22 for servo_silent; repeatable")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", help="the folder to write (default: build/runs/<run id>)")
    ap.add_argument("--floor", default="quasi-static", choices=("quasi-static", "mujoco"))
    ap.add_argument("--started", help="start time, ISO 8601 with Z (default: now); it also fixes the id")
    ap.add_argument("--id", help="the run id (default: local-<start>-<scenario>); CI gives one that names its own run")
    ap.add_argument("--url", help="the page of the run in CI (default: none)")
    ap.add_argument("--commit", help="the commit to record (default: HEAD; in CI a pull request is checked out as a merge)")
    ap.add_argument("--branch", help="the branch to record (default: the current one)")
    ap.add_argument("--check", action="store_true", help="exit 0 only if no check failed and the folder is valid")
    a = ap.parse_args(argv)
    if a.started and not re.fullmatch(r"\d{4}-\d\d-\d\dT\d\d:\d\d:\d\dZ", a.started):
        ap.error("--started must look like 2026-12-20T08:00:00Z")
    if a.id and not re.fullmatch(r"[A-Za-z0-9._-]+", a.id):
        ap.error("--id may hold only letters, digits, . _ -")
    if a.floor == "mujoco":
        print("run.py: the second floor (mujoco) is task 2.6 of the plan and does not exist yet", file=sys.stderr)
        return 2
    sc = scn.load_scenario(a.scenario)
    sim = scn.Sim(a.seed, a.floor, getattr(sc, "GROUND", None))
    for p in a.param:
        key, eq, val = p.partition("=")
        if not eq or not key.isidentifier():
            ap.error("--param wants KEY=VALUE, found %r" % p)
        try:
            sim.params[key] = int(val)
        except ValueError:
            try:
                sim.params[key] = float(val)
            except ValueError:
                ap.error("--param %s: %r is not a number" % (key, val))
    sc.script(sim)
    run = sim.finish()
    results = [c(run) for c in sc.CHECKS]
    doc, trace, console = build(sc, run, results, a.seed, a.floor, a.started, a.id, a.url or None, a.commit, a.branch)
    out = Path(a.out) if a.out else ROOT / "build" / "runs" / doc["run"]["id"]
    write(out, doc, trace, console)
    problems = _checker().check_run_dir(out)
    for c in doc["checks"]:
        print("%-5s %-18s %s" % (c["status"], c["id"], c["detail"]))
    for p in problems:
        print("invalid: " + p, file=sys.stderr)
    print(out)
    failed = [c["id"] for c in doc["checks"] if c["status"] == "fail"]
    if problems:
        return 1
    return 1 if a.check and failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
