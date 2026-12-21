"""Reading a run folder for the site: the run, the decoded trace, the series (standard library only).

The validator `emu/check-run-json.py` owns the format (checks, decoding of the deltas); this file imports it
instead of reading the trace a second time.
"""
import importlib.util
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
RATE = 20
STATE_WORDS = {0: "rest", 1: "standing up", 2: "standing", 3: "walking", 4: "sitting down", 5: "fault"}
HOLD_UNITS = ("state", "count")     # series whose value is held until the next point instead of interpolated


def _load_checker():
    spec = importlib.util.spec_from_file_location("check_run_json", HERE.parent / "check-run-json.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


checker = _load_checker()


def validate(run_dir):
    """The list of problems of a run folder (empty if it is valid)."""
    return checker.check_run_dir(run_dir)


class Run:
    """A run folder, read: .run (run.json), .trace (trace.json), .console (text), .frames (decoded, see frame())."""

    def __init__(self, folder):
        self.folder = Path(folder)
        self.run = json.loads((self.folder / "run.json").read_text(encoding="utf-8"))
        self.trace = json.loads((self.folder / "trace.json").read_text(encoding="utf-8"))
        self.console = (self.folder / "console.log").read_text(encoding="utf-8")
        self._frames = None

    @property
    def id(self):
        return self.run["run"]["id"]

    @property
    def duration(self):
        return float(self.run["run"]["duration_s"])

    @property
    def has_senses(self):
        """The run records the senses (run-json.md, "The senses"); a run made before that has none and replays as it did."""
        return "senses" in self.run

    @property
    def has_ground(self):
        """The run has a ground of pieces (run-json.md, "The ground"); a run on flat ground has none and replays as it did."""
        return "ground" in self.run

    @property
    def counts(self):
        c = {"pass": 0, "fail": 0, "skip": 0}
        for ch in self.run["checks"]:
            c[ch["status"]] += 1
        return c

    @property
    def result(self):
        c = self.counts
        return "failed" if c["fail"] else "passed"

    def frames(self):
        """Every frame decoded to a dict, in millimetres and radians (see frame_dict)."""
        if self._frames is None:
            rows = checker.decode_frames(self.trace)
            sl = {n: (o, s) for n, o, s, _ in checker.layout_slices(self.trace["layout"])[0]}
            rng = self.run["senses"]["feet_range_kpa"] if self.has_senses else None
            self._frames = [frame_dict(r, sl, self.trace, rng) for r in rows]
        return self._frames

    def frame_index(self, t):
        n = len(self.frames())
        return max(0, min(n - 1, int(math.floor(t * RATE + 1e-6))))

    def series(self, name):
        s = self.run["series"].get(name)
        return s["points"] if s else None

    def first_failure_time(self):
        """The time of the first failed check: its own `t` if it has one, else (a check without) the first event of
        the same part that is not a command or a state change. None if there is none."""
        failed = [c for c in self.run["checks"] if c["status"] == "fail"]
        if not failed:
            return None
        timed = [float(c["t"]) for c in failed if "t" in c]
        if timed:
            return min(timed)
        part = failed[0]["part"]
        for e in self.run["timeline"]:
            if e["part"] == part and not e["what"].startswith(("command:", "state:")):
                return float(e["t"])
        return None


def frame_dict(row, sl, trace, feet_range=None):
    def f(name):
        o, s = sl[name]
        return row[o:o + s]
    pose = f("pose")
    legs = f("legs")
    sup = f("support")
    n = sup[0]
    mp = trace.get("max_people", 0)
    people = []
    if mp and "people" in sl:
        pp, pl = f("people_present"), f("people")
        for k in range(mp):
            people.append((pp[k], pl[3 * k] / 10.0, pl[3 * k + 1] / 10.0, pl[3 * k + 2] / 100.0 * math.pi / 180.0))
    sensed = None
    if "touch_sensed" in sl:
        cs = f("cop_sensed")
        sensed = {"touch": list(f("touch_sensed")), "trusted": list(f("trusted")),
                  "kpa": [v / 100.0 for v in f("pressure_sensed")], "full": list(f("at_end_of_scale")),
                  "range": feet_range,
                  "cop": (cs[1] / 10.0, cs[2] / 10.0) if cs[0] else None}
    return {
        "sensed": sensed,
        "pos": (pose[0] / 10.0, pose[1] / 10.0, pose[2] / 10.0),
        "yaw": pose[3] / 100.0 * math.pi / 180.0,
        "corners": [tuple(v / 10.0 for v in f("corners")[3 * k:3 * k + 3]) for k in range(4)],
        "head": tuple(v / 10.0 for v in f("head")),
        "legs": [[tuple(v / 10.0 for v in legs[12 * i + 3 * k:12 * i + 3 * k + 3]) for k in range(4)]
                 for i in range(8)],
        "touch": list(f("touch")),
        "com": tuple(v / 10.0 for v in f("com")),
        "support": [(sup[1 + 2 * j] / 10.0, sup[2 + 2 * j] / 10.0) for j in range(n)],
        "people": people,
    }


def series_at(points, unit, t):
    """The value of a series at time t: held for a state or a count, linear between two points for the rest;
    None before the first point or where the value is null."""
    if not points or t < points[0][0]:
        return None
    lo, hi = 0, len(points) - 1
    while lo < hi:                       # the last point with time <= t
        mid = (lo + hi + 1) // 2
        if points[mid][0] <= t:
            lo = mid
        else:
            hi = mid - 1
    t0, v0 = points[lo]
    if v0 is None or unit in HOLD_UNITS or lo == len(points) - 1:
        return v0
    t1, v1 = points[lo + 1]
    if v1 is None or t1 <= t0:
        return v0
    return v0 + (v1 - v0) * (t - t0) / (t1 - t0)
