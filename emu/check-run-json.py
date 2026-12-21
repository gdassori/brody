#!/usr/bin/env python3
"""Validates a run folder against the run.json contract (schema 1, docs/campaign/run-json.md).

usage: check-run-json.py RUN_DIR
         exit 0 if the run is valid; 1 otherwise, one line on stderr for each problem, naming the field
       check-run-json.py --same RUN_A RUN_B
         exit 0 if the two runs are identical outside the volatile fields (run.id, run.started_utc,
         run.url); 1 and the fields that differ otherwise

Standard library only.
"""
import json
import re
import sys
from pathlib import Path

RATE = 20
FRAME_MS = 1000 // RATE
STATUS = ("pass", "fail", "skip")
FLOORS = ("quasi-static", "mujoco")
ACTORS = ("env", "host", "body")
VOLATILE = (("run", "id"), ("run", "started_utc"), ("run", "url"))
LEG_POINTS = ["coxa", "femur", "tibia", "foot"]
# the fields every trace layout has, with the size they must have (None: computed from the header)
REQUIRED_LAYOUT = {"t_ms": 1, "pose": 6, "corners": 12, "head": 3, "legs": 8 * 4 * 3, "touch": 8,
                   "com": 3, "support": None}
MAX_REPORTED = 40
# a run that records the senses (docs/campaign/run-json.md, "The senses"): the fields of its trace and its series
SENSES_LAYOUT = {"touch_sensed": 8, "trusted": 8, "cop_sensed": 3, "pressure_sensed": 8, "at_end_of_scale": 8}
SENSES_SERIES = {"cop_x": "mm", "cop_y": "mm", "cop_valid": "flag", "cop_floor_x": "mm", "cop_floor_y": "mm",
                 "roll_sensed": "deg", "pitch_sensed": "deg"}
TRUST_EVENT = re.compile(r"sensor of foot (\S+) is (not trusted|trusted again)")


def is_num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def is_int(v):
    return isinstance(v, int) and not isinstance(v, bool)


class Report:
    def __init__(self):
        self.lines = []

    def add(self, path, msg):
        self.lines.append("%s: %s" % (path, msg))

    def need(self, d, key, check, what, path, nullable=False):
        """d[key] must exist and satisfy check(value); returns the value or None."""
        here = "%s.%s" % (path, key) if path else key
        if not isinstance(d, dict) or key not in d:
            self.add(here, "missing")
            return None
        v = d[key]
        if v is None and nullable:
            return None
        if not check(v):
            self.add(here, "must be %s, got %s" % (what, short(v)))
            return None
        return v


def short(v):
    s = json.dumps(v)
    return s if len(s) <= 40 else s[:37] + "..."


def is_str(v):
    return isinstance(v, str)


def is_obj(v):
    return isinstance(v, dict)


def is_list(v):
    return isinstance(v, list)


def one_line(v):
    return isinstance(v, str) and "\n" not in v


# ---------------------------------------------------------------- run.json

def check_run(d, r):
    """Returns the duration of the run (or None) and the names of the legs (or None)."""
    if not isinstance(d, dict):
        r.add("run.json", "must be an object")
        return None, None, None
    if "schema" not in d:
        r.add("schema", "missing")
    elif d["schema"] != 1 or isinstance(d["schema"], bool):
        r.add("schema", "must be 1, got %s" % short(d["schema"]))

    run = r.need(d, "run", is_obj, "an object", "")
    duration = None
    if run is not None:
        v = r.need(run, "id", lambda x: is_str(x) and re.fullmatch(r"[A-Za-z0-9._-]+", x),
                   "a string of [A-Za-z0-9._-]", "run")
        r.need(run, "started_utc", lambda x: is_str(x) and re.fullmatch(r"\d{4}-\d\d-\d\dT\d\d:\d\d:\d\dZ", x),
               "a time like 2026-12-20T08:00:00Z", "run")
        duration = r.need(run, "duration_s", lambda x: is_num(x) and x >= 0, "a number of seconds, 0 or more", "run")
        for k in ("commit", "branch", "url"):
            r.need(run, k, is_str, "a string or null", "run", nullable=True)
        r.need(run, "scenario", is_str, "a string", "run")
        r.need(run, "seed", is_int, "an integer", "run")
        r.need(run, "floor", lambda x: x in FLOORS, "one of %s" % (FLOORS,), "run")
        ctl = r.need(run, "controllers", is_list, "a list", "run")
        for i, c in enumerate(ctl or []):
            w = "run.controllers[%d]" % i
            if not isinstance(c, dict):
                r.add(w, "must be an object")
                continue
            r.need(c, "name", is_str, "a string", w)
            r.need(c, "kind", is_str, "a string", w)

    legs = check_robot(d, r)

    checks = r.need(d, "checks", is_list, "a list", "")
    ids = {}
    for i, c in enumerate(checks or []):
        w = "checks[%d]" % i
        if not isinstance(c, dict):
            r.add(w, "must be an object")
            continue
        cid = r.need(c, "id", lambda x: is_str(x) and x != "", "a non-empty string", w)
        if cid is not None:
            if cid in ids:
                r.add(w + ".id", "duplicate of checks[%d].id (%r)" % (ids[cid], cid))
            ids.setdefault(cid, i)
        r.need(c, "part", is_str, "a string", w)
        s = r.need(c, "status", lambda x: x in STATUS, "one of %s" % (STATUS,), w)
        det = r.need(c, "detail", one_line, "a one-line string", w)
        if s == "skip" and det == "":
            r.add(w + ".detail", "a skipped check must say why")
        if "title" in c and not is_str(c["title"]):
            r.add(w + ".title", "must be a string")
        if "t" in c:
            if not (is_num(c["t"]) and c["t"] >= 0):
                r.add(w + ".t", "must be a number of seconds, 0 or more")
            elif duration is not None and c["t"] > duration:
                r.add(w + ".t", "%s is after the end of the run (%s s)" % (c["t"], duration))

    tl = r.need(d, "timeline", is_list, "a list", "")
    prev = None
    for i, e in enumerate(tl or []):
        w = "timeline[%d]" % i
        if not isinstance(e, dict):
            r.add(w, "must be an object")
            continue
        t = r.need(e, "t", lambda x: is_num(x) and x >= 0, "a number of seconds, 0 or more", w)
        r.need(e, "actor", lambda x: x in ACTORS, "one of %s" % (ACTORS,), w)
        r.need(e, "part", is_str, "a string", w)
        r.need(e, "what", one_line, "a one-line string", w)
        if t is not None:
            if prev is not None and t < prev:
                r.add(w + ".t", "goes back in time (%s after %s)" % (t, prev))
            prev = t
            if duration is not None and t > duration:
                r.add(w + ".t", "%s is after the end of the run (%s s)" % (t, duration))

    ser = r.need(d, "series", is_obj, "an object", "")
    for name, s in (ser or {}).items():
        w = "series.%s" % name
        if not isinstance(s, dict):
            r.add(w, "must be an object")
            continue
        r.need(s, "unit", is_str, "a string", w)
        r.need(s, "part", is_str, "a string", w)
        pts = r.need(s, "points", is_list, "a list", w)
        prev = None
        for j, p in enumerate(pts or []):
            pw = "%s.points[%d]" % (w, j)
            if not (isinstance(p, list) and len(p) == 2 and is_num(p[0]) and (is_num(p[1]) or p[1] is None)):
                r.add(pw, "must be [time, value], got %s" % short(p))
                break
            if prev is not None and p[0] < prev:
                r.add(pw, "goes back in time (%s after %s)" % (p[0], prev))
                break
            prev = p[0]
            if p[0] < 0 or (duration is not None and p[0] > duration):
                r.add(pw, "time %s is outside the run (0 to %s s)" % (p[0], duration))
                break
    senses = check_senses(d, r, legs)
    check_ground(d, r, legs)
    return duration, legs, senses


# The ground (optional): the pieces of the floor, in metres and degrees (the stiffness in N/m), and the words of the events of
# the floor on it (docs/campaign/run-json.md, "The ground"). Each kind of piece: its fields and what each must be.
GROUND_PIECES = {
    "sill": {"x": "any", "width": "positive", "height": "positive"},
    "step": {"x": "any", "height": "nonzero"},
    "ramp": {"x": "any", "angle": "angle", "length?": "positive"},
    "carpet": {"x": "any", "width": "positive", "stiffness": "positive", "limit": "positive"},
}
GROUND_EVENT = re.compile(r"a foot (?:touches early|hits a side face|finds nothing): (\w+)[ ,]|the body tilts beyond|the centre of mass leaves the support")
GROUND_FIELD = {"any": lambda v: is_num(v), "positive": lambda v: is_num(v) and v > 0, "nonzero": lambda v: is_num(v) and v != 0,
                "angle": lambda v: is_num(v) and 0 < v < 45}
GROUND_WHAT = {"any": "a number of metres", "positive": "a positive number", "nonzero": "a number other than zero",
               "angle": "an angle in degrees above 0 and below 45"}


def check_ground(d, r, legs):
    """The member `ground` (optional) and the events that only a ground can have."""
    tl = d.get("timeline") if isinstance(d.get("timeline"), list) else []
    if "ground" not in d:
        for i, e in enumerate(tl):
            if isinstance(e, dict) and isinstance(e.get("what"), str) and GROUND_EVENT.match(e["what"]):
                r.add("timeline[%d].what" % i, "is an event of a ground of pieces but the run has no `ground`")
                break
        return
    g = r.need(d, "ground", is_obj, "an object", "")
    if g is None:
        return
    pieces = r.need(g, "pieces", lambda x: is_list(x) and len(x) > 0, "a list of at least one piece", "ground")
    for i, p in enumerate(pieces or []):
        w = "ground.pieces[%d]" % i
        if not is_obj(p):
            r.add(w, "must be an object")
            continue
        kind = p.get("kind")
        spec = GROUND_PIECES.get(kind) if isinstance(kind, str) else None
        if spec is None:
            r.add(w + ".kind", "must be one of %s, got %s" % (", ".join(sorted(GROUND_PIECES)), short(kind)))
            continue
        for k, how in spec.items():
            opt = k.endswith("?")
            k = k.rstrip("?")
            if k not in p:
                if not opt:
                    r.add(w + "." + k, "missing")
            elif not GROUND_FIELD[how](p[k]):
                r.add(w + "." + k, "must be %s, got %s" % (GROUND_WHAT[how], short(p[k])))
        extra = sorted(set(p) - {k.rstrip("?") for k in spec} - {"kind"})
        if extra:
            r.add(w, "has fields that a %s has not: %s" % (kind, ", ".join(extra)))
    for i, e in enumerate(tl):
        m = GROUND_EVENT.match(e["what"]) if isinstance(e, dict) and isinstance(e.get("what"), str) else None
        if m and m.group(1) and legs is not None and m.group(1) not in legs:
            r.add("timeline[%d].what" % i, "names the foot %r, which is not a leg of the robot" % m.group(1))


def check_senses(d, r, legs):
    """The block `senses` (optional), the series that go with it and the events of trust. Returns the final trust of
    each foot as the events say (a list of 8 flags), or None if the run does not record the senses."""
    if "senses" not in d:
        return None
    sn = r.need(d, "senses", is_obj, "an object", "")
    if sn is None:
        return None
    for k in ("feet_range_kpa", "touch_on_kpa", "touch_off_kpa"):
        r.need(sn, k, lambda x: is_num(x) and x > 0, "a positive number of kPa", "senses")
    ser = d.get("series") if isinstance(d.get("series"), dict) else {}
    names = ["pressure_%s" % n for n in (legs or [])] + list(SENSES_SERIES)
    for name in names:
        want = "kPa" if name.startswith("pressure_") else SENSES_SERIES[name]
        if name not in ser:
            r.add("series", "has no series %r (the run records the senses)" % name)
        elif isinstance(ser[name], dict) and ser[name].get("unit") != want:
            r.add("series.%s.unit" % name, "must be %r, got %s" % (want, short(ser[name].get("unit"))))
    if legs is None:
        return None
    state = [True] * 8
    for i, e in enumerate(d.get("timeline") if isinstance(d.get("timeline"), list) else []):
        m = TRUST_EVENT.fullmatch(e.get("what", "")) if isinstance(e, dict) and isinstance(e.get("what"), str) else None
        if not m:
            continue
        w = "timeline[%d]" % i
        if m.group(1) not in legs:
            r.add(w + ".what", "names the foot %r, which is not a leg of the robot" % m.group(1))
            continue
        k, trusted = legs.index(m.group(1)), m.group(2) == "trusted again"
        if state[k] == trusted:
            r.add(w + ".what", "foot %s is %s twice in a row" % (m.group(1), "trusted" if trusted else "not trusted"))
        state[k] = trusted
    return state


def check_robot(d, r):
    rb = r.need(d, "robot", is_obj, "an object", "")
    if rb is None:
        return None
    legs = r.need(rb, "legs", is_list, "a list", "robot")
    names = []
    if legs is not None:
        if len(legs) != 8:
            r.add("robot.legs", "must hold 8 legs, got %d" % len(legs))
        for i, lg in enumerate(legs):
            w = "robot.legs[%d]" % i
            if not isinstance(lg, dict):
                r.add(w, "must be an object")
                continue
            n = r.need(lg, "name", lambda x: is_str(x) and x != "", "a non-empty string", w)
            if n is not None:
                if n in names:
                    r.add(w + ".name", "duplicate leg name %r" % n)
                names.append(n)
            r.need(lg, "number", is_int, "an integer", w)
            r.need(lg, "bus", is_str, "a string", w)
            r.need(lg, "mount", lambda x: isinstance(x, list) and len(x) == 2 and all(map(is_int, x)),
                   "[x, y] in whole tenths of a millimetre", w)
            r.need(lg, "angle", is_int, "an integer, in hundredths of a degree", w)
    ln = r.need(rb, "lengths", is_obj, "an object", "robot")
    for k in ("coxa", "femur", "tibia"):
        if ln is not None:
            r.need(ln, k, lambda x: is_int(x) and x > 0, "a positive integer, in tenths of a millimetre", "robot.lengths")
    ms = r.need(rb, "masses", is_obj, "an object", "robot")
    for k in ("servo", "head", "total"):
        if ms is not None:
            r.need(ms, k, lambda x: is_int(x) and x >= 0, "an integer, in grams", "robot.masses")
    r.need(rb, "params_sha256", lambda x: is_str(x) and re.fullmatch(r"[0-9a-f]{64}", x),
           "64 lower-case hex digits", "robot")
    return names if legs is not None else None


# ---------------------------------------------------------------- trace.json

def layout_slices(layout):
    """[(name, offset, size, delta)] and the frame length; None if the layout is not usable."""
    out, o = [], 0
    for e in layout:
        out.append((e["name"], o, e["size"], bool(e.get("delta", False))))
        o += e["size"]
    return out, o


def decode_frames(trace):
    """The frames of a (valid) trace with every `delta` field turned into absolute values."""
    sl, _ = layout_slices(trace["layout"])
    out, prev = [], None
    for fr in trace["frames"]:
        row = list(fr)
        if prev is not None:
            for _, o, size, delta in sl:
                if delta:
                    for j in range(o, o + size):
                        row[j] = prev[j] + fr[j]
        out.append(row)
        prev = row
    return out


def field(trace, frame, name):
    """The slice of a decoded frame that holds the field `name`."""
    for n, o, size, _ in layout_slices(trace["layout"])[0]:
        if n == name:
            return frame[o:o + size]
    raise KeyError(name)


def check_trace(t, r, duration, leg_names, senses=None, has_senses=None):
    if not isinstance(t, dict):
        r.add("trace", "trace.json must be an object")
        return
    if "schema" not in t:
        r.add("trace.schema", "missing")
    elif t["schema"] != 1 or isinstance(t["schema"], bool):
        r.add("trace.schema", "must be 1, got %s" % short(t["schema"]))
    r.need(t, "rate_hz", lambda x: x == RATE and is_int(x), "%d (the fixed rate)" % RATE, "trace")
    tl = r.need(t, "legs", lambda x: isinstance(x, list) and all(is_str(n) for n in x), "a list of 8 names", "trace")
    if tl is not None:
        if len(tl) != 8:
            r.add("trace.legs", "must hold 8 legs, got %d" % len(tl))
        elif leg_names is not None:
            for i, (a, b) in enumerate(zip(tl, leg_names)):
                if a != b:
                    r.add("trace.legs[%d]" % i, "is %r, robot.legs[%d].name is %r" % (a, i, b))
    r.need(t, "leg_points", lambda x: x == LEG_POINTS, "%s" % (LEG_POINTS,), "trace")
    cap = r.need(t, "max_support", lambda x: is_int(x) and x >= 3, "an integer, 3 or more", "trace")
    npeople = r.need(t, "max_people", lambda x: is_int(x) and x >= 0, "an integer, 0 or more", "trace")
    units = r.need(t, "units", is_obj, "an object", "trace")
    if units is not None:
        for k, v in (("time", "ms"), ("length", "0.1 mm"), ("angle", "0.01 deg")):
            if units.get(k) != v:
                r.add("trace.units.%s" % k, "must be %r, got %s" % (v, short(units.get(k))))
    layout = r.need(t, "layout", is_list, "a list", "trace")
    frames = r.need(t, "frames", is_list, "a list", "trace")
    n = r.need(t, "frame_count", lambda x: is_int(x) and x >= 0, "an integer, 0 or more", "trace")
    if frames is not None and n is not None and n != len(frames):
        r.add("trace.frame_count", "is %d but trace.frames holds %d frames" % (n, len(frames)))
    if frames is not None and duration is not None:
        tdur = max(len(frames) - 1, 0) / RATE
        if abs(tdur - duration) > 1.0 / RATE + 1e-9:
            r.add("trace.frames", "the trace lasts %.2f s (%d frames), run.duration_s is %s"
                  % (tdur, len(frames), duration))
    if layout is None or frames is None:
        return

    ok = True
    sizes = {}
    for i, e in enumerate(layout):
        w = "trace.layout[%d]" % i
        if not (isinstance(e, dict) and is_str(e.get("name")) and is_int(e.get("size")) and e["size"] > 0
                and ("delta" not in e or isinstance(e["delta"], bool))):
            r.add(w, "must be {name, size, delta}, got %s" % short(e))
            ok = False
            continue
        if e["name"] in sizes:
            r.add(w + ".name", "duplicate %r" % e["name"])
            ok = False
        sizes[e["name"]] = e["size"]
    if not ok:
        return
    for name, size in REQUIRED_LAYOUT.items():
        if name not in sizes:
            r.add("trace.layout", "has no field %r" % name)
            ok = False
        elif size is not None and sizes[name] != size:
            r.add("trace.layout.%s" % name, "size must be %d, got %d" % (size, sizes[name]))
            ok = False
    if cap is not None and "support" in sizes and sizes["support"] != 1 + 2 * cap:
        r.add("trace.layout.support", "size must be 1 + 2 * max_support = %d, got %d" % (1 + 2 * cap, sizes["support"]))
        ok = False
    if ("people" in sizes) != ("people_present" in sizes):
        r.add("trace.layout", "people and people_present go together")
        ok = False
    elif "people" in sizes and npeople is not None:
        if sizes["people_present"] != npeople:
            r.add("trace.layout.people_present", "size must be max_people = %d, got %d" % (npeople, sizes["people_present"]))
            ok = False
        if sizes["people"] != 3 * npeople:
            r.add("trace.layout.people", "size must be 3 * max_people = %d, got %d" % (3 * npeople, sizes["people"]))
            ok = False
    elif "people" not in sizes and npeople:
        r.add("trace.layout", "max_people is %d but there are no people fields" % npeople)
        ok = False
    present = [n for n in SENSES_LAYOUT if n in sizes]
    if present and len(present) != len(SENSES_LAYOUT):
        r.add("trace.layout", "%s go together: found only %s" % (", ".join(SENSES_LAYOUT), ", ".join(present)))
        ok = False
    for n in present:
        if sizes[n] != SENSES_LAYOUT[n]:
            r.add("trace.layout.%s" % n, "size must be %d, got %d" % (SENSES_LAYOUT[n], sizes[n]))
            ok = False
    if has_senses is not None and bool(present) != has_senses:
        r.add("trace.layout", "has %s the fields of the senses but run.json has %s `senses`"
              % ("" if present else "no", "a" if has_senses else "no"))
        ok = False
    if not ok:
        return

    sl, length = layout_slices(layout)
    where = {n: (o, size) for n, o, size, _ in sl}
    reported = 0
    for i, fr in enumerate(frames):
        w = "trace.frames[%d]" % i
        if not isinstance(fr, list):
            r.add(w, "must be a list of integers")
            continue
        if len(fr) != length:
            r.add(w, "has %d numbers, the layout declares %d" % (len(fr), length))
            reported += 1
        else:
            bad = next((j for j, v in enumerate(fr) if not is_int(v)), None)
            if bad is not None:
                r.add("%s[%d]" % (w, bad), "must be an integer, got %s" % short(fr[bad]))
                reported += 1
                continue

            def seg(name):
                o, size = where[name]
                return fr[o:o + size]
            if seg("t_ms")[0] != i * FRAME_MS:
                r.add(w + ".t_ms", "must be %d (frame %d at %d frames a second), got %d"
                      % (i * FRAME_MS, i, RATE, seg("t_ms")[0]))
                reported += 1
            for j, v in enumerate(seg("touch")):
                if v not in (0, 1):
                    r.add("%s.touch[%d]" % (w, j), "must be 0 or 1, got %d" % v)
                    reported += 1
            for name in (SENSES_LAYOUT if "touch_sensed" in where else ()):
                vals = seg(name)[:1] if name == "cop_sensed" else ([] if name == "pressure_sensed" else seg(name))
                for j, v in enumerate(vals):
                    if v not in (0, 1):
                        r.add("%s.%s[%d]" % (w, name, j), "must be 0 or 1, got %d" % v)
                        reported += 1
            if "people_present" in where:
                for j, v in enumerate(seg("people_present")):
                    if v not in (0, 1):
                        r.add("%s.people_present[%d]" % (w, j), "must be 0 or 1, got %d" % v)
                        reported += 1
            if not 0 <= seg("support")[0] <= (cap or 0):
                r.add(w + ".support[0]", "the number of vertices must be 0 to %s, got %d" % (cap, seg("support")[0]))
                reported += 1
        if reported >= MAX_REPORTED:
            r.add("trace.frames", "too many problems, the rest is not listed")
            break
    if "trusted" in where and frames and senses is not None and reported == 0:
        o, size = where["trusted"]
        last = frames[-1][o:o + size]
        for k in range(size):
            if bool(last[k]) != senses[k]:
                r.add("trace.frames[%d].trusted[%d]" % (len(frames) - 1, k),
                      "is %d but the events of the timeline leave the sensor of foot %s %s"
                      % (last[k], (leg_names or [str(k)])[k], "trusted" if senses[k] else "not trusted"))


# ---------------------------------------------------------------- one run

def load_json(path, r, label):
    if not path.is_file():
        r.add(label, "missing")
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (ValueError, OSError) as e:
        r.add(label, "is not valid JSON: %s" % e)
        return None


def check_run_dir(root):
    """The list of problems of a run folder (empty if it is valid)."""
    root = Path(root)
    r = Report()
    d = load_json(root / "run.json", r, "run.json")
    t = load_json(root / "trace.json", r, "trace.json")
    log = root / "console.log"
    if not log.is_file():
        r.add("console.log", "missing (it may be empty, but it must exist)")
    else:
        try:
            log.read_text(encoding="utf-8")
        except UnicodeDecodeError:
            r.add("console.log", "is not UTF-8 text")
    duration, legs, senses = (None, None, None)
    if d is not None:
        duration, legs, senses = check_run(d, r)
        senses_flag = isinstance(d, dict) and "senses" in d
    if t is not None:
        check_trace(t, r, duration, legs, senses, senses_flag if d is not None else None)
    return r.lines


# ---------------------------------------------------------------- two runs

def diff(a, b, path, out):
    if len(out) >= 10:
        return
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) | set(b)):
            here = "%s.%s" % (path, k) if path else k
            if k not in a:
                out.append("%s: only in the second run" % here)
            elif k not in b:
                out.append("%s: only in the first run" % here)
            else:
                diff(a[k], b[k], here, out)
    elif isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            out.append("%s: %d items against %d" % (path, len(a), len(b)))
            return
        for i, (x, y) in enumerate(zip(a, b)):
            diff(x, y, "%s[%d]" % (path, i), out)
    elif a != b or type(a) is not type(b):
        out.append("%s: %s against %s" % (path, short(a), short(b)))


def same(dir_a, dir_b):
    """The fields that differ between two runs outside the volatile ones."""
    out = []
    r = Report()
    docs = []
    for root in (Path(dir_a), Path(dir_b)):
        pair = []
        for name in ("run.json", "trace.json"):
            pair.append(load_json(root / name, r, "%s/%s" % (root, name)))
        log = root / "console.log"
        pair.append(log.read_text(encoding="utf-8") if log.is_file() else None)
        docs.append(pair)
    if r.lines:
        return r.lines
    for (path, key) in VOLATILE:
        for pair in docs:
            if isinstance(pair[0], dict) and isinstance(pair[0].get(path), dict):
                pair[0][path].pop(key, None)
    for i, base in enumerate(("", "trace", "console.log")):
        diff(docs[0][i], docs[1][i], base, out)
    return out


def main(argv):
    if len(argv) == 4 and argv[1] == "--same":
        problems = same(argv[2], argv[3])
        for p in problems:
            print(p, file=sys.stderr)
        return 1 if problems else 0
    if len(argv) == 2 and not argv[1].startswith("-"):
        problems = check_run_dir(argv[1])
        for p in problems:
            print(p, file=sys.stderr)
        return 1 if problems else 0
    print(__doc__, file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv))
