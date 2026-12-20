#!/usr/bin/env python3
"""Writes a synthetic schema-1 run folder, for testing the report site (docs/campaign/run-json.md).

usage: make-fixture.py OUT_DIR --variant walk|walk-failed|empty [--seconds N] [--seed S]
                       [--started 2026-12-20T08:00:00Z]

  walk         the body stands up, walks forward about 2 m on an alternating gait (four feet down, four in
               the air), then sits down; all checks pass
  walk-failed  the same, with a foot that slips: one failed check and the matching event
  empty        an almost empty run: three frames, no series, one skipped check

The same arguments give the same bytes, except the volatile fields under `run` (the start time and the id
that holds it); --started fixes them too. The lengths and the mounts come from params/robot.toml. The
geometry is a fixture's own: a leg is three segments in a vertical plane, two-link inverse kinematics,
knee up. It looks like a walk and it is self-consistent; it is not a model of the robot.
Standard library only.
"""
import argparse
import datetime
import hashlib
import json
import math
import random
import re
import sys
from pathlib import Path

try:
    import tomllib
except ImportError:  # pragma: no cover
    sys.exit("make-fixture.py needs Python 3.11 or later (tomllib)")

PARAMS = Path(__file__).resolve().parents[2] / "params" / "robot.toml"
RATE = 20                       # frames a second
SERVO_EVERY = 10                # the servo series have a point every 10 frames (2 a second): 72 series stay small
U = 10                          # units of length in a trace: tenths of a millimetre
CD = 100                        # units of angle: hundredths of a degree
MAX_SUPPORT = 8
MAX_PEOPLE = 1
VARIANTS = ("walk", "walk-failed", "empty")

# the schedule of a walk, in seconds
REST0, STAND, SIT, REST1 = 0.5, 2.0, 2.0, 0.5
RAMP = 1.0                      # the body speeds up and slows down over this time
SPEED = 100.0                   # mm/s in the steady walk: one stride of 100 mm in each cycle of 1 s
SWING, HALF = 0.4, 0.5          # a foot is in the air 0.4 s; the two groups of four alternate every 0.5 s
DISTANCE = 2000.0               # mm walked by default
SLIP_MM = 14.0

STATE = {"rest": 0, "standing up": 1, "standing": 2, "walking": 3, "sitting down": 4}


# ---------------------------------------------------------------- small maths

def smooth(u):
    u = min(1.0, max(0.0, u))
    return u * u * (3 - 2 * u)


def rot(yaw, pitch, roll):
    """Right-handed rotations about z, y and x (yaw, then pitch, then roll); degrees."""
    cy, sy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    cp, sp = math.cos(math.radians(pitch)), math.sin(math.radians(pitch))
    cr, sr = math.cos(math.radians(roll)), math.sin(math.radians(roll))
    rz = [[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]
    ry = [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]
    rx = [[1, 0, 0], [0, cr, -sr], [0, sr, cr]]
    return mul(rz, mul(ry, rx))


def mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def app(m, p):
    return [sum(m[i][k] * p[k] for k in range(3)) for i in range(3)]


def app_t(m, p):
    return [sum(m[k][i] * p[k] for k in range(3)) for i in range(3)]


def hull(pts):
    """Convex hull, counter-clockwise, of integer (x, y) points."""
    pts = sorted(set(pts))
    if len(pts) < 3:
        return pts

    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and ((h[-1][0] - h[-2][0]) * (p[1] - h[-2][1])
                                   - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0])) <= 0:
                h.pop()
            h.append(p)
        return h[:-1]
    return half(pts) + half(pts[::-1])


def margin(point, poly):
    """Distance in the same units from a point to the nearest edge of a counter-clockwise polygon;
    negative outside. 0 for fewer than three vertices."""
    if len(poly) < 3:
        return 0.0
    best = None
    for i, a in enumerate(poly):
        b = poly[(i + 1) % len(poly)]
        ex, ey = b[0] - a[0], b[1] - a[1]
        d = (ex * (point[1] - a[1]) - ey * (point[0] - a[0])) / math.hypot(ex, ey)
        best = d if best is None else min(best, d)
    return best


# ---------------------------------------------------------------- the parameters

def load_params():
    raw = PARAMS.read_bytes()
    p = tomllib.loads(raw.decode("utf-8"))
    return p, hashlib.sha256(raw).hexdigest()


class Robot:
    def __init__(self, p):
        leg, body, head = p["leg"], p["body"], p["head"]
        self.coxa, self.femur, self.tibia = leg["coxa"], leg["femur"], leg["tibia"]
        self.reach = leg["foot_reach"]
        self.lift = leg["foot_lift"]
        self.stand_z = body["underside_standing"]
        self.axis_z = leg["femur_axis_height"] - body["underside_standing"]   # above the underside
        self.length, self.width = body["length"], body["width"]
        self.head = (head["x"], 0.0, 2 * body["plate_thickness"] + body["plate_gap"] + head["height"] / 2)
        self.limits = p["limits"]
        self.legs = []
        for lg in p["legs"]:
            a = math.radians(lg["angle"])
            side = 1 if lg["mount"][1] > 0 else -1
            d0 = (math.sin(a), side * math.cos(a))
            self.legs.append({"name": lg["name"], "number": lg["number"], "bus": lg["bus"],
                              "mount": lg["mount"], "angle": lg["angle"], "d0": d0,
                              "group": 0 if lg["bus"] == "A" else 1})
        self.servo_mass = p["servo"]["mass"]
        self.head_mass = head["mass"]
        self.com = (6.0, 0.0, 35.0)  # centre of mass in the body frame: a fixture's choice

    def neutral(self, i):
        """Where the foot of leg i stands in the room when the body is at the origin."""
        lg = self.legs[i]
        return (lg["mount"][0] + self.reach * lg["d0"][0], lg["mount"][1] + self.reach * lg["d0"][1])

    def leg_points(self, i, f):
        """Two-link inverse kinematics, knee up, for the foot at f in the body frame (mm).
        Returns the points coxa, femur, tibia, foot and the three joint angles in degrees."""
        lg = self.legs[i]
        mx, my = lg["mount"]
        wx, wy = f[0] - mx, f[1] - my
        r = math.hypot(wx, wy)
        ux, uy = wx / r, wy / r
        d0 = lg["d0"]
        psi = math.degrees(math.atan2(d0[0] * uy - d0[1] * ux, d0[0] * ux + d0[1] * uy))
        rho, dz = r - self.coxa, f[2] - self.axis_z
        dd = math.hypot(rho, dz)
        l1, l2 = self.femur, self.tibia
        if not abs(l1 - l2) + 1 < dd < l1 + l2 - 1:
            raise ValueError("leg %s cannot reach: %.1f" % (lg["name"], dd))
        phi = math.atan2(dz, rho) + math.acos((l1 * l1 + dd * dd - l2 * l2) / (2 * l1 * dd))
        fem = (mx + self.coxa * ux, my + self.coxa * uy, self.axis_z)
        tib = (fem[0] + l1 * math.cos(phi) * ux, fem[1] + l1 * math.cos(phi) * uy,
               self.axis_z + l1 * math.sin(phi))
        along = (f[0] - tib[0]) * ux + (f[1] - tib[1]) * uy
        theta = math.atan2(f[2] - tib[2], along) - phi
        lim = self.limits
        ang = (psi, math.degrees(phi), math.degrees(theta))
        for v, key in zip(ang, ("coxa", "femur", "tibia")):
            if not lim[key][0] <= v <= lim[key][1]:
                raise ValueError("leg %s: %s at %.1f degrees is outside its limits" % (lg["name"], key, v))
        return [(mx, my, self.axis_z), fem, tib, tuple(f)], ang


# ---------------------------------------------------------------- the walk

class Walk:
    """Where the body and every foot are at time t."""

    def __init__(self, rb, seconds, slip):
        self.rb = rb
        self.tw0 = REST0 + STAND
        self.tw = seconds - (REST0 + STAND + SIT + REST1)
        self.dist = SPEED * (self.tw - RAMP)
        self.feet = [[] for _ in rb.legs]        # per foot: swings (t0, t1, p0, p1, slip)
        cur = [rb.neutral(i) for i in range(8)]
        k = 0
        while self.tw0 + HALF * k + SWING <= self.tw0 + self.tw:
            t0 = self.tw0 + HALF * k
            for i, lg in enumerate(rb.legs):
                if lg["group"] != k % 2:
                    continue
                n0 = rb.neutral(i)
                p1 = (self.body_x(t0 + SWING + 0.3) + n0[0], n0[1])
                self.feet[i].append([t0, t0 + SWING, cur[i], p1, None])
                cur[i] = p1
            k += 1
        self.slip = None
        if slip:
            # the foot R3 slides back in the middle of its fifth stance
            i = next(j for j, lg in enumerate(rb.legs) if lg["name"] == "R3")
            sw = self.feet[i][min(4, len(self.feet[i]) - 2)]
            sw[4] = (sw[1] + 0.1, 0.3, -SLIP_MM)
            nxt = self.feet[i][self.feet[i].index(sw) + 1]
            nxt[2] = (sw[3][0] - SLIP_MM, sw[3][1])
            self.slip = (i, sw[4][0])

    def body_x(self, t):
        tau, tw, v, r = t - self.tw0, self.tw, SPEED, RAMP
        if tau <= 0:
            return 0.0
        if tau < r:
            return v * tau * tau / (2 * r)
        if tau < tw - r:
            return v * (r / 2 + tau - r)
        if tau < tw:
            return self.dist - v * (tw - tau) ** 2 / (2 * r)
        return self.dist

    def speed(self, t):
        tau, tw, v, r = t - self.tw0, self.tw, SPEED, RAMP
        if tau <= 0 or tau >= tw:
            return 0.0
        return v * min(1.0, tau / r, (tw - tau) / r)

    def state(self, t):
        if t < REST0:
            return "rest"
        if t < self.tw0:
            return "standing up"
        if t < self.tw0 + self.tw:
            return "walking" if self.tw0 + 0.4 <= t < self.tw0 + self.tw - 0.4 else "standing"
        if t < self.tw0 + self.tw + SIT:
            return "sitting down"
        return "rest"

    def height(self, t):
        z = self.rb.stand_z
        if t < REST0:
            return 0.0
        if t < self.tw0:
            return z * smooth((t - REST0) / STAND)
        if t < self.tw0 + self.tw:
            return z
        return z * (1 - smooth((t - self.tw0 - self.tw) / SIT))

    def pose(self, t):
        """x, y, z in mm; yaw, pitch, roll in degrees."""
        vf = self.speed(t) / SPEED
        yaw = 0.6 * math.sin(2 * math.pi * t / 2.0) * vf
        pitch = 0.3 * math.sin(2 * math.pi * t / HALF) * vf
        roll = 0.5 * math.sin(2 * math.pi * t / (2 * HALF)) * vf
        return self.body_x(t), 0.0, self.height(t), yaw, pitch, roll

    def foot(self, i, t):
        """(x, y, z, touching) in the room, mm."""
        n0 = self.rb.neutral(i)
        pos = (n0[0], n0[1])
        for t0, t1, p0, p1, slip in self.feet[i]:
            if t < t0:
                break
            if t < t1:
                u = (t - t0) / (t1 - t0)
                s = smooth(u)
                lift = self.rb.lift * 0.5 * (1 - math.cos(2 * math.pi * u))
                return (p0[0] + (p1[0] - p0[0]) * s, p0[1] + (p1[1] - p0[1]) * s, lift, 0)
            pos = p1
            if slip is not None and t >= slip[0]:
                pos = (p1[0] + slip[2] * smooth((t - slip[0]) / slip[1]), p1[1])
        return (pos[0], pos[1], 0.0, 1)

    def person(self, t, total):
        """Present between a quarter and three quarters of the run, crossing the room ahead."""
        a, b = total * 0.25, total * 0.75
        if not a <= t <= b:
            return 0, 0.0, 0.0, 0.0
        return 1, 1500.0, 2000.0 - 4000.0 * (t - a) / (b - a), -90.0


class Rest:
    """The empty variant: the body lies on its belly and does nothing."""

    def __init__(self, rb):
        self.rb = rb
        self.slip = None
        self.tw0 = self.tw = 0.0
        self.dist = 0.0

    def state(self, t):
        return "rest"

    def pose(self, t):
        return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    def foot(self, i, t):
        n0 = self.rb.neutral(i)
        return (n0[0], n0[1], 0.0, 1)

    def person(self, t, total):
        return 0, 0.0, 0.0, 0.0


# ---------------------------------------------------------------- the frames

LAYOUT = [  # name, size, delta
    ("t_ms", 1, False), ("pose", 6, True), ("corners", 12, True), ("head", 3, True),
    ("legs", 96, True), ("touch", 8, False), ("com", 3, True),
    ("support", 1 + 2 * MAX_SUPPORT, False), ("people_present", MAX_PEOPLE, False),
    ("people", 3 * MAX_PEOPLE, True),
]


def frame_at(rb, w, i, total):
    t = i / RATE
    x, y, z, yaw, pitch, roll = w.pose(t)
    m = rot(yaw, pitch, roll)

    def room(p):
        q = app(m, p)
        return [x + q[0], y + q[1], z + q[2]]

    def ints(p):
        return [round(c * U) for c in p]
    row = [round(t * 1000)]
    row += ints([x, y, z]) + [round(yaw * CD), round(pitch * CD), round(roll * CD)]
    for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
        row += ints(room([sx * rb.length / 2, sy * rb.width / 2, 0.0]))
    row += ints(room(rb.head))
    touch, down, angles = [], [], []
    for li in range(8):
        fx, fy, fz, tc = w.foot(li, t)
        f_body = app_t(m, [fx - x, fy - y, fz - z])
        pts, ang = rb.leg_points(li, f_body)
        angles.append(ang)
        for p in pts[:3]:
            row += ints(room(p))
        row += ints([fx, fy, fz])
        touch.append(tc)
        if tc:
            down.append((round(fx * U), round(fy * U)))
    row += touch
    com = room(rb.com)
    row += ints(com)
    poly = hull(down)[:MAX_SUPPORT]
    row += [len(poly)] + [c for p in poly for c in p] + [0] * (2 * (MAX_SUPPORT - len(poly)))
    present, px, py, pyaw = w.person(t, total)
    row += [present] + ints([px, py]) + [round(pyaw * CD)]
    return row, angles, margin((com[0] * U, com[1] * U), poly) / U


def delta_encode(frames):
    offs, o = [], 0
    for _, size, delta in LAYOUT:
        offs.append((o, size, delta))
        o += size
    out, prev = [], None
    for fr in frames:
        row = []
        for o, size, delta in offs:
            seg = fr[o:o + size]
            if delta and prev is not None:
                seg = [a - b for a, b in zip(seg, prev[o:o + size])]
            row += seg
        out.append(row)
        prev = fr
    return out


def trace_text(rb, frames):
    head = {
        "schema": 1,
        "rate_hz": RATE,
        "frame_count": len(frames),
        "units": {"time": "ms", "length": "0.1 mm", "angle": "0.01 deg"},
        "legs": [lg["name"] for lg in rb.legs],
        "leg_points": ["coxa", "femur", "tibia", "foot"],
        "max_support": MAX_SUPPORT,
        "max_people": MAX_PEOPLE,
        "layout": [{"name": n, "size": s, "delta": d} for n, s, d in LAYOUT],
    }
    enc = delta_encode(frames)
    body = ",\n".join(json.dumps(r, separators=(",", ":")) for r in enc)
    return json.dumps(head, separators=(",", ":"))[:-1] + ',"frames":[\n' + body + "\n]}\n"


# ---------------------------------------------------------------- the rest of the run

def make_series(rb, w, frames, seed):
    rng = random.Random(seed)
    # all 24 servos: number = 10 * leg number + 1 coxa, 2 femur, 3 tibia (the legs are in the order of the trace)
    names = tuple(("servo_%d" % (10 * (leg + 1) + joint + 1), leg, joint) for leg in range(8) for joint in range(3))
    temp = {n: 26.0 for n, _, _ in names}
    cum = 0
    series = {k: [] for k in ("state", "stability_margin", "bus_a_exchange_ms", "bus_b_exchange_ms",
                              "bus_a_failed", "bus_b_failed", "voltage", "power")}
    for n, _, _ in names:
        for q in ("load", "current", "temperature"):
            series["%s_%s" % (n, q)] = []
    for i in range(0, len(frames), 2):
        t = round(i / RATE, 3)
        st = w.state(i / RATE)
        fr = frames[i]
        touch = fr[1 + 6 + 12 + 3 + 96: 1 + 6 + 12 + 3 + 96 + 8]
        sup = fr[1 + 6 + 12 + 3 + 96 + 8 + 3:][:1 + 2 * MAX_SUPPORT]
        poly = [(sup[1 + 2 * j], sup[2 + 2 * j]) for j in range(sup[0])]
        com = fr[1 + 6 + 12 + 3 + 96 + 8:][:3]
        series["state"].append([t, STATE[st]])
        series["stability_margin"].append([t, round(margin((com[0], com[1]), poly) / U, 2)])
        torque_on = st != "rest"
        for n, leg, joint in names:
            if i % SERVO_EVERY:
                break
            if not torque_on:
                load = 0.0
            else:
                base = 38.0 if st in ("standing up", "sitting down") else (24.0 if touch[leg] else 11.0)
                load = base * (0.5, 1.15, 0.8)[joint] + rng.uniform(-1.5, 1.5)
            cur = 6.0 if not torque_on else 70.0 + 9.0 * load + rng.uniform(-5, 5)
            temp[n] += (25.0 + 0.0002 * cur * cur - temp[n]) * (SERVO_EVERY / RATE) / 120.0
            series[n + "_load"].append([t, round(load, 1)])
            series[n + "_current"].append([t, round(cur)])
            series[n + "_temperature"].append([t, round(temp[n], 2)])
        stance = sum(touch)
        amps = 0.3 if not torque_on else 0.5 + 0.75 * stance + 0.4 * (8 - stance)
        volt = 12.4 - 0.12 * amps + rng.uniform(-0.02, 0.02)
        series["voltage"].append([t, round(volt, 3)])
        series["power"].append([t, round(volt * amps, 2)])
        for b in ("a", "b"):
            series["bus_%s_exchange_ms" % b].append([t, round(5.1 + (0.1 if b == "b" else 0.0)
                                                              + rng.uniform(-0.15, 0.15), 3)])
            series["bus_%s_failed" % b].append([t, cum])
    meta = {
        "state": ("State", "state", "body"),
        "stability_margin": ("Stability margin", "mm", "stability"),
        "bus_a_exchange_ms": ("Bus A, time of an exchange", "ms", "bus"),
        "bus_b_exchange_ms": ("Bus B, time of an exchange", "ms", "bus"),
        "bus_a_failed": ("Bus A, failed packets", "count", "bus"),
        "bus_b_failed": ("Bus B, failed packets", "count", "bus"),
        "voltage": ("Battery voltage", "V", "power"),
        "power": ("Power", "W", "power"),
    }
    out = {}
    for k, pts in series.items():
        if k in meta:
            title, unit, part = meta[k]
        else:
            n, q = k.rsplit("_", 1)
            unit = {"load": "%", "current": "mA", "temperature": "C"}[q]
            title, part = "Servo %s, %s" % (n.split("_")[1], q), "servo"
        out[k] = {"title": title, "unit": unit, "part": part, "points": pts}
    return out


def build(variant, seconds, seed, started):
    p, sha = load_params()
    rb = Robot(p)
    if variant == "empty":
        seconds = 0.1 if seconds is None else seconds
        w = Rest(rb)
    else:
        if seconds is None:
            seconds = REST0 + STAND + SIT + REST1 + DISTANCE / SPEED + RAMP
        if seconds < 7:
            raise SystemExit("make-fixture.py: --seconds must be at least 7 for a walk")
        w = Walk(rb, seconds, variant == "walk-failed")
    n = round(seconds * RATE) + 1
    duration = (n - 1) / RATE
    frames, angles, margins = [], [], []
    for i in range(n):
        fr, ang, mg = frame_at(rb, w, i, duration)
        frames.append(fr)
        angles.append(ang)
        margins.append(mg)

    # the checks, computed from the frames
    off_touch = 1 + 6 + 12 + 3 + 96
    off_legs = 1 + 6 + 12 + 3
    zs = [fr[3] / U for fr in frames]
    xs = [fr[1] / U for fr in frames]
    slid, slid_at, slid_leg = 0.0, 0.0, None
    for i in range(1, n):
        for li in range(8):
            if frames[i][off_touch + li] and frames[i - 1][off_touch + li]:
                a = off_legs + li * 12 + 9
                d = math.hypot(frames[i][a] - frames[i - 1][a], frames[i][a + 1] - frames[i - 1][a + 1]) / U
                if d > 0.05:
                    slid += d
                    if slid_leg is None:
                        slid_leg, slid_at = rb.legs[li]["name"], i / RATE
    lim = rb.limits
    checks = []
    timeline = []
    console = []

    def ev(t, actor, part, what):
        timeline.append({"t": round(t, 3), "actor": actor, "part": part, "what": what})
    if variant == "empty":
        checks.append({"id": "walk", "part": "gait", "status": "skip",
                       "detail": "skipped: the run is too short to walk", "title": "Walk"})
    else:
        mins = {"coxa": 1e9, "femur": 1e9, "tibia": 1e9}
        maxs = {"coxa": -1e9, "femur": -1e9, "tibia": -1e9}
        for fa in angles:
            for a in fa:
                for key, v in zip(("coxa", "femur", "tibia"), a):
                    mins[key], maxs[key] = min(mins[key], v), max(maxs[key], v)
        ok_limits = all(lim[k][0] <= mins[k] and maxs[k] <= lim[k][1] for k in mins)
        mmin = min(margins)
        end_walk = w.tw0 + w.tw
        first_up = next((i for i, z in enumerate(zs) if z >= rb.stand_z - 0.5), None)
        end_x = xs[int(end_walk * RATE)]
        checks += [
            {"id": "stand-up", "part": "body", "title": "The body stands up",
             "status": "pass" if first_up is not None else "fail",
             "detail": "the belly is %.1f mm above the floor at %.1f s" % (rb.stand_z, first_up / RATE)
             if first_up is not None else "the body never reached %.1f mm" % rb.stand_z},
            {"id": "walk-distance", "part": "gait", "title": "The body walks the distance asked",
             "status": "pass" if abs(end_x - w.dist) < 1 else "fail",
             "detail": "advanced %.0f mm of %.0f mm asked" % (end_x, w.dist)},
            {"id": "stability", "part": "stability", "title": "The centre of mass stays in the polygon",
             "status": "pass" if mmin > 0 else "fail",
             "detail": "smallest margin %.1f mm" % mmin},
            {"id": "no-slip", "part": "feet", "title": "A foot on the floor does not move",
             "status": "pass" if slid == 0 else "fail",
             "detail": "no foot moved while it touched the floor" if slid == 0 else
             "foot %s slid %.1f mm at %.2f s" % (slid_leg, slid, slid_at)},
            {"id": "joint-limits", "part": "legs", "title": "Every joint stays inside its travel",
             "status": "pass" if ok_limits else "fail",
             "detail": "coxa %.1f to %.1f, femur %.1f to %.1f, tibia %.1f to %.1f degrees"
             % (mins["coxa"], maxs["coxa"], mins["femur"], maxs["femur"], mins["tibia"], maxs["tibia"])},
            {"id": "sit-down", "part": "body", "title": "The body sits down",
             "status": "pass" if zs[-1] == 0 else "fail",
             "detail": "the belly is on the floor at %.1f s" % duration},
            {"id": "bus-errors", "part": "bus", "title": "No failed packet",
             "status": "pass",
             "detail": "0 failed packets in %d exchanges on each bus" % round(duration / 0.02)},
        ]
        t = REST0
        ev(t, "host", "body", "command: stand")
        ev(t, "body", "body", "state: standing up")
        ev(w.tw0, "body", "body", "state: standing")
        ev(w.tw0, "host", "gait", "command: walk %.0f mm/s" % SPEED)
        ev(w.tw0 + 0.4, "body", "gait", "state: walking")
        a, b = duration * 0.25, duration * 0.75
        ev(a, "env", "people", "a person enters the room")
        ev(b, "env", "people", "a person leaves the room")
        if w.slip:
            ev(w.slip[1], "env", "feet", "foot %s slipped %.0f mm" % (rb.legs[w.slip[0]]["name"], SLIP_MM))
        ev(end_walk, "host", "gait", "command: stop")
        ev(end_walk, "host", "body", "command: sit")
        ev(end_walk, "body", "body", "state: sitting down")
        ev(end_walk + SIT, "body", "body", "state: rest")
        timeline.sort(key=lambda e: e["t"])
        console = ["[%7.3f] %s %s" % (e["t"], e["actor"], e["what"]) for e in timeline]

    series = {} if variant == "empty" else make_series(rb, w, frames, seed)
    tsec = started or datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    run = {
        "schema": 1,
        "run": {
            "id": "local-" + tsec.replace("-", "").replace(":", ""),
            "started_utc": tsec,
            "duration_s": duration,
            "commit": "0" * 40,
            "branch": "fixture",
            "url": None,
            "scenario": "fixture_" + variant.replace("-", "_"),
            "seed": seed,
            "floor": "quasi-static",
            "controllers": [{"name": "legs", "kind": "fixture"}],
        },
        "robot": {
            "legs": [{"name": lg["name"], "number": lg["number"], "bus": lg["bus"],
                      "mount": [round(c * U) for c in lg["mount"]], "angle": round(lg["angle"] * CD)}
                     for lg in rb.legs],
            "lengths": {"coxa": round(rb.coxa * U), "femur": round(rb.femur * U), "tibia": round(rb.tibia * U),
                        "body_length": round(rb.length * U), "body_width": round(rb.width * U)},
            "masses": {"servo": round(rb.servo_mass), "head": round(rb.head_mass),
                       "total": round(24 * rb.servo_mass + rb.head_mass + 1500)},
            "params_sha256": sha,
        },
        "checks": checks,
        "timeline": timeline,
        "series": series,
    }
    return run, trace_text(rb, frames), "".join(line + "\n" for line in console)


def make_run(out_dir, variant, seconds=None, seed=1, started=None):
    run, trace, console = build(variant, seconds, seed, started)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    (out / "run.json").write_text(json.dumps(run, separators=(",", ":")) + "\n", encoding="utf-8")
    (out / "trace.json").write_text(trace, encoding="utf-8")
    (out / "console.log").write_text(console, encoding="utf-8")


def main(argv):
    ap = argparse.ArgumentParser(description="Writes a synthetic run folder (schema 1).")
    ap.add_argument("out_dir")
    ap.add_argument("--variant", required=True, choices=VARIANTS)
    ap.add_argument("--seconds", type=float, help="length of the run (default: a walk of 2 m, or 0.1 s if empty)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--started", help="start time, ISO 8601 with Z (default: now); it also fixes the id")
    a = ap.parse_args(argv)
    if a.started and not re.fullmatch(r"\d{4}-\d\d-\d\dT\d\d:\d\d:\d\dZ", a.started):
        ap.error("--started must look like 2026-12-20T08:00:00Z")
    make_run(a.out_dir, a.variant, a.seconds, a.seed, a.started)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
