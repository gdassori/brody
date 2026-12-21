#!/usr/bin/env python3
"""One leg of brody in CadQuery (task 3.1).

    leg.py            write mech/out/*.stl and *.step, mech/report.json and docs/img/leg-cad.svg
    leg.py --check    exit 0 if the committed report.json and leg-cad.svg are what would be written

Reads params/robot.toml (lengths, travel, masses) and mech/dims.toml (the mechanical dimensions). The parts are in
parts.py; the checks are in check.py, which uses the functions below.
"""
import argparse
import tomllib
import warnings
import json
import math
import re
import sys
from pathlib import Path

import cadquery as cq

warnings.filterwarnings("ignore", category=FutureWarning)
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from dims import Dims, ROOT, poses  # noqa: E402
from parts import Leg, on_bed, place, V  # noqa: E402

OUT = HERE / "out"
REPORT = HERE / "report.json"
SVG = ROOT / "docs" / "img" / "leg-cad.svg"

PRINTED = ["coxa_bracket", "cover_femur", "femur_link", "cover_tibia", "tibia", "foot", "stub_cap"]
BOUGHT = ["femur_servo", "femur_horn", "tibia_servo", "tibia_horn"]
# task 3.5: stub_cap is printed once (the hip instance); the knee instance (stub_cap_tibia) is the same shape,
# translated, added only to the moving-parts/overlap system (Built.solids()), not to the report or the exports.
#
# The three groups of solids that move as one piece, written once, from how the parts are screwed together:
#   coxa:  the coxa bracket (on the coxa horn), its cover, the femur servo (in the bracket) and the body keep-out;
#   femur: the femur link (on the femur horn, with the hip's stub_cap in its arm B), the femur horn, the cover of
#          the link's ring and the tibia servo (in the ring);
#   tibia: the tibia (on the tibia horn, with the knee's stub_cap in its arm B), the foot, the bulb, the tibia horn.
# Two solids in different groups move relative to each other (across a joint); two in one group do not.
GROUP_COXA = {"coxa_bracket", "cover_femur", "femur_servo", "body"}
GROUP_FEMUR = {"femur_link", "cover_tibia", "tibia_servo", "femur_horn", "stub_cap"}
GROUP_TIBIA = {"tibia", "foot", "bulb", "tibia_horn", "stub_cap_tibia"}
GROUP_OF = {n: g for g, names in (("coxa", GROUP_COXA), ("femur", GROUP_FEMUR), ("tibia", GROUP_TIBIA)) for n in names}
MOVE_WITH_FEMUR = GROUP_FEMUR | GROUP_TIBIA


# ------------------------------------------------------------------ building
class Built:
    """All solids of the leg in the zero pose, the foot in the three bulb sizes, and the exits of the hose."""

    def __init__(self, d=None):
        self.d = d or Dims()
        self.leg = leg = Leg(self.d)
        self.printed = {n: getattr(leg, n)() for n in PRINTED if n != "foot"}
        self.foot_variants = {s: leg.foot(s) for s in self.d.bulbs()}
        self.printed["foot"] = self.foot_variants[self.d("foot.default_bulb")]
        self.bought = {
            "femur_servo": leg.femur_servo(), "femur_horn": leg.femur_horn(),
            "tibia_servo": leg.tibia_servo(), "tibia_horn": leg.tibia_horn(),
        }
        # the knee's stub_cap is the same printed part, translated from the hip to the knee axis (zero pose)
        self.bought["stub_cap_tibia"] = self.printed["stub_cap"].translate(V(leg.tx - leg.fx, 0, 0))
        self.body = leg.coxa_servo_and_body()
        self.bulb = leg.bulb(self.d("foot.default_bulb"), leg.seat_x(self.d("foot.default_bulb")))

    def solids(self):
        """name -> solid for the printed parts (default foot), the bought parts and the body keep-out."""
        out = dict(self.printed)
        out.update(self.bought)
        out["bulb"] = self.bulb
        out["body"] = self.body
        return out


def pose_solids(b, femur, tibia, coxa=0.0):
    """The solids of the leg at a pose (degrees), by name."""
    out = {}
    for n, s in b.solids().items():
        if n == "body":
            out[n] = s
            continue
        sh = s
        if n in GROUP_TIBIA:
            sh = _rot(sh, (b.leg.tx, 0, 0), tibia)
        if n in MOVE_WITH_FEMUR:
            sh = _rot(sh, (b.leg.fx, 0, 0), femur)
        if coxa:
            sh = sh.rotate(V(0, 0, 0), V(0, 0, 1), coxa)
        out[n] = sh
    return out


def _rot(shape, p, up):
    return shape.rotate(V(*p), V(p[0], p[1] + 1, p[2]), -up)


def rot_point(p, axis, up):
    a = math.radians(up)
    dx, dz = p[0] - axis[0], p[2] - axis[2]
    return (axis[0] + dx * math.cos(a) - dz * math.sin(a), p[1], axis[2] + dx * math.sin(a) + dz * math.cos(a))


def rot_dir(v, up):
    a = math.radians(up)
    return (v[0] * math.cos(a) - v[2] * math.sin(a), v[1], v[0] * math.sin(a) + v[2] * math.cos(a))


# ------------------------------------------------------------------ the hose outside the parts
def hose_ends(b, femur, tibia):
    """Where the hose leaves each part, at a pose: points and the directions in which it leaves (unit vectors)."""
    leg, d = b.leg, b.d
    fa, ta = (leg.fx, 0, 0), (leg.tx, 0, 0)
    zb = d("hose.offset")
    # tibia: the bore opens where the strut starts (task 3.5: the fork's arms carry no hose), going back along it
    p = (leg.tx + d("print.bridge_u"), 0.0, zb)
    tib = (rot_point(rot_point(p, ta, tibia), fa, femur), rot_dir(rot_dir((-1.0, 0, 0), tibia), femur))
    # femur link, at the tibia end: the bore comes out of the top of the plate
    leg_ = b.printed["femur_link"]  # noqa: F841 (builds _femur_bore_exit)
    ep, ed = leg._femur_bore_exit
    fem_t = (rot_point((ep.x, ep.y, ep.z), fa, femur), rot_dir((ed.x, ed.y, ed.z), femur))
    # femur link, at the hub: the bore opens on the round end
    sp, sd = leg._femur_bore_start
    fem_h = (rot_point((sp.x, sp.y, sp.z), fa, femur), rot_dir((sd.x, sd.y, sd.z), femur))
    port = ((d("coxa.port_x"), d("coxa.port_y"), leg.z_p0), (0.0, 0.0, -1.0))
    return {"tibia_hub": tib, "femur_tip": fem_t, "femur_hub": fem_h, "coxa_port": port}


def bezier(p0, t0, p3, t3, k0, k3, n=40):
    """Cubic through p0 leaving in direction t0 and arriving at p3 as if it had left p3 in direction t3."""
    p1 = tuple(p0[i] + k0 * t0[i] for i in range(3))
    p2 = tuple(p3[i] + k3 * t3[i] for i in range(3))
    pts = []
    for i in range(n + 1):
        u = i / n
        a, b_, c, e = (1 - u) ** 3, 3 * u * (1 - u) ** 2, 3 * u * u * (1 - u), u ** 3
        pts.append(tuple(a * p0[j] + b_ * p1[j] + c * p2[j] + e * p3[j] for j in range(3)))
    return pts


def _unit(v):
    n = math.sqrt(sum(x * x for x in v))
    return tuple(x / n for x in v)


def fillet(points, radius, step_deg=6.0):
    """A polyline with every corner rounded by an arc of the given radius (the straight pieces stay straight).
    The pieces must be long enough for the arcs."""
    out = [points[0]]
    for i in range(1, len(points) - 1):
        a, b_, c = points[i - 1], points[i], points[i + 1]
        u = _unit([b_[k] - a[k] for k in range(3)])       # arriving direction
        v = _unit([c[k] - b_[k] for k in range(3)])       # leaving direction
        cosd = max(-1.0, min(1.0, sum(u[k] * v[k] for k in range(3))))
        defl = math.acos(cosd)                            # how much it turns
        if defl < 1e-6:
            out.append(b_)
            continue
        tl = radius * math.tan(defl / 2)
        if tl > math.dist(a, b_) + 1e-6 or tl > math.dist(b_, c) + 1e-6:
            raise ValueError("fillet: pieces too short for radius %g" % radius)
        p_in = tuple(b_[k] - u[k] * tl for k in range(3))
        # centre of the arc: from p_in towards the inside of the turn
        w = _unit([v[k] - u[k] * cosd for k in range(3)])
        cen = tuple(p_in[k] + w[k] * radius for k in range(3))
        n = max(2, int(math.degrees(defl) / step_deg))
        for j in range(n + 1):
            ang = defl * j / n
            # rotate (p_in - cen) in the plane of u and w by ang
            r0 = [p_in[k] - cen[k] for k in range(3)]
            pt = tuple(cen[k] + r0[k] * math.cos(ang) + u[k] * radius * math.sin(ang) for k in range(3))
            out.append(pt)
    out.append(points[-1])
    return out


def soft_hoses(b, femur, tibia):
    """The two silicone pieces at the joints, as polylines (straight pieces and arcs of the soft bend radius):
    tibia to femur link, an arch over the tibia pocket and its cover; femur link to the coxa port, down round the
    front edge of the bracket plate and up into the port from below. Chosen for the standing pose; the check
    verifies their clearance and bend radius there."""
    d = b.d
    R = d("hose.min_bend_soft") * 1.2
    e = hose_ends(b, femur, tibia)
    sol = pose_solids(b, femur, tibia)
    top = max(sol["cover_tibia"].BoundingBox().zmax, sol["femur_link"].BoundingBox().zmax) + 22.0
    stub = R
    p0, t0 = e["tibia_hub"]
    p3, t3 = e["femur_tip"]
    s0 = tuple(p0[k] + stub * t0[k] for k in range(3))
    s3 = tuple(p3[k] + stub * t3[k] for k in range(3))
    m0 = (top - s0[2]) / t0[2]
    m3 = (top - s3[2]) / t3[2]
    c0 = tuple(s0[k] + m0 * t0[k] for k in range(3))
    c3 = tuple(s3[k] + m3 * t3[k] for k in range(3))
    a = fillet([p0, c0, c3, p3], R)
    q0, u0 = e["femur_hub"]
    q3, u3 = e["coxa_port"]
    down = q3[2] - 16.0
    s0 = tuple(q0[k] + stub * u0[k] for k in range(3))
    b1 = (q3[0] - 22.0, q3[1], down)                   # round the front edge of the bracket plate
    b2 = (q3[0], q3[1], down)                          # under the port, before rising into it
    c = fillet([q0, s0, b1, b2, q3], R)
    return {"tibia_joint": a, "femur_joint": c}


def min_radius(pts):
    """Smallest radius of the circle through three neighbouring points of a polyline (mm)."""
    best = 1e9
    for i in range(1, len(pts) - 1):
        a, b_, c = pts[i - 1], pts[i], pts[i + 1]
        ab, bc, ca = math.dist(a, b_), math.dist(b_, c), math.dist(c, a)
        u = [b_[k] - a[k] for k in range(3)]
        v = [c[k] - a[k] for k in range(3)]
        cr = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
        area2 = math.sqrt(sum(x * x for x in cr))
        if area2 > 1e-9:
            best = min(best, ab * bc * ca / (2 * area2))
    return best


def path_length(pts):
    return sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))


def hose_clearance(b, femur, tibia, skip=5.0):
    """Smallest distance from the centre line of each soft piece to any solid of the leg (not the keep-out of the body
    plate, which task 3.2 shapes), skipping `skip` mm at each end where the hose goes into a part."""
    sol = pose_solids(b, femur, tibia)
    sol.pop("body")
    res = {}
    for name, pts in soft_hoses(b, femur, tibia).items():
        # drop the ends
        acc, keep = 0.0, []
        L = path_length(pts)
        for i, p in enumerate(pts):
            if i:
                acc += math.dist(pts[i - 1], p)
            if skip <= acc <= L - skip:
                keep.append(p)
        best = 1e9
        for p in keep:
            v = cq.Vertex.makeVertex(*p)
            for n, s in sol.items():
                bb = s.BoundingBox()
                if (p[0] < bb.xmin - 12 or p[0] > bb.xmax + 12 or p[1] < bb.ymin - 12 or p[1] > bb.ymax + 12
                        or p[2] < bb.zmin - 12 or p[2] > bb.zmax + 12):
                    continue
                best = min(best, v.distance(s))
        res[name] = best
    return res


# ------------------------------------------------------------------ interference
BY_DESIGN = {
    frozenset(p) for p in [
        ("coxa_bracket", "cover_femur"), ("femur_link", "cover_tibia"), ("tibia", "foot"),
        ("femur_horn", "femur_link"), ("femur_horn", "femur_servo"), ("tibia_horn", "tibia"),
        ("tibia_horn", "tibia_servo"), ("bulb", "foot"), ("bulb", "tibia"),
    ]
}
OVERLAP_MM3 = 1.0


def overlaps(b, femur, tibia, coxa=0.0, only=None):
    """Pairs of solids of the leg that share more than OVERLAP_MM3 of volume at a pose, with the volume."""
    sol = pose_solids(b, femur, tibia, coxa)
    names = sorted(sol)
    bbs = {n: sol[n].BoundingBox() for n in names}
    out = []
    for i, a in enumerate(names):
        for c in names[i + 1:]:
            if frozenset((a, c)) in BY_DESIGN:
                continue
            if a == "body" and c in ("coxa_bracket",) and False:
                continue
            A, B = bbs[a], bbs[c]
            if (A.xmax < B.xmin or B.xmax < A.xmin or A.ymax < B.ymin or B.ymax < A.ymin
                    or A.zmax < B.zmin or B.zmax < A.zmin):
                continue
            try:
                v = sol[a].intersect(sol[c]).Volume()
            except Exception:  # a failed boolean is reported as an overlap of unknown size
                v = float("inf")
            if v > OVERLAP_MM3:
                out.append((a, c, round(v, 1)))
    return out


GAP_MM = 1.0        # across a joint, two solids that move relative to each other stay at least this far apart
TIBIA_STEP = 5.0    # degrees, the grid of the tibia in the travel table and in the commanded check

# Pairs across a joint that sit against each other by design, at the axis, whatever the angle: they are tested for
# overlap but not for the gap. Anything else across a joint has to keep GAP_MM.
JOINT_FIT = {
    frozenset(p): why for p, why in [
        (("femur_servo", "stub_cap"), "the hip's stub_cap holds the servo's idler stub, 0.3 mm clearance"),
        (("tibia_servo", "stub_cap_tibia"), "the knee's stub_cap holds the servo's idler stub, 0.3 mm clearance"),
        (("coxa_bracket", "femur_horn"), "the femur horn turns against the outer face of the bracket's wall"),
        (("femur_link", "tibia_horn"), "the tibia horn turns against the outer face of the ring's wall"),
    ]
}


def _grid(lo, hi, step):
    n = max(int(round((hi - lo) / step)), 1)
    return [round(lo + i * (hi - lo) / n, 2) for i in range(n + 1)]


def commanded_table():
    """The tibia range that the software commands by femur band (mech/commanded.toml, widened by 3 degrees):
    a list of (femur_lo, femur_hi, tibia_lo, tibia_hi)."""
    with open(HERE / "commanded.toml", "rb") as f:
        data = tomllib.load(f)
    return [(r["femur"][0], r["femur"][1], r["tibia"][0], r["tibia"][1]) for r in data["band"]]


def commanded_at(femur):
    """The tibia range to be free at a femur angle: the widest of the bands that contain it, or None outside them."""
    rows = [r for r in commanded_table() if r[0] - 1e-9 <= femur <= r[1] + 1e-9]
    return (min(r[2] for r in rows), max(r[3] for r in rows)) if rows else None


def scan_pose(b, femur, tibia):
    """Every pair of solids of the leg in different groups (across a joint) at a pose, coxa 0, that overlaps by more
    than OVERLAP_MM3 or, if not a JOINT_FIT, comes closer than GAP_MM; each as [a, b, 'overlap'|'close', value].
    BY_DESIGN pairs (a horn on its own servo's shaft, the bulb in the foot) are the one thing left out. The bounding
    boxes decide first (the gap between two boxes is a lower bound on the gap between the solids). Memoised."""
    key = (round(femur, 3), round(tibia, 3))
    cache = b.__dict__.setdefault("_scan", {})
    if key in cache:
        return cache[key]
    sol = pose_solids(b, femur, tibia)
    names = sorted(sol)
    bbs = {n: sol[n].BoundingBox() for n in names}
    out = []
    for i, a in enumerate(names):
        for c in names[i + 1:]:
            if GROUP_OF[a] == GROUP_OF[c] or frozenset((a, c)) in BY_DESIGN:
                continue
            A, B = bbs[a], bbs[c]
            fit = frozenset((a, c)) in JOINT_FIT
            gx = max(A.xmin - B.xmax, B.xmin - A.xmax, 0.0)
            gy = max(A.ymin - B.ymax, B.ymin - A.ymax, 0.0)
            gz = max(A.zmin - B.zmax, B.zmin - A.zmax, 0.0)
            if math.sqrt(gx * gx + gy * gy + gz * gz) >= (0.0 if fit else GAP_MM) + 1e-9:
                continue
            try:
                v = sol[a].intersect(sol[c]).Volume()
            except Exception:  # a failed boolean is reported as an overlap of unknown size
                v = float("inf")
            if v > OVERLAP_MM3:
                out.append([a, c, "overlap", round(v, 1)])
            elif not fit:
                dist = sol[a].distance(sol[c])
                if dist < GAP_MM:
                    out.append([a, c, "close", round(dist, 2)])
    cache[key] = out
    return out


def _fmt_pairs(pairs):
    return sorted({"%s/%s" % (p[0], p[1]) for p in pairs})


def travel_table(b, step=15.0):
    """The travel of params/robot.toml (femur and tibia limits, coxa 0), the femur on a grid of `step` degrees and the
    tibia on one of TIBIA_STEP: for each femur angle the contiguous run of free tibia angles (no overlap, and at
    least GAP_MM between any two solids on different sides of a joint, scan_pose) that holds the middle of what the
    software commands there (mech/commanded.toml), or the longest run where nothing is commanded; the pairs that
    stop it at each end; and the margin of that run to the commanded range, in degrees (smallest of the two ends).
    No pair across a joint is left out: the JOINT_FIT pairs are in the overlap test, the others in both. Pairs
    inside one group are not in the table. The body keep-out is the coxa servo and its plate together. Memoised."""
    if not hasattr(b, "_travel_table"):
        d = b.d
        fs = _grid(d.limits["femur"][0], d.limits["femur"][1], step)
        ts = _grid(d.limits["tibia"][0], d.limits["tibia"][1], TIBIA_STEP)
        by_femur = []
        for f in fs:
            pairs_at = {t: scan_pose(b, f, t) for t in ts}
            runs, cur = [], []
            for t in ts:
                if pairs_at[t]:
                    if cur:
                        runs.append(cur)
                    cur = []
                else:
                    cur.append(t)
            if cur:
                runs.append(cur)
            cmd = commanded_at(f)
            if cmd:
                mid = (cmd[0] + cmd[1]) / 2
                run = next((r for r in runs if r[0] <= mid <= r[-1]), None)
            else:
                run = max(runs, key=len) if runs else None
            row = {"femur_deg": f, "free_tibia_deg": None, "commanded_tibia_deg": list(cmd) if cmd else None,
                   "margin_deg": None, "stopped_below_by": [], "stopped_above_by": []}
            if run:
                lo, hi = run[0], run[-1]
                if lo > ts[0]:         # the first blocked angle below: find the edge to 0.3 degree
                    row["stopped_below_by"] = _fmt_pairs(pairs_at[ts[ts.index(lo) - 1]])
                    bad = ts[ts.index(lo) - 1]
                    for _ in range(4):
                        mid = (lo + bad) / 2
                        lo, bad = (mid, bad) if not scan_pose(b, f, mid) else (lo, mid)
                if hi < ts[-1]:
                    row["stopped_above_by"] = _fmt_pairs(pairs_at[ts[ts.index(hi) + 1]])
                    bad = ts[ts.index(hi) + 1]
                    for _ in range(4):
                        mid = (hi + bad) / 2
                        hi, bad = (mid, bad) if not scan_pose(b, f, mid) else (hi, mid)
                row["free_tibia_deg"] = [round(lo, 1), round(hi, 1)]
                run = [lo, hi]
                if cmd:
                    row["margin_deg"] = round(min(cmd[0] - run[0], run[-1] - cmd[1]), 2)
            elif cmd:
                row["margin_deg"] = None
            by_femur.append(row)
        b._travel_table = {
            "step_deg": step, "tibia_step_deg": TIBIA_STEP, "gap_mm": GAP_MM,
            "by_femur": by_femur,
            "joint_fit": [{"pair": sorted(p), "why": why} for p, why in sorted(JOINT_FIT.items(), key=lambda kv: sorted(kv[0]))],
            "note": "free = no overlap and at least gap_mm between two solids on different sides of a joint; the pairs "
                    "in joint_fit sit against each other by design and are in the overlap test only; the body keep-out "
                    "is the coxa servo and its plate together, not separated",
        }
    return b._travel_table


def travel_status(b):
    """For each named pose: the overlaps between parts of the leg, and those with the body keep-out (memoised)."""
    if not hasattr(b, "_travel"):
        out = {}
        for name, (f, t) in poses(b.d).items():
            pr = overlaps(b, f, t)
            out[name] = {
                "femur_deg": round(f, 1), "tibia_deg": round(t, 1),
                "leg_overlaps": [[x, y, v] for x, y, v in pr if "body" not in (x, y)],
                "body_overlaps": [[x, y, v] for x, y, v in pr if "body" in (x, y)],
            }
        b._travel = out
    return b._travel


# ------------------------------------------------------------------ the report
def mass_of(d, volume_mm3):
    return volume_mm3 / 1000.0 * d("print.density") * d("print.infill_share")


def make_report(b):
    d = b.d
    bed = d("print.bed")
    parts = {}
    sols = dict(b.printed)
    for s, f in b.foot_variants.items():
        if s != d("foot.default_bulb"):
            sols["foot_" + s] = f
    for n in sorted(sols):
        s = sols[n]
        bed_s = on_bed(n, s)
        bb = bed_s.BoundingBox()
        parts[n] = {
            "bed_mm": [round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)],
            "volume_mm3": round(s.Volume()),
            "mass_g": round(mass_of(d, s.Volume()), 1),
            "solids": len(s.Solids()),
            "valid": bool(s.isValid()),
            "fits_bed": bool(max(bb.xlen, bb.ylen, bb.zlen) <= bed),
        }
    # the leg's printed mass by joint, against the estimates of [mass]: the coxa joint carries the bracket and its cover, the
    # femur joint the femur link, the cover of the tibia pocket and its own stub_cap (the hip's idler stub), the tibia
    # joint the tibia, the foot and the knee's own stub_cap (stub_cap_tibia: the same printed part, listed here under
    # its own name since it is not exported or counted separately; task 3.5, gap (a))
    groups = {"coxa": ["coxa_bracket", "cover_femur"], "femur": ["femur_link", "cover_tibia", "stub_cap"],
              "tibia": ["tibia", "foot", "stub_cap_tibia"]}
    cmp_ = {}
    for j, names in groups.items():
        m = sum(parts[n if n != "stub_cap_tibia" else "stub_cap"]["mass_g"] for n in names)
        est = d.mass_estimate[j]
        cmp_[j] = {"parts": names, "mass_g": round(m, 1), "estimate_g": est, "difference_g": round(m - est, 1)}
    tot = sum(v["mass_g"] for v in cmp_.values())
    est_tot = sum(d.mass_estimate.values())
    ph = poses(d)
    axis = {
        "coxa_femur_mm": d.coxa, "femur_tibia_mm": d.femur, "tibia_to_foot_point_mm": d.tibia,
        "axis_distances_in_parts_mm": axis_distances(b),
    }
    rep = {
        "about": "generated by mech/leg.py from params/robot.toml and mech/dims.toml; do not edit",
        "parts": parts,
        "leg_mass": {"by_joint": cmp_, "total_g": round(tot, 1), "estimate_total_g": est_tot,
                     "difference_g": round(tot - est_tot, 1),
                     "mass_model": "volume x %g g/cm3 x %g (share of the solid volume that the print has)"
                     % (d("print.density"), d("print.infill_share"))},
        "axes": axis,
        "foot": foot_report(b),
        "hose": hose_report(b),
        "travel": travel_status(b),
        "travel_table": travel_table(b),
        "poses_deg": {k: [round(v[0], 2), round(v[1], 2)] for k, v in ph.items() if k in ("standing", "rest")},
        "estimates": d.estimates(),
        "printer_bed_mm": bed,
    }
    return rep


def axis_distances(b):
    """The distances between the joint axes as they are in the solids, found from the holes the servos' shafts and
    stubs go through (probing the solids, so a part that is longer or shorter than the file says shows here)."""
    leg = b.leg
    br, fl = b.printed["coxa_bracket"], b.printed["femur_link"]
    y_wall_mid = (leg.y_wall_out + leg.y_wall_in) / 2
    y_arm_mid = (leg.y_armA0 + leg.y_armA1) / 2
    coxa_axis = hole_centre_x(br, "z", leg.z_p0 + 2.0, 0.0, near=0.0)
    femur_axis_b = hole_centre_x(br, "y", y_wall_mid, 0.0, near=leg.fx)             # the collar slot
    femur_axis_f = hole_centre_x(fl, "y", y_arm_mid, 0.0, near=leg.fx)              # arm A's centre screw hole
    tibia_axis_f = hole_centre_x(fl, "y", y_wall_mid, 0.0, near=leg.tx)             # the ring's collar slot
    tibia_axis_t = hole_centre_x(b.printed["tibia"], "y", y_arm_mid, 0.0, near=leg.tx)
    tip = b.bulb.BoundingBox().xmax - b.d("foot.squash")
    return {"coxa_to_femur": round(femur_axis_b - coxa_axis, 3),
            "femur_to_tibia": round(tibia_axis_f - femur_axis_f, 3),
            "femur_axis_bracket_vs_link": round(femur_axis_b - femur_axis_f, 3),
            "tibia_axis_link_vs_tibia": round(tibia_axis_f - tibia_axis_t, 3),
            "tibia_to_foot_point": round(tip - tibia_axis_t, 3)}


def hole_centre_x(shape, axis, level, other, near):
    """x of the centre of the hole of a part nearest to `near`: probe along x on the line (y = level, z = other) for an
    'y' hole, (y = other, z = level) for a 'z' hole, find the empty stretches inside the part and bisect their edges."""
    bb = shape.BoundingBox()

    def inside(x):
        p = (x, level, other) if axis == "y" else (x, other, level)
        return shape.isInside(V(*p))

    def edge(lo, hi):          # inside(lo) != inside(hi): the x between them where it changes
        s_lo = inside(lo)
        for _ in range(30):
            mid = (lo + hi) / 2
            if inside(mid) == s_lo:
                lo = mid
            else:
                hi = mid
        return (lo + hi) / 2

    step = 0.25
    xs = [bb.xmin + i * step for i in range(int((bb.xmax - bb.xmin) / step) + 1)]
    st = [inside(x) for x in xs]
    runs, start = [], None
    first = st.index(True) if True in st else None
    if first is None:
        return 0.0
    last = len(st) - 1 - st[::-1].index(True)
    for i in range(first, last + 1):
        if not st[i] and start is None:
            start = edge(xs[i - 1], xs[i])
        if st[i] and start is not None:
            runs.append((start, edge(xs[i - 1], xs[i])))
            start = None
    centres = [(p + q) / 2 for p, q in runs]
    return min(centres, key=lambda c: abs(c - near)) if centres else 0.0


def hose_report(b):
    d = b.d
    f, t = poses(d)["standing"]
    soft = soft_hoses(b, f, t)
    cl = hose_clearance(b, f, t)
    return {
        "rigid": "polyamide %g x %g mm in a straight bore of %g mm; bends only in the femur link (one arc) and in the foot "
                 "(an S-bend), radius %g mm" % (d("hose.od"), d("hose.id"), d("hose.bore"), d("foot.jog_radius")),
        "soft_pieces_at_standing_pose": {
            n: {"length_mm": round(path_length(p)), "smallest_bend_radius_mm": round(min_radius(p), 1),
                "centre_line_clearance_mm": round(cl[n], 1)} for n, p in soft.items()},
        "loops": {
            "tibia_joint": "silicone piece from the round end of the tibia to the top of the femur link, an arch over the "
                           "cover of the tibia pocket",
            "femur_joint": "silicone piece from the round end of the femur link, down round the front edge of the bracket "
                           "plate and up into the hose port of the plate from below",
            "coxa_joint": "the hose goes on from the port through a hole in the body plate (task 3.2)"},
    }


def foot_report(b):
    d, leg = b.d, b.leg
    out = {"squash_mm": d("foot.squash"), "default_bulb": d("foot.default_bulb"), "bulbs": {}}
    for s in d.bulbs():
        seat = leg.seat_x(s)
        tip = leg.bulb_tip(s, seat)
        bb = d.bulb(s)
        out["bulbs"][s] = {
            "tip_from_tibia_axis_mm": round(tip - d("foot.squash") - leg.tx, 2),
            "tip_offset_from_tibia_length_mm": round(tip - d("foot.squash") - leg.tx - d.tibia, 2),
            "barb_over_neck_hole_mm": d("foot.barb_over"),
            "neck_out_mm": bb["neck_out"], "neck_in_mm": bb["neck_in"], "d_mm": bb["d"],
        }
    return out


# ------------------------------------------------------------------ export
def export(b, out=OUT):
    out.mkdir(parents=True, exist_ok=True)
    sols = dict(b.printed)
    for s, f in b.foot_variants.items():
        if s != b.d("foot.default_bulb"):
            sols["foot_" + s] = f
    for n, s in sols.items():
        bed = on_bed(n, s)
        cq.exporters.export(cq.Workplane(obj=bed), str(out / (n + ".stl")), tolerance=0.05, angularTolerance=0.1)
        cq.exporters.export(cq.Workplane(obj=s), str(out / (n + ".step")))
    asm = cq.Assembly()
    for n, s in pose_solids(b, *poses(b.d)["standing"]).items():
        if n != "body":
            asm.add(s, name=n)
    asm.save(str(out / "leg_standing.step"))


def dump_json(rep):
    return json.dumps(rep, indent=2, sort_keys=False) + "\n"


# ------------------------------------------------------------------ the drawing
def project(b, femur, tibia, view, ghost=False):
    """Visible edges of every part for one view, by name, as lists of 2D polylines (mm; x right, y up). With ghost the
    bought parts alone, without the printed parts hiding them."""
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
    from OCP.HLRAlgo import HLRAlgo_Projector
    from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape

    sol = pose_solids(b, femur, tibia)
    sol.pop("body")
    if ghost:
        sol = {n: s for n, s in sol.items() if n in BOUGHT}
    n, xd = {"side": ((0, -1, 0), (1, 0, 0)), "top": ((0, 0, 1), (1, 0, 0))}[view]
    algo = HLRBRep_Algo()
    for s in sol.values():
        algo.Add(s.wrapped)
    algo.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*n), gp_Dir(*xd))))
    algo.Update()
    algo.Hide()
    hlr = HLRBRep_HLRToShape(algo)
    out = {}
    for name, s in sol.items():
        lines = []
        for fn in (hlr.VCompound, hlr.Rg1LineVCompound, hlr.OutLineVCompound):
            c = fn(s.wrapped)
            if c is None or c.IsNull():
                continue
            for e in cq.Shape.cast(c).Edges():
                n_ = max(2, min(24, int(e.Length() / 3.0) + 2))
                pts = [e.positionAt(i / (n_ - 1)) for i in range(n_)]
                lines.append([(p.x, p.y) for p in pts])
        out[name] = lines
    return out


COLORS = {
    "coxa_bracket": "#c2410c", "cover_femur": "#c2410c", "femur_link": "#0f766e", "cover_tibia": "#0f766e",
    "stub_cap": "#0f766e", "stub_cap_tibia": "#6d28d9",
    "tibia": "#6d28d9", "foot": "#6d28d9", "bulb": "#b4202a",
    "femur_servo": "#657080", "femur_horn": "#657080", "tibia_servo": "#657080", "tibia_horn": "#657080",
}
ORDER = ["femur_servo", "tibia_servo", "femur_horn", "tibia_horn", "coxa_bracket", "cover_femur", "femur_link",
         "stub_cap", "cover_tibia", "tibia", "stub_cap_tibia", "foot", "bulb"]


def _pl(pts, ox, oy, s):
    return "M" + "L".join("%.1f %.1f" % (ox + x * s, oy - y * s) for x, y in pts)


def make_svg(b):
    femur, tibia = poses(b.d)["standing"]
    soft = soft_hoses(b, femur, tibia)
    e = hose_ends(b, femur, tibia)
    W, H = 980, 950
    sc = 2.9
    items = []
    # side view: x, z
    side = project(b, femur, tibia, "side")
    top = project(b, femur, tibia, "top")
    gside = project(b, femur, tibia, "side", ghost=True)
    gtop = project(b, femur, tibia, "top", ghost=True)
    ox1, oy1 = 50, 315      # side view origin (x = 0, z = 0)
    ox2, oy2 = 50, 700      # top view origin (x = 0, y = 0) with y up
    # hose paths
    def hose_poly(view, pts, ox, oy):
        if view == "side":
            return _pl([(p[0], p[2]) for p in pts], ox, oy, sc)
        return _pl([(p[0], p[1]) for p in pts], ox, oy, sc)
    rigid = rigid_runs(b, femur, tibia)
    def draw(view, side_data, ox, oy, ghost):
        g = []
        for n in BOUGHT:
            d_ = "".join(_pl(l, ox, oy, sc) for l in ghost.get(n, []))
            g.append('<path d="%s" fill="none" stroke="#9aa5b2" stroke-width=".9" stroke-dasharray="4 3"/>' % d_)
        for n in ORDER:
            if n not in side_data or n in BOUGHT:
                continue
            col = COLORS[n]
            d_ = "".join(_pl(l, ox, oy, sc) for l in side_data[n])
            w = 0.8 if n.endswith(("servo", "horn")) else 1.1
            g.append('<path d="%s" fill="none" stroke="%s" stroke-width="%s" stroke-linecap="round" stroke-linejoin="round"%s/>'
                     % (d_, col, w, ' stroke-opacity=".7"' if "servo" in n or "horn" in n else ""))
        for pts in rigid:
            g.append('<path d="%s" fill="none" stroke="#e0a100" stroke-width="2.2" stroke-dasharray="5 3" stroke-linecap="round"/>'
                     % hose_poly(view, pts, ox, oy))
        for pts in soft.values():
            g.append('<path d="%s" fill="none" stroke="#e0a100" stroke-width="4" stroke-linecap="round" stroke-linejoin="round"/>'
                     % hose_poly(view, pts, ox, oy))
        return "\n".join(g)
    items.append('<text x="50" y="28" class="th">One leg, standing: from the side (above) and from above (below)</text>')
    items.append('<g>%s</g>' % draw("side", side, ox1, oy1, gside))
    items.append('<g>%s</g>' % draw("top", top, ox2, oy2, gtop))
    # floor line in the side view
    fh = float(b.d.params["leg"]["femur_axis_height"])
    items.append('<line x1="20" x2="%d" y1="%.1f" y2="%.1f" stroke="#1c2530" stroke-width="2"/>'
                 % (W - 20, oy1 + fh * sc, oy1 + fh * sc))
    items.append('<text x="%d" y="%.1f" class="tm" text-anchor="end">floor</text>' % (W - 24, oy1 + fh * sc + 14))
    # axes and labels
    leg = b.leg
    for lab, x in (("coxa axis", 0.0), ("femur axis", leg.fx), ("tibia axis", None)):
        if x is None:
            px, pz, _ = rot_point(rot_point((leg.tx, 0, 0), (leg.fx, 0, 0), femur), (0, 0, 0), 0), 0, 0
            px, _, pz = rot_point((leg.tx, 0, 0), (leg.fx, 0, 0), femur)
        else:
            px, pz = x, 0.0
        items.append('<circle cx="%.1f" cy="%.1f" r="3" fill="#1f5fbf"/>' % (ox1 + px * sc, oy1 - pz * sc))
        items.append('<text x="%.1f" y="%.1f" class="tm">%s</text>' % (ox1 + px * sc + 6, oy1 - pz * sc - 8, lab))
    # key
    kx, ky = 540, 50
    key = [("coxa bracket and its cover", COLORS["coxa_bracket"]), ("femur link and the cover of the tibia pocket", COLORS["femur_link"]),
           ("tibia and foot", COLORS["tibia"]), ("bulb (5 ml, estimate)", COLORS["bulb"]), ("servos and horns (bought), dashed", "#9aa5b2"),
           ("hose: soft pieces solid, rigid runs dashed", "#e0a100")]
    for i, (t, c_) in enumerate(key):
        items.append('<rect x="%d" y="%d" width="14" height="6" fill="%s"/><text x="%d" y="%d" class="tx">%s</text>'
                     % (kx, ky + i * 20, c_, kx + 22, ky + i * 20 + 7, t))
    items.append('<text x="%d" y="%d" class="tm">Lengths from params/robot.toml: coxa %g, femur %g, tibia %g mm.</text>'
                 % (kx, ky + 140, b.d.coxa, b.d.femur, b.d.tibia))
    items.append('<text x="%d" y="%d" class="tm">Standing pose: femur %.1f, tibia %.1f degrees.</text>' % (kx, ky + 158, femur, tibia))
    items.append('<text x="%d" y="%d" class="tm">Starting values; bulb and hose sizes are estimates (mech/README.md).</text>' % (kx, ky + 176))
    css = ("svg{font-family:system-ui,sans-serif}.th{font-size:17px;font-weight:600;fill:#1c2530}"
           ".tx{font-size:12.5px;fill:#1c2530}.tm{font-size:12px;fill:#657080}")
    return ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %d %d" width="%d" height="%d" role="img" '
            'aria-labelledby="ti de">\n<title id="ti">One leg of brody in CadQuery</title>\n'
            '<desc id="de">The printed parts of one leg with its three servos, the foot with its rubber bulb and the hose, '
            'standing, from the side and from above.</desc>\n<style>%s</style>\n<rect width="%d" height="%d" fill="#ffffff"/>\n%s\n</svg>\n'
            % (W, H, W, H, css, W, H, "\n".join(items)))


def rigid_runs(b, femur, tibia):
    """Centre lines of the polyamide hose inside the parts, at a pose, as polylines in the leg frame."""
    leg, d = b.leg, b.d
    fa, ta = (leg.fx, 0, 0), (leg.tx, 0, 0)
    zb = d("hose.offset")
    pts_f, _ = leg.foot_centerline(d("foot.default_bulb"))
    xf = leg.seat_x(d("foot.default_bulb"))
    foot = [(x, 0.0, z) for x, z in pts_f] + [(xf + d.bulb(d("foot.default_bulb"))["neck_len"] - 1.0, 0.0, 0.0)]
    tib = [(leg.tx + 26.0, 0.0, zb), (leg.lap_x0(), 0.0, zb)]
    xa, yh, zb_, Ra, th_e = leg._femur_arc
    fp = leg._femur_bore_start[0]
    fem = [(fp.x, yh, zb), (xa, yh, zb)]
    for i in range(1, 13):
        a_ = th_e * i / 12
        fem.append((xa + Ra * math.sin(a_), yh, zb + Ra * (1 - math.cos(a_))))
    def pl(lst, groups):
        out = []
        for p in lst:
            q = p
            if "t" in groups:
                q = rot_point(q, ta, tibia)
            if "f" in groups:
                q = rot_point(q, fa, femur)
            out.append(q)
        return out
    return [pl(foot, "tf"), pl(tib, "tf"), pl(fem, "f")]


# ------------------------------------------------------------------ comparing with the committed files
def _close(a, b, rel=2e-3, ab=0.11):
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(_close(a[k], b[k], rel, ab) for k in a)
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(_close(x, y, rel, ab) for x, y in zip(a, b))
    if isinstance(a, bool) or isinstance(b, bool) or isinstance(a, str) or isinstance(b, str):
        return a == b
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return abs(a - b) <= max(ab, rel * abs(a))
    return a == b


_NUM = re.compile(r"-?\d+\.?\d*")


def svg_close(a, b, tol=0.25):
    """Same text, with every number within tol (the kernel's last digit may differ between machines)."""
    if _NUM.sub("#", a) != _NUM.sub("#", b):
        return False
    na, nb = _NUM.findall(a), _NUM.findall(b)
    return len(na) == len(nb) and all(abs(float(x) - float(y)) <= tol for x, y in zip(na, nb))


# ------------------------------------------------------------------ main
def main(argv=None, built=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="exit 0 if the committed report and drawing are up to date")
    ap.add_argument("--no-export", action="store_true", help="write only the report and the drawing")
    ap.add_argument("--out-only", action="store_true", help="write only the files in mech/out (for the check)")
    a = ap.parse_args(argv)
    b = built or Built()
    if a.out_only:
        export(b)
        print("mech: wrote the files in %s" % OUT.relative_to(ROOT))
        return 0
    rep = dump_json(make_report(b))
    svg = make_svg(b)
    if a.check:
        bad = []
        if not REPORT.exists() or not _close(json.loads(REPORT.read_text()), json.loads(rep)):
            bad.append("mech/report.json")
        if not SVG.exists() or not svg_close(SVG.read_text(), svg):
            bad.append("docs/img/leg-cad.svg")
        if bad:
            print("stale: %s: run make mech" % ", ".join(bad), file=sys.stderr)
            return 1
        print("mech: report.json and leg-cad.svg are up to date")
        return 0
    if not a.no_export:
        export(b)
    if a.out_only:
        print("mech: wrote the files in %s" % OUT.relative_to(ROOT))
        return 0
    REPORT.write_text(rep)
    SVG.parent.mkdir(parents=True, exist_ok=True)
    SVG.write_text(svg)
    print("mech: wrote %s, %s and the files in %s" % (REPORT.relative_to(ROOT), SVG.relative_to(ROOT), OUT.relative_to(ROOT)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
