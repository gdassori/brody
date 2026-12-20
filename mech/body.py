#!/usr/bin/env python3
"""The body of brody in CadQuery (task 3.2a): two plates, the eight seats of the coxa servos, the spacers.

    body.py            write mech/out/*.stl and *.step of the body, add the "body" part to mech/report.json and write
                       docs/img/body-cad.svg (run after leg.py: make mech does both)
    body.py --check    exit 0 if the committed "body" part of the report and the drawing are what would be written

The place and the direction of the eight legs are in mech/layout.toml (proposed by this task, not yet in the parameter
file); the legs are those of leg.py. World frame: x forward, y to the left, z up, the origin at the centre of the body
in plan and at the height of the femur axes (the standing pose has the femur axes at z = 0 and the floor at -80).
Frame of a leg: leg.py's (x outward, y along the axes, z up); frame_of() puts it in the world.
"""
import argparse
import json
import math
import os
import sys
import tomllib
import warnings
from pathlib import Path

import cadquery as cq
import numpy as np
from shapely import affinity
from shapely.geometry import LineString, MultiPoint, Point, Polygon, box as sbox
from shapely.ops import unary_union

warnings.filterwarnings("ignore")
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import leg as L  # noqa: E402
from dims import ROOT, planar_ik, poses  # noqa: E402
from parts import V, box, cyl_z  # noqa: E402

LAYOUT = Path(os.environ.get("BRODY_LAYOUT", HERE / "layout.toml"))
OUT = HERE / "out"
SVG = ROOT / "docs" / "img" / "body-cad.svg"
COXA_RANGE = 35.0
PLATES = ["lower_plate", "upper_plate"]
BODY_PRINTED = PLATES + ["spacer"]
NAMES = ["L1", "L2", "L3", "L4", "R4", "R3", "R2", "R1"]      # round the body, from the front left


# ------------------------------------------------------------------ the layout and the place of a leg
class Layout:
    def __init__(self, path=LAYOUT):
        with open(path, "rb") as f:
            raw = tomllib.load(f)
        self.path = Path(path)
        self.body = raw["body"]
        self.limits = raw.get("limits", {})
        self.leg = raw.get("leg", {})
        self.legs = {e["name"]: e for e in raw["legs"]}
        self.length = float(self.body["length"])
        self.width = float(self.body["width"])
        self.t = float(self.body["plate_thickness"])
        self.gap = float(self.body["plate_gap"])


class Frame:
    """Where one leg is: leg frame -> world. The leg of the left side is the leg of leg.py turned to the direction of
    the mount (angle from the sideways axis towards the front); a right leg is the mirror image of the left one. With
    bulk = "rear" the leg is mirrored in its own plane first (the heavy side of the leg then looks to the rear)."""

    def __init__(self, entry):
        self.name = entry["name"]
        self.right = self.name.startswith("R")
        mx, my = entry["mount"]
        self.mx, self.my = float(mx), (-float(my) if self.right else float(my))
        self.angle = float(entry["angle"])
        self.phi = 90.0 - self.angle
        self.flip = entry.get("bulk", "front") == "rear"
        self.psi = float(entry.get("seat_angle", 0.0))

    def _fwd(self, theta):
        return -theta                  # on a left leg a forward turn is clockwise seen from above

    def pts(self, p, theta=0.0, chiral=True):
        """World xy of leg-frame points. chiral=False for what belongs to the body (the seat), which is not turned over
        with the heavy side of the leg."""
        q = np.array(p, float).reshape(-1, 2).copy()
        if self.flip and chiral:
            q[:, 1] *= -1
        a = math.radians(self.phi)
        c, s = math.cos(a), math.sin(a)
        x, y = q[:, 0] * c - q[:, 1] * s + self.mx, q[:, 0] * s + q[:, 1] * c + self.my
        if theta:
            a = math.radians(self._fwd(theta))
            c, s = math.cos(a), math.sin(a)
            dx, dy = x - self.mx, y - self.my
            x, y = self.mx + dx * c - dy * s, self.my + dx * s + dy * c
        if self.right:
            y = -y
        return np.stack([x, y], 1)

    def solid(self, shape, theta=0.0, chiral=True):
        s = shape.mirror("XZ") if (self.flip and chiral) else shape
        s = s.rotate(V(0, 0, 0), V(0, 0, 1), self.phi).translate(V(self.mx, self.my, 0))
        if theta:
            s = s.rotate(V(self.mx, self.my, 0), V(self.mx, self.my, 1), self._fwd(theta))
        return s.mirror("XZ") if self.right else s

    def direction(self, theta=0.0):
        """Unit vector of the leg in plan."""
        a = math.radians(self.phi + self._fwd(theta))
        return (math.cos(a), -math.sin(a) if self.right else math.sin(a))


def frames(lay):
    return {n: Frame(e) for n, e in lay.legs.items()}


# ------------------------------------------------------------------ the numbers of the body
class Geo:
    """z levels and seat dimensions from the dimensions file, the leg and the layout."""

    def __init__(self, b, lay):
        d = b.d
        g = d
        self.d, self.lay, self.leg = d, lay, b.leg
        fah = float(d.params["leg"]["femur_axis_height"])
        und = float(lay.body.get("underside_standing", d.params["body"]["underside_standing"]))
        self.z_under = -(fah - und)                       # underside of the lower plate
        self.t = lay.t
        self.z_low1 = self.z_under + lay.t                # top of the lower plate
        self.z_up0 = self.z_low1 + lay.gap                # underside of the upper plate
        self.z_up1 = self.z_up0 + lay.t
        self.sl, self.sw, self.sh = b.leg.sl, b.leg.sw, b.leg.sh
        self.sto = b.leg.sto
        self.c = g("print.servo_clearance")
        self.wall = g("body.seat_wall")
        self.x_long = -(self.sl - self.sto) - self.c      # the long end of the pocket (leg frame, before the turn psi)
        self.x_short = self.sto + self.c
        self.hw = self.sw / 2 + self.c
        self.slot_w = g("servo.cable_slot_w")
        self.ring = g("body.ring_round_seat")

    def seat_polys(self, fr):
        """Leg-frame polygons (turned by psi): pocket, outer, wall with the cable slot."""
        pocket = sbox(self.x_long, -self.hw, self.x_short, self.hw)
        outer = sbox(self.x_long - self.wall, -self.hw - self.wall, self.x_short + self.wall, self.hw + self.wall)
        slot = sbox(self.x_long - self.wall - 1, -self.slot_w / 2, self.x_long + 1, self.slot_w / 2)
        wall = outer.difference(pocket).difference(slot)
        rot = lambda p: affinity.rotate(p, fr.psi, origin=(0, 0))
        return rot(pocket), rot(outer), rot(wall), rot(slot)


def world_poly(fr, poly, theta=0.0):
    return Polygon(fr.pts(np.array(poly.exterior.coords)[:, :2], theta))


def poses_body(d, lay):
    """The poses of the leg for the body: those of dims.poses, the rest pose at the rest height of the layout (the
    plates are the lowest part of the body only if the horns and the brackets are above the floor), the travel from
    [limits] of the layout when it has them."""
    out = poses(d)
    lg = d.params["leg"]
    rh = float(lay.leg.get("rest_femur_axis_height", lg["rest_femur_axis_height"]))
    out["rest"] = planar_ik(d, float(lg["rest_foot_reach"]) - d.coxa, -rh)
    lim = {k: [float(a) for a in lay.limits.get(k, d.limits[k])] for k in ("femur", "tibia")}
    f, t = lim["femur"], lim["tibia"]
    for i, (a, b_) in enumerate([(f[0], t[0]), (f[0], t[1]), (f[1], t[0]), (f[1], t[1])]):
        out["corner%d" % (i + 1)] = (a, b_)
    fm, tm = sum(f) / 2, sum(t) / 2
    for i, (a, b_) in enumerate([(f[0], tm), (f[1], tm), (fm, t[0]), (fm, t[1])]):
        out["edge%d" % (i + 1)] = (a, b_)
    return out


# ------------------------------------------------------------------ what a leg sweeps through the plates
def _slab(z0, z1):
    return cq.Workplane("XY").box(600, 600, z1 - z0, centered=(True, True, False)).translate((0, 0, z0)).val()


def _pts_xy(shape):
    vs, _ = shape.tessellate(0.3, 0.3)
    return np.array([[v.x, v.y] for v in vs])


def sections(b, g, lay):
    """{slab: [(pose, part, 2D points)]} in the leg frame, coxa 0. Slabs: low = thickness of the lower plate, up =
    that of the upper plate, gap = between them (the whole plan of every part that is there)."""
    slabs = {"low": (g.z_under, g.z_low1), "up": (g.z_up0, g.z_up1), "gap": (g.z_low1, g.z_up0)}
    out = {k: [] for k in slabs}
    for pose, (f, t) in poses_body(b.d, lay).items():
        sol = L.pose_solids(b, f, t)
        sol.pop("body")
        for part, sh in sol.items():
            bb = sh.BoundingBox()
            for k, (z0, z1) in slabs.items():
                if bb.zmax <= z0 or bb.zmin >= z1:
                    continue
                if k == "gap":
                    out[k].append((pose, part, _pts_xy(sh)))
                    continue
                try:
                    sec = sh.intersect(_slab(z0, z1))
                    if sec.Volume() < 0.5:
                        continue
                    out[k].append((pose, part, _pts_xy(sec)))
                except Exception:
                    out[k].append((pose, part, _pts_xy(sh)))      # a failed boolean: the whole plan, on the safe side
    return out


def swept(entries, step=5.0, rng=COXA_RANGE):
    """Union, in the leg frame, of the plan hulls of the entries turned about the coxa axis from -rng to +rng."""
    angs = np.arange(-rng, rng + 1e-9, step)
    polys = []
    for _, _, p in entries:
        hull = MultiPoint([tuple(q) for q in p]).convex_hull
        if hull.geom_type != "Polygon":
            hull = hull.buffer(0.5)
        turned = [affinity.rotate(hull, a, origin=(0, 0)) for a in angs]
        for a, c in zip(turned, turned[1:]):
            polys.append(unary_union([a, c]).convex_hull)
    return unary_union(polys)


class Plan:
    """The 2D plan of the plates: the keep-outs of the legs, the seats, the outline, the spacers and the grid."""

    def __init__(self, b, lay=None):
        self.lay = lay or Layout()
        self.b = b
        self.g = g = Geo(b, self.lay)
        self.fr = frames(self.lay)
        d = b.d
        sec = sections(b, g, self.lay)
        m = d("body.cut_margin")
        self.keep = {}          # leg -> world polygon the plates must not have (swept section + margin)
        self.gapkeep = {}       # leg -> world polygon of everything of the leg between the plates
        for n, fr in self.fr.items():
            lo = swept(sec["low"] + sec["up"]).buffer(m)
            ga = swept(sec["gap"]).buffer(m)
            self.keep[n] = self._to_world(fr, lo)
            self.gapkeep[n] = self._to_world(fr, ga)
        self.seat = {}
        for n, fr in self.fr.items():
            pocket, outer, wall, slot = g.seat_polys(fr)
            self.seat[n] = {k: self._to_world(fr, v, False)
                            for k, v in (("pocket", pocket), ("outer", outer), ("wall", wall), ("slot", slot))}
        self.outline = self._outline()
        self.spacers = self._spacers()
        self.free = self._free_middle()

    @staticmethod
    def _to_world(fr, poly, chiral=True):
        if poly.geom_type == "MultiPolygon":
            return unary_union([Plan._to_world(fr, p, chiral) for p in poly.geoms])
        ext = Polygon(fr.pts(np.array(poly.exterior.coords)[:, :2], chiral=chiral),
                      [fr.pts(np.array(r.coords)[:, :2], chiral=chiral) for r in poly.interiors])
        return ext.buffer(0)

    def _outline(self):
        lay, d, g = self.lay, self.b.d, self.g
        r = d("body.corner_r")
        rect = sbox(-lay.length / 2 + r, -lay.width / 2 + r, lay.length / 2 - r, lay.width / 2 - r).buffer(r, 16)
        poly = rect.difference(unary_union(list(self.keep.values())))
        w = d("body.min_web") / 2
        poly = poly.buffer(-w).buffer(w)                       # no sliver or neck narrower than min_web
        if poly.geom_type == "MultiPolygon":
            poly = max(poly.geoms, key=lambda p: p.area)
        return poly

    def _spacers(self):
        """Eight spacers, one next to each seat, and four more round the middle; found on a grid of candidates."""
        d, g = self.b.d, self.g
        od, clear = d("body.spacer_od"), d("body.spacer_clear")
        legs = unary_union(list(self.gapkeep.values()))
        seats = unary_union([s["outer"] for s in self.seat.values()])
        ok = self.outline.buffer(-(od / 2 + 3.0)).difference(legs.buffer(clear - 2.0)).difference(seats.buffer(clear))
        chosen = []
        targets = [s["outer"].centroid for s in self.seat.values()]
        xs = np.arange(-self.lay.length / 2, self.lay.length / 2, 2.5)
        ys = np.arange(-self.lay.width / 2, self.lay.width / 2, 2.5)
        cand = [(x, y) for x in xs for y in ys if ok.contains(Point(x, y))]
        if not cand:
            return []
        C = np.array(cand)
        for tpt in targets:
            dist = np.hypot(C[:, 0] - tpt.x, C[:, 1] - tpt.y)
            for k in np.argsort(dist):
                p = C[k]
                if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= 30 for q in chosen):
                    chosen.append((float(p[0]), float(p[1])))
                    break
        return chosen

    def _free_middle(self):
        """The largest rectangle centred on the origin that is on the plate, clear of the seats, the spacers and the edge by
        grid_margin; (half length, half width)."""
        d = self.b.d
        mg = d("body.grid_margin")
        blocked = unary_union([s["outer"] for s in self.seat.values()]
                              + [Point(p).buffer(d("body.spacer_od") / 2) for p in self.spacers]).buffer(mg)
        free = self.outline.buffer(-mg).difference(blocked)
        best = (0.0, 0.0)
        for hx in np.arange(10, self.lay.length / 2, 2.5):
            lo, hi = 0.0, self.lay.width / 2
            for _ in range(12):
                mid = (lo + hi) / 2
                if free.contains(sbox(-hx, -mid, hx, mid)):
                    lo = mid
                else:
                    hi = mid
            if hx * lo > best[0] * best[1]:
                best = (hx, lo)
        self.free_rect = best
        return free

    def grid(self):
        d = self.b.d
        p = d("body.grid_pitch")
        hx, hy = self.free_rect
        out = []
        i = 0
        while i * p <= hx:
            j = 0
            while j * p <= hy:
                for sx in {1, -1}:
                    for sy in {1, -1}:
                        q = (sx * i * p, sy * j * p)
                        if q not in out:
                            out.append(q)
                j += 1
            i += 1
        return sorted(out)


# ------------------------------------------------------------------ the parts
def _extrude(poly, z0, z1):
    """A solid from a shapely polygon (with holes) between two heights."""
    if poly.geom_type == "MultiPolygon":
        return L_union([_extrude(p, z0, z1) for p in poly.geoms])
    wp = cq.Workplane("XY").workplane(offset=z0).polyline([tuple(q) for q in poly.exterior.coords[:-1]]).close()
    for r in poly.interiors:
        wp = wp.polyline([tuple(q) for q in r.coords[:-1]]).close()
    return wp.extrude(z1 - z0).val()


def L_union(parts):
    return parts[0].fuse(*parts[1:]).clean() if len(parts) > 1 else parts[0]


def lower_plate(pl):
    g, d = pl.g, pl.b.d
    plate = _extrude(pl.outline, g.z_under, g.z_low1)
    walls = [_extrude(s["wall"], g.z_under, g.z_up0) for s in pl.seat.values()]
    plate = L_union([plate] + walls)
    axes = [fr.pts([[0, 0]])[0] for fr in pl.fr.values()]
    # the holes: the collar of the horn side, the spacers (flat-head screws, flush with the underside), the grid
    cut = [cyl_z(x, y, g.z_under - 1, g.z_low1 + 1, d("body.shaft_hole_d") / 2) for x, y in axes]
    for x, y in pl.spacers:
        cut.append(cyl_z(x, y, g.z_under - 1, g.z_low1 + 1, 1.6))
        cut.append(cq.Workplane("XY").workplane(offset=g.z_under - 0.01).center(x, y)
                   .circle(d("body.countersink_d") / 2).workplane(offset=1.7).circle(1.6).loft().val())
    for x, y in pl.grid():
        cut.append(cyl_z(x, y, g.z_under - 1, g.z_low1 + 1, d("body.grid_hole") / 2))
    return plate.cut(*cut).clean()


def upper_plate(pl):
    g, d = pl.g, pl.b.d
    plate = _extrude(pl.outline, g.z_up0, g.z_up1)
    axes = [fr.pts([[0, 0]])[0] for fr in pl.fr.values()]
    z_servo_top = g.z_low1 + g.sh
    z_ring0 = z_servo_top + d("body.idler_air")
    rings = [cyl_z(x, y, z_ring0, g.z_up0 + 0.5, d("body.idler_ring_d") / 2) for x, y in axes]
    plate = L_union([plate] + rings)
    z_hole1 = z_servo_top + d("servo.idler_boss") + 0.6
    cut = [cyl_z(x, y, z_ring0 - 1, z_hole1, d("body.idler_hole_d") / 2) for x, y in axes]
    for x, y in pl.spacers:
        cut.append(cyl_z(x, y, g.z_up0 - 1, g.z_up1 + 1, 1.6))
    for x, y in pl.grid():
        cut.append(cyl_z(x, y, g.z_up0 - 1, g.z_up1 + 1, d("body.grid_hole") / 2))
    return plate.cut(*cut).clean()


def spacer(pl):
    g, d = pl.g, pl.b.d
    od, pd, pl_ = d("body.spacer_od"), d("body.spacer_pilot"), d("body.spacer_pilot_len")
    s = cyl_z(0, 0, g.z_low1, g.z_up0, od / 2)
    s = s.cut(cyl_z(0, 0, g.z_low1 - 1, g.z_low1 + pl_, pd / 2)).cut(cyl_z(0, 0, g.z_up0 - pl_, g.z_up0 + 1, pd / 2))
    return s


def coxa_servo(pl, fr):
    """The bought coxa servo in its seat (vertical, horn down) in the leg frame, turned by psi; placed by fr.solid."""
    g, d = pl.g, pl.b.d
    z1 = g.z_low1
    body = box(-(g.sl - g.sto), g.sto, -g.sw / 2, g.sw / 2, z1, z1 + g.sh)
    horn = cyl_z(0, 0, z1 - d("servo.horn_boss"), z1, d("servo.horn_boss_d") / 2)
    idler = cyl_z(0, 0, z1 + g.sh, z1 + g.sh + d("servo.idler_boss"), d("servo.idler_boss_d") / 2)
    s = body.fuse(horn).fuse(idler)
    return s.rotate(V(0, 0, 0), V(0, 0, 1), fr.psi)


class BodyBuilt:
    """The plates, the spacers, the eight coxa servos and the eight legs in the world."""

    def __init__(self, b=None, lay=None):
        self.b = b or L.Built()
        self.pl = pl = Plan(self.b, lay)
        self.printed = {"lower_plate": lower_plate(pl), "upper_plate": upper_plate(pl), "spacer": spacer(pl)}
        self.servos = {n: fr.solid(coxa_servo(pl, fr), chiral=False) for n, fr in pl.fr.items()}

    def spacer_at(self, p):
        return self.printed["spacer"].translate(V(p[0], p[1], 0))

    def body_solids(self):
        out = {"lower_plate": self.printed["lower_plate"], "upper_plate": self.printed["upper_plate"]}
        for i, p in enumerate(self.pl.spacers):
            out["spacer%d" % (i + 1)] = self.spacer_at(p)
        for n, s in self.servos.items():
            out["coxa_servo_" + n] = s
        return out

    def leg_solids(self, name, femur, tibia, theta=0.0):
        sol = L.pose_solids(self.b, femur, tibia)
        sol.pop("body")
        fr = self.pl.fr[name]
        return {n: fr.solid(s, theta) for n, s in sol.items()}


def cable_way(pl, n):
    """The slot of seat n opens towards the middle of the plates and a straight run from it to the centre of the plates
    stays on the outline and off the other seats."""
    s = pl.seat[n]
    slot, pocket = s["slot"].centroid, s["pocket"].centroid
    out_dir = (slot.x - pocket.x, slot.y - pocket.y)
    to_mid = (-slot.x, -slot.y)
    if out_dir[0] * to_mid[0] + out_dir[1] * to_mid[1] <= 0:
        return False
    run = LineString([(slot.x + 1.0 * out_dir[0] / math.hypot(*out_dir), slot.y + 1.0 * out_dir[1] / math.hypot(*out_dir)), (0, 0)])
    others = unary_union([v["outer"] for m, v in pl.seat.items() if m != n])
    return pl.outline.contains(run) and not run.intersects(others)


# ------------------------------------------------------------------ clearances
CUTOFF = 15.0   # a gap larger than this is not measured exactly: it is reported as the gap of the bounding boxes


def _bbgap(a, c):
    A, B = a.BoundingBox(), c.BoundingBox()
    dx = max(A.xmin - B.xmax, B.xmin - A.xmax, 0.0)
    dy = max(A.ymin - B.ymax, B.ymin - A.ymax, 0.0)
    dz = max(A.zmin - B.zmax, B.zmin - A.zmax, 0.0)
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def min_gap(sa, sc, cutoff=CUTOFF):
    """Smallest distance between two sets of solids {name: solid}; (gap, (name_a, name_c)). A pair whose boxes are more
    than cutoff apart counts as cutoff (it is not measured)."""
    best, who = cutoff, None
    for n, a in sa.items():
        for m, c in sc.items():
            if _bbgap(a, c) >= best:
                continue
            dd = a.distance(c) if hasattr(a, "distance") else a.distance(c)
            if dd < best:
                best, who = dd, (n, m)
    return best, who


def overlap_volume(sa, sc):
    """Largest volume shared by one solid of sa and one of sc."""
    worst, who = 0.0, None
    for n, a in sa.items():
        for m, c in sc.items():
            if _bbgap(a, c) > 0:
                continue
            try:
                v = a.intersect(c).Volume()
            except Exception:
                v = float("inf")
            if v > worst:
                worst, who = v, (n, m)
    return worst, who


def case_list(bt, lay):
    """The cases of the check: name -> {leg: (femur, tibia, theta)} for the eight legs, theta the coxa angle (+ forward)."""
    ph = poses_body(bt.b.d, lay)
    st, rs = ph["standing"], ph["rest"]
    cases = {"standing_0": {n: (*st, 0.0) for n in NAMES}, "rest_0": {n: (*rs, 0.0) for n in NAMES}}
    # round the ring of the legs the signs alternate, so that every pair of neighbours is at +35 and -35 (in both orders in
    # the two cases)
    for tag, sgn in (("a", 1.0), ("b", -1.0)):
        cases["standing_pm35_" + tag] = {n: (*st, sgn * COXA_RANGE * (1 if i % 2 == 0 else -1)) for i, n in enumerate(NAMES)}
    return cases


def _legs(bt, case):
    return {n: bt.leg_solids(n, f, t, th) for n, (f, t, th) in case.items()}


def leg_leg_gaps(bt, lay):
    """{case: {"A-B": gap}} for every pair of legs whose boxes are near; the smallest gap is the exact distance."""
    out = {}
    for cname, case in case_list(bt, lay).items():
        legs = _legs(bt, case)
        res = {}
        for i, a in enumerate(NAMES):
            for c in NAMES[i + 1:]:
                gp, who = min_gap(legs[a], legs[c])
                res["%s-%s" % (a, c)] = [round(gp, 2), who]
        out[cname] = res
    return out


def leg_body_gaps(bt, lay):
    """{case: {leg: [gap, (leg part, body part)], ...}} and the largest overlap volume found."""
    out, worst = {}, 0.0
    body = bt.body_solids()
    for cname, case in case_list(bt, lay).items():
        legs = _legs(bt, case)
        res = {}
        for n in NAMES:
            gp, who = min_gap(legs[n], body, cutoff=CUTOFF)
            v, vw = overlap_volume(legs[n], body)
            worst = max(worst, v)
            res[n] = [round(gp, 2), who]
        out[cname] = res
    return out, worst


# ------------------------------------------------------------------ the report
import parts as _parts  # noqa: E402

_parts.BED.update({"lower_plate": [], "upper_plate": [((1, 0, 0), 180)], "spacer": []})   # upper plate: top face on the bed
PLATE_BED = 250.0


def sizes(bt):
    d = bt.b.d
    out = {}
    for n in BODY_PRINTED:
        s = bt.printed[n]
        bb = _parts.on_bed(n, s).BoundingBox()
        bed = PLATE_BED if n in PLATES else d("print.bed")
        out[n] = {
            "bed_mm": [round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)],
            "volume_mm3": round(s.Volume()),
            "mass_g": round(L.mass_of(d, s.Volume()), 1),
            "solids": len(s.Solids()),
            "valid": bool(s.isValid()),
            "bed_limit_mm": bed,
            "fits_bed": bool(max(bb.xlen, bb.ylen, bb.zlen) <= bed),
        }
    return out


def travel_body_gaps(bt, lay):
    """Smallest gap between the body and the legs L1 and L2 (the two kinds of leg) at every pose of the travel, with the
    coxa at -35, 0 and +35: {pose: [gap, (leg, leg part, body part)]}."""
    body = bt.body_solids()
    out = {}
    for pose, (f, t) in poses_body(bt.b.d, lay).items():
        if pose in ("standing", "rest"):
            continue
        best = (CUTOFF, None)
        for ln in ("L1", "L2"):
            for th in (-COXA_RANGE, 0.0, COXA_RANGE):
                gp, who = min_gap(bt.leg_solids(ln, f, t, th), body)
                if gp < best[0]:
                    best = (gp, (ln,) + tuple(who) if who else None)
        out[pose] = [round(best[0], 2), best[1]]
    return out


def make_body_report(bt):
    pl, lay, d = bt.pl, bt.pl.lay, bt.b.d
    parts = sizes(bt)
    n_sp = len(pl.spacers)
    total = parts["lower_plate"]["mass_g"] + parts["upper_plate"]["mass_g"] + n_sp * parts["spacer"]["mass_g"]
    ll = leg_leg_gaps(bt, lay)
    lb, ov = leg_body_gaps(bt, lay)
    hx, hy = pl.free_rect
    cases = case_list(bt, lay)
    return {
        "about": "generated by mech/body.py from mech/layout.toml, params/robot.toml and mech/dims.toml; do not edit",
        "layout_file": "mech/layout.toml",
        "plates_mm": {"length": lay.length, "width": lay.width, "thickness": lay.t, "gap": lay.gap,
                      "outline_bounds": [round(v, 1) for v in pl.outline.bounds],
                      "z_underside": round(pl.g.z_under, 2), "z_lower_top": round(pl.g.z_low1, 2),
                      "z_upper_underside": round(pl.g.z_up0, 2), "z_upper_top": round(pl.g.z_up1, 2)},
        "parts": parts,
        "printed_mass_g": {"plates_and_spacers": round(total, 1), "spacers": n_sp},
        "spacers_xy": [[round(x, 1), round(y, 1)] for x, y in pl.spacers],
        "free_middle_mm": {"length": round(2 * hx, 1), "width": round(2 * hy, 1)},
        "grid": {"pitch_mm": d("body.grid_pitch"), "holes_per_plate": len(pl.grid()), "hole_d_mm": d("body.grid_hole")},
        "seats": {n: {"axis_xy": [round(float(v), 2) for v in fr.pts([[0, 0]])[0]],
                      "seat_angle_deg": fr.psi, "leg_direction_deg_from_x": round(math.degrees(
                          math.atan2(fr.direction()[1], fr.direction()[0])), 1)} for n, fr in pl.fr.items()},
        "poses_deg": {k: [round(v[0], 2), round(v[1], 2)] for k, v in poses_body(d, lay).items()
                      if k in ("standing", "rest")},
        "cases": {c: {n: [round(v, 1) for v in e] for n, e in cs.items() if n in ("L1", "L2")} for c, cs in cases.items()},
        "gaps_leg_leg_mm": ll,
        "gaps_leg_body_mm": lb,
        "max_leg_body_overlap_mm3": round(ov, 3),
        "travel_vs_body_mm": travel_body_gaps(bt, lay),
        "limits_deg": {k: [float(v) for v in lay.limits.get(k, d.limits[k])] for k in ("femur", "tibia")},
        "estimates": sorted(k for k in d.estimates() if k.startswith("servo.")) + [
            "the coxa servo seat is a box round the housing: its ears (not in any source) are not used; the servo is held by "
            "the walls, the lower plate and the ring under the upper plate",
            "cable sockets of the coxa servo on the back face, the cable leaves through the slot of the seat wall",
        ],
    }


# ------------------------------------------------------------------ files
def export(bt, out=OUT):
    out.mkdir(parents=True, exist_ok=True)
    for n in BODY_PRINTED:
        s = bt.printed[n]
        cq.exporters.export(cq.Workplane(obj=_parts.on_bed(n, s)), str(out / (n + ".stl")), tolerance=0.05, angularTolerance=0.1)
        cq.exporters.export(cq.Workplane(obj=s), str(out / (n + ".step")))
    ph = poses_body(bt.b.d, bt.pl.lay)
    for pose in ("standing", "rest"):
        asm = cq.Assembly()
        for n, s in bt.body_solids().items():
            asm.add(s, name=n)
        for ln in NAMES:
            for n, s in bt.leg_solids(ln, *ph[pose]).items():
                asm.add(s, name="%s_%s" % (ln, n))
        asm.save(str(out / ("body_%s.step" % pose)))


# ------------------------------------------------------------------ the drawing
def _hulls(bt, pose, view):
    """{leg: [(part, polygon)]} in world plan (xy) or side (x, z) for a pose."""
    out = {}
    for ln in NAMES:
        items = []
        for n, s in bt.leg_solids(ln, *pose).items():
            vs, _ = s.tessellate(0.5, 0.5)
            pts = [(v.x, v.y) if view == "top" else (v.x, v.z) for v in vs]
            hull = MultiPoint(pts).convex_hull
            items.append((n, hull))
        out[ln] = items
    return out


def _path(poly, ox, oy, s):
    if poly.geom_type == "MultiPolygon":
        return "".join(_path(p, ox, oy, s) for p in poly.geoms)
    return "M" + "L".join("%.1f %.1f" % (ox + x * s, oy - y * s) for x, y in poly.exterior.coords) + "Z"


def make_svg(bt):
    pl, lay, d = bt.pl, bt.pl.lay, bt.b.d
    g = pl.g
    ph = poses_body(d, lay)
    st = ph["standing"]
    sc = 1.0
    W, H = 780, 1190
    top = _hulls(bt, st, "top")
    side = _hulls(bt, st, "side")
    o = []
    o.append('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %d %d" width="%d" height="%d" font-family="sans-serif">' % (W, H, W, H))
    o.append('<rect width="%d" height="%d" fill="#ffffff"/>' % (W, H))
    o.append('<text x="20" y="28" font-size="17" font-weight="bold">brody: the body with the eight legs, standing (CAD, task 3.2a; layout proposed)</text>')
    # ---- top view
    ox, oy = 390, 310
    o.append('<text x="20" y="54" font-size="13" fill="#444">from above (front is up)</text>')
    # world (x forward, y left) -> page: page x = ox - y*sc, page y = oy - x*sc ; implemented by swapping axes
    def tp(poly):
        return Polygon([(-y, x) for x, y in poly.exterior.coords]) if poly.geom_type == "Polygon" else unary_union(
            [tp(p) for p in poly.geoms])
    o.append('<path d="%s" fill="#eef1f4" stroke="#334155" stroke-width="1.4"/>' % _path(tp(pl.outline), ox, oy, sc))
    for n in ("R4", "R3", "R2", "R1", "L4", "L3", "L2", "L1"):
        for part, hull in sorted(top[n], key=lambda e: L.ORDER.index(e[0]) if e[0] in L.ORDER else -1):
            if hull.geom_type != "Polygon":
                continue
            col = L.COLORS.get(part, "#888888")
            o.append('<path d="%s" fill="%s" fill-opacity="0.22" stroke="%s" stroke-width="0.8"/>' % (_path(tp(hull), ox, oy, sc), col, col))
    for n, s in pl.seat.items():
        o.append('<path d="%s" fill="#3b82f6" fill-opacity="0.35" stroke="#1d4ed8" stroke-width="0.9"/>' % _path(tp(s["outer"]), ox, oy, sc))
    for n, fr in pl.fr.items():
        ax_, ay_ = fr.pts([[0, 0]])[0]
        o.append('<circle cx="%.1f" cy="%.1f" r="2.4" fill="#111"/>' % (ox - ay_ * sc, oy - ax_ * sc))
    for x, y in pl.spacers:
        o.append('<circle cx="%.1f" cy="%.1f" r="%.1f" fill="none" stroke="#111" stroke-width="1"/>' % (ox - y * sc, oy - x * sc, d("body.spacer_od") / 2 * sc))
    hx, hy = pl.free_rect
    o.append('<path d="%s" fill="none" stroke="#16a34a" stroke-dasharray="5 4" stroke-width="1.1"/>' % _path(tp(sbox(-hx, -hy, hx, hy)), ox, oy, sc))
    o.append('<text x="%.1f" y="%.1f" font-size="11" fill="#15803d" text-anchor="middle">free middle %.0f x %.0f (M3 grid %.0f mm)</text>'
             % (ox, oy - 4, 2 * hx, 2 * hy, d("body.grid_pitch")))
    for n, fr in pl.fr.items():
        foot = None
        for part, hull in top[n]:
            if part == "bulb":
                foot = hull.centroid
        if foot is None:
            continue
        o.append('<text x="%.1f" y="%.1f" font-size="15" font-weight="bold" text-anchor="middle">%s</text>'
                 % (ox - foot.y * sc, oy - foot.x * sc + 5, n))
    # dimensions: length and width of the plates
    b0 = pl.outline.bounds
    xl, xr = ox - b0[3] * sc, ox - b0[1] * sc
    yb, yt = oy - b0[0] * sc, oy - b0[2] * sc
    o.append('<g stroke="#b91c1c" stroke-width="1" fill="#b91c1c" font-size="12">')
    o.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f"/><text x="%.1f" y="%.1f" text-anchor="middle" stroke="none">%.0f mm (width of the plates)</text>'
             % (xl, yb + 22, xr, yb + 22, (xl + xr) / 2, yb + 38, b0[3] - b0[1]))
    o.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f"/><text x="%.1f" y="%.1f" stroke="none" transform="rotate(-90 %.1f %.1f)" text-anchor="middle">%.0f mm (length)</text>'
             % (xr + 22, yb, xr + 22, yt, xr + 38, (yb + yt) / 2, xr + 38, (yb + yt) / 2, b0[2] - b0[0]))
    o.append('</g>')
    # ---- table of the mounts
    o.append('<g font-size="12" fill="#111">')
    o.append('<text x="20" y="985" font-weight="bold" font-size="13">The layout (mount x, y in mm; angle of the leg from the sideways axis towards the front)</text>')
    row = 1005
    for n in ("L1", "L2", "L3", "L4", "R1", "R2", "R3", "R4"):
        e = lay.legs[n]
        col = 20 if n[0] == "L" else 400
        if n[0] == "R" and n == "R1":
            row = 1005
        o.append('<text x="%d" y="%d">%s  mount (%.1f, %.1f)  angle %.1f deg  heavy side %s</text>'
                 % (col, row, n, e["mount"][0], e["mount"][1], e["angle"], e.get("bulk", "front")))
        row += 17
    o.append('<text x="20" y="1090" fill="#444">blue: coxa servo seats; black dots: coxa axes; circles: spacers; dashed green: the free middle of the plates</text>')
    o.append('<text x="20" y="1107" fill="#444">the legs are the hulls of their parts at the standing pose (femur %.0f, tibia %.0f deg); L1 to L4 on the left, R1 to R4 on the right</text>' % st)
    o.append('<text x="20" y="1124" fill="#444">travel proposed: femur %s deg, tibia %s deg (the corner of finding F13 is cut)</text>'
             % (lay.limits.get("femur", d.limits["femur"]), lay.limits.get("tibia", d.limits["tibia"])))
    o.append('</g>')
    # ---- side view
    sx, sz = 390, 900
    o.append('<text x="20" y="%d" font-size="13" fill="#444">from the left side (front is to the right)</text>' % (sz - 200))
    zs = lambda z: sz - (z + 80) * sc          # z = -80 is the floor
    xs = lambda x: sx + x * sc
    o.append('<line x1="20" y1="%.1f" x2="%d" y2="%.1f" stroke="#555" stroke-width="1.5"/>' % (zs(-80), W - 20, zs(-80)))
    o.append('<text x="22" y="%.1f" font-size="11" fill="#555">floor</text>' % (zs(-80) + 13))
    for n in ("R4", "R3", "R2", "R1", "L4", "L3", "L2", "L1"):
        for part, hull in sorted(side[n], key=lambda e: L.ORDER.index(e[0]) if e[0] in L.ORDER else -1):
            if hull.geom_type != "Polygon":
                continue
            col = L.COLORS.get(part, "#888888")
            op = 0.2 if n[0] == "L" else 0.1
            pts = "M" + "L".join("%.1f %.1f" % (xs(x), zs(z)) for x, z in hull.exterior.coords) + "Z"
            o.append('<path d="%s" fill="%s" fill-opacity="%.2f" stroke="%s" stroke-width="0.7" stroke-opacity="%.2f"/>' % (pts, col, op, col, 0.9 if n[0] == "L" else 0.4))
    bx0, bx1 = pl.outline.bounds[0], pl.outline.bounds[2]
    for z0, z1, col in ((g.z_under, g.z_low1, "#334155"), (g.z_up0, g.z_up1, "#334155")):
        o.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="%s"/>' % (xs(bx0), zs(z1), (bx1 - bx0) * sc, (z1 - z0) * sc, col))
    for n, s in pl.seat.items():
        if n[0] != "L":
            continue
        bb = s["outer"].bounds
        o.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="#3b82f6" fill-opacity="0.3" stroke="#1d4ed8" stroke-width="0.7"/>'
                 % (xs(bb[0]), zs(g.z_up0), (bb[2] - bb[0]) * sc, (g.z_up0 - g.z_under) * sc))
    o.append('<g stroke="#b91c1c" stroke-width="1" fill="#b91c1c" font-size="12">')
    o.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f"/><text x="%.1f" y="%.1f" stroke="none" text-anchor="middle">%.0f mm (length)</text>'
             % (xs(bx0), zs(-80) + 26, xs(bx1), zs(-80) + 26, xs((bx0 + bx1) / 2), zs(-80) + 42, bx1 - bx0))
    xr_ = xs(bx1) + 14
    o.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f"/><text x="%.1f" y="%.1f" stroke="none">plates %.0f + gap %.0f + %.0f = %.0f mm</text>'
             % (xr_, zs(g.z_under), xr_, zs(g.z_up1), xr_ + 6, zs(0) + 4, lay.t, lay.gap, lay.t, g.z_up1 - g.z_under))
    o.append('<text x="%.1f" y="%.1f" stroke="none">femur axes at z = 0, floor at -80 (standing)</text>' % (xs(bx0) - 60, zs(-80) - 6))
    o.append('</g>')
    o.append('</svg>')
    return "\n".join(o) + "\n"


# ------------------------------------------------------------------ main
def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="exit 0 if the committed body report and drawing are up to date")
    ap.add_argument("--out-only", action="store_true", help="write only the files in mech/out")
    a = ap.parse_args(argv)
    bt = BodyBuilt()
    if a.out_only:
        export(bt)
        print("mech: wrote the body files in %s" % OUT.relative_to(ROOT))
        return 0
    rep = make_body_report(bt)
    svg = make_svg(bt)
    committed = json.loads(L.REPORT.read_text()) if L.REPORT.exists() else {}
    if a.check:
        bad = []
        if "body" not in committed or not L._close(committed["body"], json.loads(json.dumps(rep))):
            bad.append("mech/report.json (body)")
        if not SVG.exists() or not L.svg_close(SVG.read_text(), svg):
            bad.append("docs/img/body-cad.svg")
        if bad:
            print("stale: %s: run make mech" % ", ".join(bad), file=sys.stderr)
            return 1
        print("mech: the body part of report.json and body-cad.svg are up to date")
        return 0
    export(bt)
    committed["body"] = rep
    L.REPORT.write_text(L.dump_json(committed))
    SVG.write_text(svg)
    print("mech: wrote the body in %s, %s and the files in %s" % (L.REPORT.relative_to(ROOT), SVG.relative_to(ROOT), OUT.relative_to(ROOT)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
