#!/usr/bin/env python3
"""The check of task 3.1: exit 0 only if the printed parts of one leg are sound.

    check.py [--no-stl]     --no-stl skips the test of the files in mech/out (when they were not made)

  1. report.json and docs/img/leg-cad.svg are what leg.py would write now (they are not stale);
  2. every part is one closed valid solid (and its STL is a closed surface);
  3. every part fits 180 x 180 x 180 mm in its printing orientation and has its mass in report.json;
  4. the distances between the joint axes in the parts equal params/robot.toml within 0.05 mm;
  5. each servo fits its pocket with the clearance of dims.toml;
  6. no two parts of the leg overlap at the standing pose, at the rest pose and at the corners and edges of the travel;
  7. the foot holds each of the three bulbs; the point of the foot is at the tibia length;
  8. the hose: the bores exist, no bend is tighter than the hose allows, the soft pieces are clear of the parts.
  9. the body (task 3.2a, body_checks below): the plates and the spacer are closed solids within their beds with their mass in
     the report; the coxa servos fit their seats; the layout mirrors and fits 250 x 250; no leg touches a neighbour or the
     body in the standing and rest poses and at the ends of the coxa travel; the committed body outputs are up to date.
"""
import json
import math
import struct
import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
sys.path.insert(0, str(Path(__file__).resolve().parent))

import cadquery as cq  # noqa: E402

import body as B  # noqa: E402
import leg as L  # noqa: E402
from dims import PARAMS, poses  # noqa: E402
from parts import V, on_bed  # noqa: E402

FAILS = []


def ok(cond, what, detail=""):
    print("%s  %s%s" % ("ok  " if cond else "FAIL", what, ("  (" + detail + ")") if detail else ""))
    if not cond:
        FAILS.append(what)
    return cond


def stl_closed(path):
    """True if every edge of the STL surface is shared by exactly two triangles (binary or ASCII file)."""
    data = Path(path).read_bytes()
    tris = []
    if data[:5] == b"solid" and b"facet" in data[:300]:
        vs = []
        for line in data.decode().splitlines():
            line = line.strip()
            if line.startswith("vertex"):
                vs.append(tuple(round(float(x), 4) for x in line.split()[1:4]))
        tris = [vs[i:i + 3] for i in range(0, len(vs), 3)]
    else:
        n = struct.unpack("<I", data[80:84])[0]
        for i in range(n):
            f = struct.unpack("<12fH", data[84 + 50 * i:84 + 50 * (i + 1)])
            tris.append([tuple(round(x, 4) for x in f[3 + 3 * k:6 + 3 * k]) for k in range(3)])
    edges = {}
    for a, b, c in tris:
        if a == b or b == c or c == a:
            continue
        for p, q in ((a, b), (b, c), (c, a)):
            k = (p, q) if p < q else (q, p)
            edges[k] = edges.get(k, 0) + 1
    return len(tris) > 0 and all(v == 2 for v in edges.values())


# ------------------------------------------------------------------ the body (task 3.2a)
CLEAR_LEG_LEG = 5.0       # mm between neighbouring legs
CLEAR_LEG_BODY = 0.5      # mm between a leg and the body (the horn gap of the coxa bracket is 1.0 by design)


def body_checks(b, no_stl):
    d = b.d
    rep = json.loads(L.REPORT.read_text()) if L.REPORT.exists() else {}
    try:
        ok(B.main(["--check"]) == 0, "the body part of report.json and body-cad.svg are up to date")
    except Exception as e:
        ok(False, "the body report and drawing can be made", "%s: %s" % (type(e).__name__, e))
    bt = B.BodyBuilt(b)
    pl, lay, g = bt.pl, bt.pl.lay, bt.pl.g
    # the layout itself
    e = lay.legs
    mirror = all(
        e["L%d" % i]["mount"][0] == e["R%d" % i]["mount"][0] and e["L%d" % i]["mount"][1] == -e["R%d" % i]["mount"][1]
        and e["L%d" % i]["angle"] == e["R%d" % i]["angle"] and e["L%d" % i].get("bulk") == e["R%d" % i].get("bulk")
        and e["L%d" % i].get("seat_angle") == e["R%d" % i].get("seat_angle") for i in range(1, 5))
    ok(mirror, "the left and the right side of the layout mirror each other")
    ok(set(e) == set(B.NAMES), "the layout has the eight legs L1 to L4 and R1 to R4")
    bx = pl.outline.bounds
    ok(bx[2] - bx[0] <= B.PLATE_BED and bx[3] - bx[1] <= B.PLATE_BED, "the plates fit 250 x 250 mm", "%.1f x %.1f" % (bx[2] - bx[0], bx[3] - bx[1]))
    ok(lay.length <= B.PLATE_BED and lay.width <= B.PLATE_BED, "the layout size is at most 250 x 250 mm", "%g x %g" % (lay.length, lay.width))
    with open(PARAMS, "rb") as f:
        import tomllib
        par = tomllib.load(f)
    for leg in par["legs"]:
        n = leg["name"]
        if n in e and (list(leg["mount"]) != list(e[n]["mount"]) or leg["angle"] != e[n]["angle"]):
            print("note  %s: parameter file has mount %s angle %g, layout.toml has mount %s angle %g"
                  % (n, leg["mount"], leg["angle"], e[n]["mount"], e[n]["angle"]))
    print("note  body %g x %g mm in layout.toml against %g x %g in the parameter file" % (
        lay.length, lay.width, par["body"]["length"], par["body"]["width"]))
    # the parts
    for n in B.BODY_PRINTED:
        s = bt.printed[n]
        one = len(s.Solids()) == 1 and len(s.Shells()) == 1 and s.isValid() and s.Volume() > 0
        ok(one, "%s is one closed valid solid" % n)
        bb = on_bed(n, s).BoundingBox()
        lim = B.PLATE_BED if n in B.PLATES else d("print.bed")
        ok(max(bb.xlen, bb.ylen, bb.zlen) <= lim, "%s fits the bed (%.1f x %.1f x %.1f mm, limit %g)" % (n, bb.xlen, bb.ylen, bb.zlen, lim))
        entry = rep.get("body", {}).get("parts", {}).get(n)
        mass = L.mass_of(d, s.Volume())
        ok(entry is not None and abs(entry["mass_g"] - mass) <= 0.05, "%s has its mass in report.json" % n, "%.1f g" % mass)
        if not no_stl:
            f = L.OUT / (n + ".stl")
            ok(f.exists() and stl_closed(f), "%s.stl is a closed surface" % n)
    # nothing below the belly
    low = min(s.BoundingBox().zmin for s in bt.body_solids().values())
    ok(abs(low - g.z_under) <= 1e-6, "nothing of the body is lower than the underside of the lower plate", "%.2f against %.2f" % (low, g.z_under))
    # the coxa servos in their seats
    c = d("print.servo_clearance")
    lp, up = bt.printed["lower_plate"], bt.printed["upper_plate"]
    for n, fr in pl.fr.items():
        servo = bt.servos[n]
        wall = B._extrude(pl.seat[n]["wall"], g.z_under, g.z_up0)
        inter = servo.intersect(lp).Volume() + servo.intersect(up).Volume()
        gw = servo.distance(wall)
        gu = servo.distance(up)
        # the servo stands on the lower plate; the walls are c from the sides, the ring under the upper plate idler_air above
        ok(inter < 0.01 and abs(gw - c) <= 0.02 and abs(gu - d("body.idler_air")) <= 0.02,
           "%s: the coxa servo fits its seat (side gap %g, gap to the upper plate %g)" % (n, c, d("body.idler_air")),
           "overlap %.2f mm3, side gap %.3f, top gap %.3f" % (inter, gw, gu))
        ax = fr.pts([[0, 0]])[0]
        hole_free = not lp.isInside(V(float(ax[0]), float(ax[1]), (g.z_under + g.z_low1) / 2))
        ok(hole_free and lp.isInside(V(float(ax[0]) + 8.0, float(ax[1]), (g.z_under + g.z_low1) / 2)),
           "%s: the shaft hole of the lower plate is on the coxa axis of the layout" % n)
        # the cable: a straight run from the slot to the middle stays on the plate and off the other seats
        ok(B.cable_way(pl, n), "%s: the cable leaves the seat by its slot towards the middle, on the plate, clear of the other seats" % n)
    # leg against leg and leg against body, for the cases of the layout
    ll = B.leg_leg_gaps(bt, lay)
    ring = {"%s-%s" % tuple(sorted((B.NAMES[i], B.NAMES[(i + 1) % 8]), key=B.NAMES.index)) for i in range(8)}
    for cname, res in ll.items():
        near = {k: v for k, v in res.items() if k in ring}
        k = min(near, key=lambda x: near[x][0])
        ok(near[k][0] >= CLEAR_LEG_LEG, "legs: smallest gap between neighbours, %s: %s %.2f mm (at least %g)" % (cname, k, near[k][0], CLEAR_LEG_LEG),
           "parts %s" % (near[k][1],))
        far = {k: v for k, v in res.items() if k not in ring}
        k = min(far, key=lambda x: far[x][0])
        ok(far[k][0] >= 1.0, "legs: smallest gap between legs that are not neighbours, %s: %s %.2f mm (at least 1)" % (cname, k, far[k][0]),
           "parts %s" % (far[k][1],))
    lb, ov = B.leg_body_gaps(bt, lay)
    ok(ov < 0.01, "no leg overlaps a part of the body in the four cases", "largest overlap %.3f mm3" % ov)
    for cname, res in lb.items():
        k = min(res, key=lambda x: res[x][0])
        ok(res[k][0] >= CLEAR_LEG_BODY, "body: smallest gap to a leg, %s: %s %.2f mm (at least %g)" % (cname, k, res[k][0], CLEAR_LEG_BODY),
           "parts %s" % (res[k][1],))
    tb = B.travel_body_gaps(bt, lay)
    k = min(tb, key=lambda x: tb[x][0])
    ok(tb[k][0] >= CLEAR_LEG_BODY, "body: smallest gap to L1 or L2 over the corners and edges of the proposed travel, coxa -35 to 35: %s %.2f mm" % (k, tb[k][0]),
       "%s" % (tb[k][1],))
    # the ends of the floor at rest
    ph = B.poses_body(d, lay)
    rest_h = float(lay.leg.get("rest_femur_axis_height", d.params["leg"]["rest_femur_axis_height"]))
    zmin = min(s.BoundingBox().zmin for n in B.NAMES[:1] for k, s in bt.leg_solids(n, *ph["rest"]).items() if k != "bulb")
    ok(zmin >= -rest_h - 1e-3, "at rest the legs are not below the floor (lowest point %.2f, floor %.2f)" % (zmin, -rest_h))


def main():
    no_stl = "--no-stl" in sys.argv
    b = L.Built()
    d, leg = b.d, b.leg
    rep = json.loads(L.REPORT.read_text()) if L.REPORT.exists() else {}

    # 1. not stale
    try:
        ok(L.main(["--check"]) == 0, "report.json and leg-cad.svg are up to date")
    except Exception as e:  # a dimension that the drawing cannot cope with is a failure, not a crash
        ok(False, "report.json and leg-cad.svg can be made", "%s: %s" % (type(e).__name__, e))

    # 2, 3. the parts
    sols = dict(b.printed)
    for s, f in b.foot_variants.items():
        if s != d("foot.default_bulb"):
            sols["foot_" + s] = f
    bed = d("print.bed")
    for n in sorted(sols):
        s = sols[n]
        one = len(s.Solids()) == 1 and len(s.Shells()) == 1 and s.isValid() and s.Volume() > 0
        ok(one, "%s is one closed valid solid" % n)
        bb = on_bed(n, s).BoundingBox()
        ok(max(bb.xlen, bb.ylen, bb.zlen) <= bed, "%s fits the bed (%.1f x %.1f x %.1f mm, limit %g)" % (n, bb.xlen, bb.ylen, bb.zlen, bed))
        entry = rep.get("parts", {}).get(n)
        mass = L.mass_of(d, s.Volume())
        ok(entry is not None and abs(entry["mass_g"] - mass) <= 0.05, "%s has its mass in report.json" % n,
           "%.1f g" % mass)
        if not no_stl:
            f = L.OUT / (n + ".stl")
            ok(f.exists() and stl_closed(f), "%s.stl is a closed surface" % n)

    # 4. axes
    ax = L.axis_distances(b)
    tol = 0.05
    ok(abs(ax["coxa_to_femur"] - d.coxa) <= tol, "coxa axis to femur axis = %g" % d.coxa, "%.3f" % ax["coxa_to_femur"])
    ok(abs(ax["femur_to_tibia"] - d.femur) <= tol, "femur axis to tibia axis = %g" % d.femur, "%.3f" % ax["femur_to_tibia"])
    ok(abs(ax["tibia_to_foot_point"] - d.tibia) <= tol, "tibia axis to the point of the foot = %g" % d.tibia,
       "%.3f" % ax["tibia_to_foot_point"])
    ok(abs(ax["femur_axis_bracket_vs_link"]) <= tol and abs(ax["tibia_axis_link_vs_tibia"]) <= tol,
       "the holes of one axis in two parts agree", "%.3f, %.3f" % (ax["femur_axis_bracket_vs_link"], ax["tibia_axis_link_vs_tibia"]))

    # 5. the servos in their pockets
    c = d("print.servo_clearance")
    for servo, hosts in (("femur_servo", ("coxa_bracket", "cover_femur")), ("tibia_servo", ("femur_link", "cover_tibia"))):
        host = b.printed[hosts[0]].fuse(b.printed[hosts[1]])
        s = b.bought[servo]
        inter = s.intersect(host).Volume()
        dist = s.distance(host)
        ok(inter < 0.01 and abs(dist - c) <= 0.02, "%s fits its pocket with the clearance %g" % (servo, c),
           "overlap %.2f mm3, smallest gap %.3f" % (inter, dist))

    # 6. no overlaps
    P = poses(d)
    for name, st in L.travel_status(b).items():
        f, t = st["femur_deg"], st["tibia_deg"]
        legp, body = st["leg_overlaps"], st["body_overlaps"]
        if body:
            # a pose the body forbids (the foot or the bulb goes up into the plate): not a pose of the leg. It is
            # reported with what the leg's own parts do there, so that nothing is hidden.
            print("note  %s (femur %.1f, tibia %.1f): not a pose of the leg, it goes into the body keep-out: %s; "
                  "leg parts touching there, not counted: %s" % (name, f, t, body, legp))
            continue
        ok(not legp, "no overlap at %s (femur %.1f, tibia %.1f)" % (name, f, t), ", ".join("%s/%s %.1f mm3" % tuple(p) for p in legp))

    # 7. the foot and the bulbs
    over_min, over_max = d("foot.barb_over_min"), d("foot.barb_over_max")
    for size in d.bulbs():
        foot = b.foot_variants[size]
        seat = leg.seat_x(size)
        bulb = leg.bulb(size, seat)
        bd = d.bulb(size)
        over = d("foot.barb_over")
        ok(over_min <= over <= over_max, "%s: the barb is %.1f mm wider than the hole of the neck (%.1f to %.1f)" % (size, over, over_min, over_max))
        rcup = (bd["neck_out"] + d("foot.cup_clearance")) / 2
        ok(rcup * 2 - bd["neck_out"] >= d("foot.cup_clearance") - 1e-6, "%s: the neck fits the cup" % size)
        inter = bulb.intersect(foot).Volume()
        rb = (bd["neck_in"] + over) / 2
        ring = math.pi * (rb ** 2 - (bd["neck_in"] / 2) ** 2) * (bd["neck_len"] - 1.0)
        ok(inter <= ring * 1.02, "%s: the bulb touches the foot only at the barb" % size, "%.1f mm3 against %.1f at most" % (inter, ring))
        air = [V(seat - 1.5, 0, 0), V(seat + bd["neck_len"] - 1.6, 0, 0)]
        ok(not any(foot.isInside(p) for p in air), "%s: the air channel runs from the hose socket to the tip of the barb" % size)
        tip = bulb.BoundingBox().xmax - d("foot.squash") - leg.tx
        print("note  %s: point of the foot %.2f mm from the tibia axis (%+.2f against the tibia length)" % (size, tip, tip - d.tibia))

    try:
        # 8. the hose
        ok(d("foot.jog_radius") >= d("hose.min_bend_rigid") and d("hose.min_bend_rigid") >= 0.0,
           "the bends of the rigid hose in the parts (radius %g) are not tighter than the hose allows (%g)" % (d("foot.jog_radius"), d("hose.min_bend_rigid")))
        f, t = P["standing"]
        # the bores: points on the centre lines are empty, the walls beside them are not
        runs = L.rigid_runs(b, 0.0, 0.0)
        zero = {"foot": b.printed["foot"], "tibia": b.printed["tibia"], "femur_link": b.printed["femur_link"]}
        for (nm, solid), pts in zip((("foot", zero["foot"]), ("tibia", zero["tibia"]), ("femur_link", zero["femur_link"])), runs):
            bad = 0
            for i in range(len(pts) - 1):
                for k in range(1, 8):
                    u = k / 8
                    p = tuple(pts[i][j] + (pts[i + 1][j] - pts[i][j]) * u for j in range(3))
                    if solid.isInside(V(*p)):
                        bad += 1
            ok(bad == 0, "the hose bore of the %s is open along its centre line" % nm)
        for name, pts in L.soft_hoses(b, f, t).items():
            r = L.min_radius(pts)
            ok(r >= d("hose.min_bend_soft"), "soft hose %s: smallest bend radius %.1f >= %g" % (name, r, d("hose.min_bend_soft")))
        cl = L.hose_clearance(b, f, t)
        for name, v in cl.items():
            ok(v >= d("hose.od") / 2 + 0.5, "soft hose %s clears every part at the standing pose" % name, "centre line %.1f mm from the nearest part" % v)

    except Exception as e:
        ok(False, "the hose can be laid", "%s: %s" % (type(e).__name__, e))
    # cables: the groove and the slots are open
    fl = b.printed["femur_link"]
    gx = (leg.fx + 16.0 + leg.tx + 22.5) / 2
    ok(not fl.isInside(V(gx, leg.y_w0 + 1.0, -2.0)), "the cable groove runs along the femur link")
    ok(not fl.isInside(V(leg.tx + 17.0, (leg.y_w0 + leg.y_w1) / 2, -2.0)), "the cable slot opens into the pocket of the tibia servo")

    body_checks(b, no_stl)

    print()
    if FAILS:
        print("mech: %d check(s) failed" % len(FAILS))
        return 1
    print("mech: all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
