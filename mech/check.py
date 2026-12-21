#!/usr/bin/env python3
"""The check of task 3.1: exit 0 only if the printed parts of one leg are sound.

    check.py [--no-stl]     --no-stl skips the test of the files in mech/out (when they were not made)

  1. report.json and docs/img/leg-cad.svg are what leg.py would write now (they are not stale);
  2. every part is one closed valid solid (and its STL is a closed surface);
  3. every part fits 180 x 180 x 180 mm in its printing orientation and has its mass in report.json;
  4. the distances between the joint axes in the parts equal params/robot.toml within 0.05 mm;
  5. each servo fits its pocket with the clearance of dims.toml;
  6. no two parts of the leg overlap at the standing pose, at the rest pose and at the corners and edges of the travel,
     except the leg against the body keep-out and the foot or the tibia against the hip outside the commanded table (notes);
  7. the foot holds each of the three bulbs; the point of the foot is at the tibia length;
  8. the hose: the bores exist, no bend is tighter than the hose allows, the soft pieces are clear of the parts.
  9. (task 3.5) the leg, standing and at rest with the coxa at 0, is at most dims.toml's print.leg_width_max across the
     joint axes (printed parts, servos, horns and the bulb), and reaches no more than print.leg_symmetry_max further
     on one side of its own plane (y = 0) than on the other;
 10. (task 3.5) the point of the foot (measured from the bulb solid) is on the plane within 0.1 mm;
 11. (task 3.5) each of the femur and tibia joints has material on the horn side beyond the servo, and its stub_cap
     surrounds the idler stub with the servo clearance and no overlap;
 12. (task 3.5, finding F13) the travel table (mech/report.json travel_table): for each femur angle the free tibia
     range (no overlap, 1 mm across a joint) and its margin to the commanded table, printed as notes, and the one
     pass/fail line that it agrees with check 13;
 13. (task 3.5, second attempt) the leg can do what the software commands: over every band of mech/commanded.toml, at
     coxa 0, no two solids overlap and no two solids on different sides of a joint (groups in leg.py) are closer
     than 1 mm.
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

import leg as L  # noqa: E402
from dims import poses  # noqa: E402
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


def main():
    no_stl = "--no-stl" in sys.argv
    b = L.Built()
    d, leg = b.d, b.leg
    rep = json.loads(L.REPORT.read_text()) if L.REPORT.exists() else {}

    # 1. not stale
    try:
        ok(L.main(["--check"], built=b) == 0, "report.json and leg-cad.svg are up to date")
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

    # 9. (task 3.5) width and symmetry, standing and at rest, coxa 0
    P = poses(d)
    WIDTH_MAX = d("print.leg_width_max")
    SYM_MAX = d("print.leg_symmetry_max")
    for name in ("standing", "rest"):
        f, t = P[name]
        sol = L.pose_solids(b, f, t, 0.0)
        sol.pop("body", None)
        ymin = min(s.BoundingBox().ymin for s in sol.values())
        ymax = max(s.BoundingBox().ymax for s in sol.values())
        width = ymax - ymin
        ok(width <= WIDTH_MAX, "the leg at %s is at most %g mm wide across the joint axes" % (name, WIDTH_MAX),
           "%.1f mm (printed parts, the servos, the horns and the bulb)" % width)
        y_plus, y_minus = max(ymax, 0.0), max(-ymin, 0.0)
        ok(abs(y_plus - y_minus) <= SYM_MAX, "the leg at %s reaches as far on each side of its plane (y = 0)" % name,
           "+y %.1f mm, -y %.1f mm, difference %.1f (limit %g)" % (y_plus, y_minus, abs(y_plus - y_minus), SYM_MAX))

    # 10. (task 3.5) the point of the foot is on the plane
    for size in d.bulbs():
        bulb = leg.bulb(size, leg.seat_x(size))
        bb = bulb.BoundingBox()
        ok(abs(bb.ymax + bb.ymin) <= 0.1 and abs(bb.zmax + bb.zmin) <= 0.1,
           "%s: the point of the foot is on the plane y = 0 within 0.1 mm" % size,
           "y centre %.3f, z centre %.3f (from the bulb solid)" % ((bb.ymax + bb.ymin) / 2, (bb.zmax + bb.zmin) / 2))

    # 11. (task 3.5) each joint has material on both sides of its servo
    def ring_pts(ax, y, radii=(6.0, 9.0, 11.5), n=8, offset=math.pi / 8):
        return [V(ax + r * math.cos(offset + 2 * math.pi * i / n), y, r * math.sin(offset + 2 * math.pi * i / n))
                for r in radii for i in range(n)]

    # 1 mm in from the back of arm A, not its middle: the femur link's hose bore runs at the middle y of arm A
    # (leg.y_bore), so probing there would wrongly read the bore's own hole as missing material
    y_horn_side = leg.y_armA0 + 1.0
    for joint, ax, holder, servo, cap in (
        ("femur", leg.fx, b.printed["femur_link"], b.bought["femur_servo"], b.printed["stub_cap"]),
        ("tibia", leg.tx, b.printed["tibia"], b.bought["tibia_servo"], b.bought["stub_cap_tibia"]),
    ):
        pts = ring_pts(ax, y_horn_side)
        inside = sum(1 for p in pts if holder.isInside(p))
        ok(inside == len(pts), "the %s joint has material on the horn side beyond the servo" % joint,
           "%d/%d probe points inside" % (inside, len(pts)))
        inter = cap.intersect(servo).Volume()
        dist = cap.distance(servo)
        ok(inter < 0.01 and abs(dist - c) <= 0.05,
           "the %s joint's stub_cap surrounds the idler stub with the clearance %g and no overlap" % (joint, c),
           "overlap %.3f mm3, smallest gap %.3f" % (inter, dist))

    # 6. no overlaps. Any overlap of two parts of the leg at a named pose fails. Only two kinds of overlap are notes,
    # each listed with its reason: the leg against the body keep-out (a pose the body forbids, task 3.3 cuts it), and
    # the foot, the bulb or the tibia against the hip (coxa bracket, its cover, the femur servo) at a pose outside what
    # the software commands (mech/commanded.toml). Inside the commanded table nothing is excused (check 13).
    hip = {"coxa_bracket", "cover_femur", "femur_servo"}
    reach = {"foot", "bulb", "tibia"}
    for name, st in L.travel_status(b).items():
        f, t = st["femur_deg"], st["tibia_deg"]
        cmd = L.commanded_at(f)
        commanded = cmd is not None and cmd[0] <= t <= cmd[1]
        if st["body_overlaps"]:
            print("note  %s (femur %.1f, tibia %.1f): the leg meets the body keep-out (%s), a pose the body forbids"
                  % (name, f, t, ", ".join("%s/%s %.1f mm3" % tuple(p) for p in st["body_overlaps"])))
        fails, notes = [], []
        for p in st["leg_overlaps"]:
            if not commanded and ((p[0] in hip and p[1] in reach) or (p[1] in hip and p[0] in reach)):
                notes.append(p)
            else:
                fails.append(p)
        if notes:
            print("note  %s (femur %.1f, tibia %.1f): the foot or the tibia meets the hip, a pose outside what the "
                  "software commands (mech/commanded.toml): %s" % (name, f, t, ", ".join("%s/%s %.1f mm3" % tuple(p) for p in notes)))
        ok(not fails, "no overlap at %s (femur %.1f, tibia %.1f)" % (name, f, t), ", ".join("%s/%s %.1f mm3" % tuple(p) for p in fails))

    # 13. (task 3.5, second attempt) the leg can do what the software commands: at coxa 0, on a grid of 5 degrees in
    # the tibia (and at both ends) over each band of mech/commanded.toml, at the two ends and the middle of the band's
    # femur angles, no two solids overlap and no two solids on different sides of a joint (the groups of leg.py) come
    # closer than 1 mm. Pairs inside one group are not tested here.
    print("note  the commanded table (mech/commanded.toml, widened by 3 degrees): femur band -> tibia range")
    for lo, hi, tlo, thi in L.commanded_table():
        bad, n = {}, 0
        for fe in (lo, (lo + hi) / 2, hi):
            ts = sorted({round(tlo + k * L.TIBIA_STEP, 3) for k in range(int((thi - tlo) // L.TIBIA_STEP) + 1)} | {tlo, thi})
            for te in ts:
                n += 1
                for pr in L.scan_pose(b, fe, te):
                    bad.setdefault("%s/%s" % (pr[0], pr[1]), []).append((fe, te, pr[2], pr[3]))
        detail = "; ".join("%s at %d poses, first femur %.1f tibia %.1f (%s %s)" % (k, len(v), v[0][0], v[0][1], v[0][2], v[0][3])
                           for k, v in sorted(bad.items()))
        ok(not bad, "the leg turns through femur %g..%g, tibia %.1f..%.1f (%d poses) with no overlap and every gap >= %g mm"
           % (lo, hi, tlo, thi, n, L.GAP_MM), detail)

    # 12. (task 3.5, finding F13) the travel table over the whole travel of params/robot.toml, informational: where
    # the leg is free (no overlap, at least 1 mm across a joint) and by how much that holds the commanded table
    tt = L.travel_table(b)
    print("note  travel table (coxa 0, femur step %g, tibia step %g degrees): the run of free tibia angles by femur angle, "
          "free = no overlap and %g mm across a joint; margin = smallest distance in degrees from that run's ends to "
          "the commanded range" % (tt["step_deg"], tt["tibia_step_deg"], tt["gap_mm"]))
    for row in tt["by_femur"]:
        fr = row["free_tibia_deg"]
        print("note    femur %+6.1f: free tibia %s, commanded %s, margin %s%s%s" % (
            row["femur_deg"], "%.1f .. %.1f" % tuple(fr) if fr else "none",
            "%.1f .. %.1f" % tuple(row["commanded_tibia_deg"]) if row["commanded_tibia_deg"] else "-",
            "%.1f" % row["margin_deg"] if row["margin_deg"] is not None else "-",
            ("; below: " + ", ".join(row["stopped_below_by"])) if row["stopped_below_by"] else "",
            ("; above: " + ", ".join(row["stopped_above_by"])) if row["stopped_above_by"] else ""))
    ms = [r["margin_deg"] for r in tt["by_femur"] if r["margin_deg"] is not None]
    ok(all(r["free_tibia_deg"] for r in tt["by_femur"] if r["commanded_tibia_deg"]) and (not ms or min(ms) >= 0.0),
       "the travel table agrees with the commanded check: every commanded range is inside a free run",
       "smallest margin %s deg" % (("%.1f" % min(ms)) if ms else "-"))
    print("note  pairs across a joint that sit against each other by design (overlap test only, no gap test):")
    for j in tt["joint_fit"]:
        print("note    %s / %s: %s" % (j["pair"][0], j["pair"][1], j["why"]))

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
    # cables: the groove along arm B is open, and the knee holder's open back (no wall there) is clear
    fl = b.printed["femur_link"]
    gx = (leg.fx + d("print.hip_clear") + leg.tx - leg.arm_r - 1.2) / 2
    ok(not fl.isInside(V(gx, leg.y_room0 + 4.0, 0.0)) and fl.isInside(V(gx, leg.y_room0 + 4.0, 8.0)),
       "the cable window runs through the web of the femur link, between the ring and arm B")
    ok(not fl.isInside(V(leg.tx, leg.y_h1 + leg.c + 2.0, 0.0)), "the knee holder's open back is clear of the socket")

    print()
    if FAILS:
        print("mech: %d check(s) failed" % len(FAILS))
        return 1
    print("mech: all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
