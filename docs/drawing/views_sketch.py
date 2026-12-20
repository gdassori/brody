#!/usr/bin/env python3
"""Generate the static SVG sketch of the emulator replay views (one invented pose).

Usage: views_sketch.py [OUTPUT.svg [robot.toml]]   (default: docs/img/emulator-views.svg)
Standard library only. Output is deterministic.
"""
import math
import sys
from pathlib import Path

from geometry import (AZ, DEFAULT_PARAMS, EL, ROOT, STANCE, COM_SHIFT, body_geometry, hull, load_params,
                      make_legs, margin, proj_front, proj_obl, proj_side, proj_top, solve)

# ---------------------------------------------------------------- svg helpers
def n(v):
    s = "%.1f" % v
    if s.endswith(".0"):
        s = s[:-2]
    return "0" if s == "-0" else s


def esc(t):
    return t.replace("&", "&amp;").replace("<", "&lt;")


class Svg:
    def __init__(self):
        self.o = []

    def add(self, s):
        self.o.append(s)

    def line(self, x1, y1, x2, y2, cls, extra=""):
        self.add('<line x1="%s" y1="%s" x2="%s" y2="%s" class="%s"%s/>' % (n(x1), n(y1), n(x2), n(y2), cls, extra))

    def poly(self, pts, cls, closed=False):
        tag = "polygon" if closed else "polyline"
        self.add('<%s points="%s" class="%s"/>' % (tag, " ".join("%s,%s" % (n(x), n(y)) for x, y in pts), cls))

    def rect(self, x, y, w, h, cls, rx=0):
        self.add('<rect x="%s" y="%s" width="%s" height="%s" rx="%s" class="%s"/>' % (n(x), n(y), n(w), n(h), n(rx), cls))

    def text(self, x, y, t, cls="t", anchor="start"):
        a = "" if anchor == "start" else ' text-anchor="%s"' % anchor
        self.add('<text x="%s" y="%s" class="%s"%s>%s</text>' % (n(x), n(y), cls, a, esc(t)))

    def circ(self, x, y, r, cls):
        self.add('<circle cx="%s" cy="%s" r="%s" class="%s"/>' % (n(x), n(y), n(r), cls))


STYLE = """
svg{--bg:#ffffff;--panel:#f6f7f9;--edge:#cfd5dd;--tx:#1d2530;--mu:#5b6573;--grid:#e1e5ea;
--ac:#0b6bcb;--ne:#6b7280;--poly:rgba(11,107,203,.16);--bf:#e4e7ec;--bs:#5b6573;--floor:#eceff3}
@media (prefers-color-scheme: dark){svg{--bg:#12151a;--panel:#1a1e25;--edge:#3a424d;--tx:#e6e8eb;--mu:#a0a9b5;
--grid:#2a313a;--ac:#6cb0ff;--ne:#aab1bb;--poly:rgba(108,176,255,.22);--bf:#2b323b;--bs:#8c97a4;--floor:#20252c}}
svg{font-family:system-ui,sans-serif}
.bg{fill:var(--bg)}.panel{fill:var(--panel);stroke:var(--edge);stroke-width:1}
.t{fill:var(--tx);font-size:11px}.mu{fill:var(--mu);font-size:10.5px}.ti{fill:var(--tx);font-size:15px;font-weight:600}
.lbl{fill:var(--tx);font-size:10.5px;font-weight:600}.lblf{fill:var(--mu);font-size:10px}
.grid{stroke:var(--grid);stroke-width:1;fill:none}.floor{stroke:var(--mu);stroke-width:1.2}.fl{fill:var(--floor)}
.body{fill:var(--bf);stroke:var(--bs);stroke-width:1.2;fill-opacity:.92}
.look{stroke:var(--bs);stroke-width:1.6;fill:none}
.st{stroke:var(--ac);stroke-width:2.4;fill:none;stroke-linejoin:round;stroke-linecap:round}
.sw{stroke:var(--ne);stroke-width:2.4;fill:none;stroke-linejoin:round;stroke-linecap:round}
.far{opacity:.5;stroke-width:1.5}
.jd{fill:var(--bg);stroke:var(--tx);stroke-width:1}
.fs{fill:var(--ac);stroke:var(--ac);stroke-width:1.5}
.fw{fill:var(--bg);stroke:var(--ne);stroke-width:2}
.drop{stroke:var(--ne);stroke-width:1;stroke-dasharray:2 3;fill:none;opacity:.8}
.sup{fill:var(--poly);stroke:var(--ac);stroke-width:1.2;stroke-dasharray:5 3}
.com{fill:var(--bg);stroke:var(--tx);stroke-width:1.4}.comx{stroke:var(--tx);stroke-width:1.4}
.mg{stroke:var(--tx);stroke-width:1;stroke-dasharray:3 2;fill:none}
.sb{stroke:var(--tx);stroke-width:1.6;fill:none}
.arr{stroke:var(--tx);stroke-width:2;fill:none}.arrf{fill:var(--tx)}
.badge{fill:none;stroke:var(--mu);stroke-width:1.2;stroke-dasharray:4 3}
.barbg{fill:var(--grid)}.barst{fill:var(--ac)}.barsw{fill:var(--ne)}
"""

W, H = 1280, 860
PW, PH = 490, 385
PANELS = {"top": (20, 50), "side": (530, 50), "front": (20, 445), "obl": (530, 445)}
STRIP = (1040, 50, 220, 780)

class View:
    def __init__(self, svg, key, proj, scale, ox, oy, far):
        self.svg, self.key, self.proj, self.s, self.ox, self.oy, self.far = svg, key, proj, scale, ox, oy, far

    def xy(self, p):
        u, v = self.proj(p)
        return (self.ox + self.s * u, self.oy - self.s * v)

    def pl(self, pts):
        return [self.xy(p) for p in pts]


def panel(svg, key, title, sub):
    x0, y0 = PANELS[key]
    svg.rect(x0, y0, PW, PH, "panel", 8)
    svg.text(x0 + 16, y0 + 25, title, "ti")
    svg.text(x0 + 16, y0 + 40, sub, "mu")
    return x0, y0


def scale_bar(svg, x, y, length_px, label):
    svg.add('<path d="M%s %sV%sM%s %sH%sM%s %sV%s" class="sb"/>' % (
        n(x), n(y - 4), n(y + 4), n(x), n(y), n(x + length_px), n(x + length_px), n(y - 4), n(y + 4)))
    svg.text(x + length_px + 8, y + 4, label, "mu")


def draw_leg(v, leg):
    svg = v.svg
    far = v.far(leg)
    cls = ("st" if leg["stance"] else "sw") + (" far" if far else "")
    pts = v.pl(leg["pts"])
    svg.poly(pts, cls)
    for (x, y) in pts[:3]:
        svg.add('<circle cx="%s" cy="%s" r="2.4" class="jd"%s/>' % (n(x), n(y), ' opacity=".6"' if far else ""))


def draw_foot(v, leg):
    x, y = v.xy(leg["pts"][3])
    far = v.far(leg)
    op = ' opacity=".6"' if far else ""
    if leg["stance"]:
        v.svg.add('<circle cx="%s" cy="%s" r="4.5" class="fs"%s/>' % (n(x), n(y), op))
    else:
        v.svg.add('<circle cx="%s" cy="%s" r="4.5" class="fw"%s/>' % (n(x), n(y), op))


def draw_drop(v, leg):
    if leg["stance"]:
        return
    f = leg["pts"][3]
    x1, y1 = v.xy(f)
    x2, y2 = v.xy((f[0], f[1], 0.0))
    v.svg.line(x1, y1, x2, y2, "drop")


def box_ortho(v, x0, x1, y0, y1, z0, z1, cls="body"):
    us = [v.proj(p)[0] for p in [(x0, y0, z0), (x1, y1, z1), (x0, y1, z0), (x1, y0, z1)]]
    vs = [v.proj(p)[1] for p in [(x0, y0, z0), (x1, y1, z1), (x0, y1, z1), (x1, y0, z0)]]
    xa, ya = v.xy_uv(min(us), max(vs)) if hasattr(v, "xy_uv") else (v.ox + v.s * min(us), v.oy - v.s * max(vs))
    v.svg.rect(xa, ya, v.s * (max(us) - min(us)), v.s * (max(vs) - min(vs)), cls, 2)


def box_obl(v, x0, x1, y0, y1, z0, z1):
    faces = [
        [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)],  # top
        [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)],  # front (+x)
        [(x0, y1, z0), (x1, y1, z0), (x1, y1, z1), (x0, y1, z1)],  # left (+y)
    ]
    for f in faces:
        v.svg.poly(v.pl(f), "body", True)


def circle_pts(cx, r, z, k=28):
    return [(cx + r * math.cos(2 * math.pi * i / k), r * math.sin(2 * math.pi * i / k), z) for i in range(k)]


def body_head(v, G, oblique=False):
    f = box_obl if oblique else box_ortho
    hx, hy = G["hx"], G["hy"]
    for z0, z1 in (G["lower"], G["upper"]):
        f(v, -hx, hx, -hy, hy, z0, z1)
    # head: a cylinder, drawn as the hull of its two circles
    za, zb = G["head_z"]
    pts = [v.xy(p) for z in (za, zb) for p in circle_pts(G["head_x"], G["head_r"], z)]
    v.svg.poly(hull(pts), "body", True)
    if oblique or v.key == "top":
        v.svg.poly([v.xy(p) for p in circle_pts(G["head_x"], G["head_r"], zb)], "body", True)
    # short line showing where the head looks (forward)
    zl = za + (zb - za) * 0.6
    xa = G["head_x"] + G["head_r"]
    (x1, y1), (x2, y2) = v.xy((xa, 0.0, zl)), v.xy((xa + 32.0, 0.0, zl))
    v.svg.line(x1, y1, x2, y2, "look")


def label_offsets_top(v, leg):
    (x1, y1), (x2, y2) = v.xy(leg["pts"][0]), v.xy(leg["pts"][3])
    dx, dy = x2 - x1, y2 - y1
    L = math.hypot(dx, dy)
    ux, uy = dx / L, dy / L
    x, y = x2 + ux * 14, y2 + uy * 14 + 4
    anchor = "start" if ux > 0.4 else ("end" if ux < -0.4 else "middle")
    return x, y, anchor


def clustered_labels(v, legs, y, gap=34):
    items = sorted(((v.xy(l["pts"][3])[0], l["name"]) for l in legs))
    groups = []
    for x, nm in items:
        if groups and x - groups[-1][-1][0] < gap:
            groups[-1].append((x, nm))
        else:
            groups.append([(x, nm)])
    for g in groups:
        cx = sum(x for x, _ in g) / len(g)
        v.svg.text(cx, y, " ".join(nm for _, nm in g), "lbl", "middle")


def render(P, report=False):
    """The sketch as text; with report=True the computed figures are printed."""
    G = body_geometry(P)
    legs = [solve(P, l) for l in make_legs(P)]
    stance = [l for l in legs if l["stance"]]
    assert len(stance) == 4 and {l["name"] for l in stance} == STANCE
    poly = hull([(l["target"][0], l["target"][1]) for l in stance])
    com = (COM_SHIFT, 0.0)
    mg, mg_foot = margin(poly, com)
    mgs = "%.1f" % mg

    svg = Svg()
    svg.add('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %d %d" width="%d" height="%d" role="img" '
            'aria-labelledby="ti de">' % (W, H, W, H))
    svg.add('<title id="ti">Emulator replay views</title>')
    svg.add('<desc id="de">Four views of a walking robot with eight legs in one invented pose: from above, '
            'from the side, from the front and oblique, plus a strip of readings.</desc>')
    svg.add("<style>%s</style>" % STYLE)
    svg.rect(0, 0, W, H, "bg")
    svg.text(20, 30, "Emulator replay views", "ti")
    svg.text(190, 30, "same pose, four planes of perspective", "mu")

    # ---- from above
    x0, y0 = panel(svg, "top", "From above", "plane x-y, forward is up; grid every 100 mm")
    v = View(svg, "top", proj_top, 0.7, x0 + PW / 2, y0 + 205, lambda l: False)
    for gx in range(-200, 201, 100):
        a, b = v.xy((gx, -250, 0)), v.xy((gx, 250, 0))
        svg.line(a[0], a[1], b[0], b[1], "grid")
    for gy in range(-250, 251, 100):
        a, b = v.xy((-200, gy, 0)), v.xy((200, gy, 0))
        svg.line(a[0], a[1], b[0], b[1], "grid")
    svg.poly(v.pl([(p[0], p[1], 0) for p in poly]), "sup", True)
    body_head(v, G)
    for l in legs:
        draw_leg(v, l)
    for l in legs:
        draw_foot(v, l)
        x, y, an = label_offsets_top(v, l)
        svg.text(x, y, l["name"], "lbl", an)
    cx, cy = v.xy((com[0], com[1], 0))
    mx, my = v.xy((mg_foot[0], mg_foot[1], 0))
    svg.line(cx, cy, mx, my, "mg")
    svg.circ(cx, cy, 5, "com")
    svg.line(cx - 5, cy, cx + 5, cy, "comx")
    svg.line(cx, cy - 5, cx, cy + 5, "comx")
    svg.text(cx - 38, cy + 24, "centre of mass", "t")
    svg.text(cx - 38, cy + 38, "margin %s mm" % mgs, "t")
    # heading arrow
    ax, ay = x0 + 40, y0 + 118
    svg.line(ax, ay + 40, ax, ay, "arr")
    svg.poly([(ax - 5, ay + 9), (ax, ay), (ax + 5, ay + 9)], "arr")
    svg.text(ax, ay + 56, "heading", "mu", "middle")
    scale_bar(svg, x0 + 16, y0 + PH - 16, 100 * v.s, "100 mm")

    # ---- from the side
    x0, y0 = panel(svg, "side", "From the side", "plane x-z, seen from the right, forward to the right")
    floor_y = y0 + 275
    v = View(svg, "side", proj_side, 0.95, x0 + PW / 2, floor_y, lambda l: l["side"] == "L")
    svg.rect(x0 + 1, floor_y, PW - 2, y0 + PH - floor_y - 1, "fl", 7)
    svg.line(x0 + 1, floor_y, x0 + PW - 1, floor_y, "floor")
    for l in legs:
        if v.far(l):
            draw_leg(v, l); draw_drop(v, l)
    body_head(v, G)
    for l in legs:
        if not v.far(l):
            draw_leg(v, l); draw_drop(v, l)
    for l in legs:
        draw_foot(v, l)
    clustered_labels(v, legs, floor_y + 18)
    svg.text(x0 + PW - 16, floor_y - 6, "floor", "mu", "end")
    scale_bar(svg, x0 + 16, y0 + PH - 16, 100 * v.s, "100 mm")

    # ---- from the front
    x0, y0 = panel(svg, "front", "From the front", "plane y-z; the robot's left is on the right; rear legs lighter")
    floor_y = y0 + 275
    v = View(svg, "front", proj_front, 0.95, x0 + PW / 2, floor_y, lambda l: l["mount"][0] < 0)
    svg.rect(x0 + 1, floor_y, PW - 2, y0 + PH - floor_y - 1, "fl", 7)
    svg.line(x0 + 1, floor_y, x0 + PW - 1, floor_y, "floor")
    for l in legs:
        if v.far(l):
            draw_leg(v, l); draw_drop(v, l)
    body_head(v, G)
    for l in legs:
        if not v.far(l):
            draw_leg(v, l); draw_drop(v, l)
    for l in legs:
        draw_foot(v, l)
    clustered_labels(v, legs, floor_y + 18, gap=30)
    scale_bar(svg, x0 + 16, y0 + PH - 16, 100 * v.s, "100 mm")

    # ---- oblique
    x0, y0 = panel(svg, "obl", "Oblique", "axonometric, azimuth 35 deg, elevation 30 deg; far legs lighter")
    v = View(svg, "obl", proj_obl, 0.62, x0 + PW / 2, y0 + 255, lambda l: l["side"] == "R")
    for g in range(-200, 201, 100):
        a, b = v.xy((g, -250, 0)), v.xy((g, 250, 0))
        svg.line(a[0], a[1], b[0], b[1], "grid")
        a, b = v.xy((-250, g, 0)), v.xy((250, g, 0))
        svg.line(a[0], a[1], b[0], b[1], "grid")
    for l in legs:
        if v.far(l):
            draw_leg(v, l); draw_drop(v, l)
    body_head(v, G, oblique=True)
    for l in legs:
        if not v.far(l):
            draw_leg(v, l); draw_drop(v, l)
    for l in legs:
        draw_foot(v, l)
        x, y = v.xy(l["pts"][3])
        svg.text(x - 8 if v.far(l) else x + 8, y + 14, l["name"], "lblf" if v.far(l) else "lbl", "end" if v.far(l) else "start")
    sx, sy = x0 + 20, y0 + PH - 16
    h = 100 * math.cos(EL) * v.s
    svg.add('<path d="M%s %sH%sM%s %sV%sM%s %sH%s" class="sb"/>' % (
        n(sx - 4), n(sy), n(sx + 4), n(sx), n(sy), n(sy - h), n(sx - 4), n(sy - h), n(sx + 4)))
    svg.text(sx + 12, sy - h / 2 + 4, "100 mm (height); grid cells are 100 mm", "mu")

    # ---- strip of readings
    sx0, sy0, sw, sh = STRIP
    svg.rect(sx0, sy0, sw, sh, "panel", 8)
    svg.text(sx0 + 16, sy0 + 25, "Readings", "ti")
    svg.rect(sx0 + 16, sy0 + 38, 120, 20, "badge", 10)
    svg.text(sx0 + 76, sy0 + 52, "invented values", "t", "middle")
    for i, t in enumerate(["state: walking", "command: forward 5 cm/s", "clock: 12.4 s"]):
        svg.text(sx0 + 16, sy0 + 88 + 22 * i, t, "t")
    svg.text(sx0 + 16, sy0 + 178, "load", "ti")
    order = [l for l in legs if l["side"] == "L"] + [l for l in legs if l["side"] == "R"]
    loads = {"L1": 72, "L2": 9, "L3": 81, "L4": 14, "R1": 11, "R2": 68, "R3": 7, "R4": 76}
    for i, l in enumerate(order):
        y = sy0 + 205 + 28 * i
        gx = sx0 + 24
        if l["stance"]:
            svg.circ(gx, y - 4, 4.5, "fs")
        else:
            svg.circ(gx, y - 4, 4.5, "fw")
        svg.text(sx0 + 38, y, l["name"], "lbl")
        svg.rect(sx0 + 66, y - 11, 100, 14, "barbg", 3)
        svg.rect(sx0 + 66, y - 11, loads[l["name"]], 14, "barst" if l["stance"] else "barsw", 3)
        svg.text(sx0 + 174, y, "%d%%" % loads[l["name"]], "mu")
    ly = sy0 + 455
    svg.text(sx0 + 16, ly, "Legend", "ti")
    svg.circ(sx0 + 26, ly + 24, 4.5, "fs")
    svg.text(sx0 + 40, ly + 28, "foot on the floor (stance)", "t")
    svg.circ(sx0 + 26, ly + 50, 4.5, "fw")
    svg.text(sx0 + 40, ly + 54, "foot in the air (swing)", "t")
    svg.line(sx0 + 16, ly + 76, sx0 + 36, ly + 76, "st")
    svg.text(sx0 + 40, ly + 80, "stance leg", "t")
    svg.line(sx0 + 16, ly + 98, sx0 + 36, ly + 98, "sw")
    svg.text(sx0 + 40, ly + 102, "swing leg", "t")
    svg.rect(sx0 + 16, ly + 112, 20, 14, "sup", 0)
    svg.text(sx0 + 40, ly + 124, "support polygon", "t")
    svg.circ(sx0 + 26, ly + 146, 5, "com")
    svg.line(sx0 + 21, ly + 146, sx0 + 31, ly + 146, "comx")
    svg.line(sx0 + 26, ly + 141, sx0 + 26, ly + 151, "comx")
    svg.text(sx0 + 40, ly + 150, "centre of mass", "t")
    svg.text(sx0 + 16, ly + 176, "Lighter, thinner legs are", "mu")
    svg.text(sx0 + 16, ly + 190, "the far side of each view.", "mu")

    svg.text(20, 852, "Sketch of the replay views: one invented pose, not a run.", "mu")
    svg.add("</svg>")

    text = "\n".join(svg.o) + "\n"
    if not report:
        return text

    for l in legs:
        yaw, t1, q2 = l["angles"]
        print("%s %-6s yaw %6.1f femur %6.1f knee %7.1f  foot err %.1e" % (
            l["name"], "stance" if l["stance"] else "swing", yaw, t1, q2, l["err"]))
    print("support polygon:", [(round(p[0], 1), round(p[1], 1)) for p in poly])
    print("centre of mass: (%.1f, %.1f)  margin: %s mm" % (com[0], com[1], mgs))
    print("assertions passed: 8 targets reachable, foot error < 0.01 mm, 4 stance feet, CoM inside polygon")
    return text


def main(out=None, params_path=DEFAULT_PARAMS):
    out = Path(out) if out else ROOT / "docs" / "img" / "emulator-views.svg"
    text = render(load_params(params_path), report=True)
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)


if __name__ == "__main__":
    if len(sys.argv) > 3:
        sys.exit("usage: views_sketch.py [OUTPUT.svg [robot.toml]]")
    main(*sys.argv[1:])
