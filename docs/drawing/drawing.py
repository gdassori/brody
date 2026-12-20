"""The drawings of the page, as SVG fragments (standard library only).

general_arrangement(P)  three orthographic views of the robot standing, with dimensions
leg_detail(P, servo)    one leg in its own vertical plane, with the rest posture and the joint travel
power_data()            block diagram of power and data
Each returns (width, height, body) where body is the inside of an <svg> element.
"""
import math

from geometry import (body_geometry, component_boxes, leg_joints, make_legs, planar_ik, proj_front, proj_plan,
                      proj_side, servo_number, solve)

KINDS = ("coxa", "femur", "tibia")


# ------------------------------------------------------------------ helpers
def n(v):
    s = "%.1f" % v
    if s.endswith(".0"):
        s = s[:-2]
    return "0" if s == "-0" else s


def mm(v):
    """A length in mm for a dimension text: whole numbers without a decimal."""
    return n(v) if abs(v - round(v)) > 0.05 else str(int(round(v)))


def esc(t):
    return t.replace("&", "&amp;").replace("<", "&lt;")


PALETTE = {
    "light": dict(bg="#ffffff", ink="#1c2530", mu="#657080", faint="#d9dee5", panel="#f5f7f9",
                  dim="#1f5fbf", coxa="#c2410c", femur="#0f766e", tibia="#6d28d9", bodyf="#eef1f4",
                  compf="#e3e9f0", hl="#fff3bf", line="#d3d9e0"),
    "dark": dict(bg="#11151a", ink="#e6e9ed", mu="#9aa5b2", faint="#2a323c", panel="#181d24",
                 dim="#7fb2ff", coxa="#fb923c", femur="#2dd4bf", tibia="#b4a0ff", bodyf="#1b2129",
                 compf="#27303b", hl="#4a3f12", line="#323b46"),
}


def palette_css(light_sel, dark_sel, dark_extra=None):
    """Custom properties for the two themes. dark_extra: another selector that forces the dark one."""
    def block(p):
        return ";".join("--%s:%s" % (k, v) for k, v in sorted(p.items()))
    css = "%s{%s}\n@media (prefers-color-scheme: dark){%s{%s}}\n" % (
        light_sel, block(PALETTE["light"]), dark_sel, block(PALETTE["dark"]))
    if dark_extra:
        css += "%s{%s}\n" % (dark_extra, block(PALETTE["dark"]))
    return css


DRAWING_CSS = """
.d-bg{fill:var(--bg)}
.d-ink{fill:none;stroke:var(--ink);stroke-width:1.1}
.d-fine{fill:none;stroke:var(--mu);stroke-width:.7}
.d-bodyf{fill:var(--bodyf);stroke:var(--mu);stroke-width:.8;stroke-dasharray:2 2.5}
.d-plate{fill:var(--ink);stroke:var(--ink);stroke-width:.6}
.d-cl{fill:none;stroke:var(--mu);stroke-width:.7;stroke-dasharray:14 3 2 3}
.d-floor{stroke:var(--ink);stroke-width:1.7}
.d-hatch{stroke:var(--mu);stroke-width:.8}
.d-dim{fill:none;stroke:var(--dim);stroke-width:.8}
.d-dimf{fill:var(--dim)}
.d-dt{fill:var(--dim);font-size:12.5px;font-variant-numeric:tabular-nums;paint-order:stroke;stroke:var(--bg);stroke-width:4px;stroke-linejoin:round;text-anchor:middle}
.d-tx{fill:var(--ink);font-size:12.5px;font-variant-numeric:tabular-nums}
.d-tm{fill:var(--mu);font-size:12px;font-variant-numeric:tabular-nums}
.d-tb{fill:var(--ink);font-size:13.5px;font-weight:600}
.d-th{fill:var(--ink);font-size:17px;font-weight:600}
.d-tn{font-size:10.5px;font-weight:600;font-variant-numeric:tabular-nums;paint-order:stroke;stroke:var(--bg);stroke-width:3px;stroke-linejoin:round;text-anchor:middle}
.d-tn.kc{fill:var(--coxa)}.d-tn.kf{fill:var(--femur)}.d-tn.kt{fill:var(--tibia)}
.d-leg{fill:none;stroke:var(--ink);stroke-width:2.2;stroke-linecap:round;stroke-linejoin:round}
.d-legB{stroke-dasharray:7 3.5}
.d-hit{fill:none;stroke:transparent;stroke-width:11;pointer-events:stroke}
.far .d-leg,.d-leg.far{stroke-opacity:.42}
.d-foot{fill:var(--ink)}
.far .d-foot{fill-opacity:.42}
.d-comp{fill:var(--compf);stroke:var(--ink);stroke-width:1}
.d-ph{stroke-dasharray:3 2.5}
.d-bal{fill:var(--bg);stroke:var(--ink);stroke-width:1.2}
.d-lead{fill:none;stroke:var(--ink);stroke-width:.8}
.d-dot{fill:var(--ink)}
.d-tag{fill:var(--bg);stroke:var(--ink);stroke-width:.9}
.d-sector{fill:var(--coxa);fill-opacity:.12;stroke:var(--coxa);stroke-width:.9;stroke-dasharray:4 3}
.d-arc{fill:none;stroke-width:1.5}
.d-arc.kf{stroke:var(--femur)}.d-arc.kt{stroke:var(--tibia)}.d-arc.kc{stroke:var(--coxa)}
.d-ghost{fill:none;stroke:var(--mu);stroke-width:1.6;stroke-dasharray:6 4;stroke-linecap:round;stroke-linejoin:round}
.d-servo{fill:none;stroke:var(--mu);stroke-width:.9}
.mk{fill:var(--bg);stroke-width:1.8}
.mk.kc,.mkd.kc{stroke:var(--coxa)}.mk.kf,.mkd.kf{stroke:var(--femur)}.mk.kt,.mkd.kt{stroke:var(--tibia)}
.mkd{stroke-width:0}.mkd.kc{fill:var(--coxa)}
.far .mk{stroke-opacity:.5}.far .mkd{fill-opacity:.5}
.halo{fill:none;stroke:var(--dim);stroke-width:2;opacity:0}
.d-node{fill:var(--panel);stroke:var(--ink);stroke-width:1.2}
.d-node.ctl{stroke-dasharray:5 3}
.d-w12{fill:none;stroke:var(--ink);stroke-width:2.6}
.d-w5{fill:none;stroke:var(--ink);stroke-width:1.3}
.d-wd{fill:none;stroke:var(--dim);stroke-width:2;stroke-dasharray:1.5 3.5;stroke-linecap:round}
.d-ww{fill:none;stroke:var(--mu);stroke-width:1.4;stroke-dasharray:7 4}
.d-wc{fill:none;stroke:var(--ink);stroke-width:1.2;stroke-dasharray:9 3 2 3}
.d-ah{fill:var(--ink)}.d-ahd{fill:var(--dim)}.d-ahm{fill:var(--mu)}
"""


class Out:
    def __init__(self):
        self.o = []

    def add(self, s):
        self.o.append(s)

    def text(self):
        return "\n".join(self.o)


def refattr(refs, tab=False):
    if not refs:
        return ""
    return ' data-ref="%s"%s' % (refs, ' data-tab=""' if tab else "")


def line(o, a, b, cls, extra=""):
    o.add('<line x1="%s" y1="%s" x2="%s" y2="%s" class="%s"%s/>' % (n(a[0]), n(a[1]), n(b[0]), n(b[1]), cls, extra))


def poly(o, pts, cls, closed=False, extra=""):
    o.add('<%s points="%s" class="%s"%s/>' % ("polygon" if closed else "polyline",
                                             " ".join("%s,%s" % (n(x), n(y)) for x, y in pts), cls, extra))


def rect(o, x, y, w, h, cls, rx=0, extra=""):
    o.add('<rect x="%s" y="%s" width="%s" height="%s"%s class="%s"%s/>' % (
        n(x), n(y), n(w), n(h), (' rx="%s"' % n(rx)) if rx else "", cls, extra))


def circle(o, x, y, r, cls, extra=""):
    o.add('<circle cx="%s" cy="%s" r="%s" class="%s"%s/>' % (n(x), n(y), n(r), cls, extra))


def text(o, x, y, t, cls="d-tx", anchor=None, extra=""):
    a = ' text-anchor="%s"' % anchor if anchor else ""
    o.add('<text x="%s" y="%s" class="%s"%s%s>%s</text>' % (n(x), n(y), cls, a, extra, esc(t)))


class View:
    def __init__(self, proj, scale, ox, oy):
        self.proj, self.s, self.ox, self.oy = proj, scale, ox, oy

    def xy(self, p):
        u, v = self.proj(p)
        return (self.ox + self.s * u, self.oy - self.s * v)

    def dist(self, a, b):
        ua, va = self.proj(a)
        ub, vb = self.proj(b)
        return math.hypot(ua - ub, va - vb)


def marker(o, kind, x, y, refs="", far=False, tab=False, r=1.0):
    k = {"coxa": "kc", "femur": "kf", "tibia": "kt"}[kind]
    o.add('<g class="jt%s"%s>' % (" far" if far else "", refattr(refs, tab)))
    o.add('<circle cx="%s" cy="%s" r="%s" class="halo"/>' % (n(x), n(y), n(11 * r)))
    if kind == "coxa":
        circle(o, x, y, 5.6 * r, "mk " + k)
        circle(o, x, y, 1.9 * r, "mkd " + k)
    elif kind == "femur":
        rect(o, x - 4.6 * r, y - 4.6 * r, 9.2 * r, 9.2 * r, "mk " + k)
    else:
        d = 6.4 * r
        poly(o, [(x, y - d), (x + d, y), (x, y + d), (x - d, y)], "mk " + k, True)
    o.add("</g>")


def dim(o, view, a_mm, b_mm, d, expect=None, name=None, ref=None, over=4.0, gap=2.5, tdy=0.0, flip=False):
    """Dimension line between two points of the model (mm), drawn at d pixels to the side.
    The number is the distance measured on the drawn points; with `expect` it must equal the parameter value."""
    val = view.dist(a_mm, b_mm)
    if expect is not None:
        assert abs(val - expect) < 0.05, "drawn dimension %s differs from the parameters: %g vs %g" % (name, val, expect)
    pa, pb = view.xy(a_mm), view.xy(b_mm)
    L = math.hypot(pb[0] - pa[0], pb[1] - pa[1])
    ux, uy = (pb[0] - pa[0]) / L, (pb[1] - pa[1]) / L
    nx, ny = -uy, ux
    sg = 1 if d >= 0 else -1
    A = (pa[0] + nx * d, pa[1] + ny * d)
    B = (pb[0] + nx * d, pb[1] + ny * d)
    o.add("<g%s>" % (refattr(ref) if ref else ""))
    for p, q in ((pa, A), (pb, B)):
        line(o, (p[0] + nx * sg * gap, p[1] + ny * sg * gap), (q[0] + nx * sg * over, q[1] + ny * sg * over), "d-dim")
    line(o, A, B, "d-dim")
    w = 2.4
    la = 7.0
    for tip, s in ((A, 1), (B, -1)):
        base = (tip[0] + s * ux * la, tip[1] + s * uy * la)
        poly(o, [tip, (base[0] + nx * w, base[1] + ny * w), (base[0] - nx * w, base[1] - ny * w)], "d-dimf", True)
    mx, my = (A[0] + B[0]) / 2, (A[1] + B[1]) / 2
    ang = math.degrees(math.atan2(uy, ux))
    if ang > 90 or ang <= -90:
        ang += 180
    if flip:
        ang += 180
    t = mm(val)
    o.add('<text transform="translate(%s %s) rotate(%s)" dy="%s" class="d-dt">%s</text>' % (
        n(mx), n(my), n(ang), n(3.8 + tdy), esc(t)))
    o.add("</g>")
    return val


def balloon(o, num, centre, target, refs, tab=False, r=9.5):
    cx, cy = centre
    dx, dy = target[0] - cx, target[1] - cy
    L = math.hypot(dx, dy)
    o.add("<g%s>" % refattr(refs, tab))
    line(o, (cx + dx / L * r, cy + dy / L * r), target, "d-lead")
    circle(o, target[0], target[1], 1.8, "d-dot")
    circle(o, cx, cy, r, "d-bal")
    text(o, cx, cy + 3.8, str(num), "d-tb", "middle")
    o.add("</g>")


def centre_line(o, a, b):
    line(o, a, b, "d-cl")


def floor_line(o, x0, x1, y, depth=9):
    line(o, (x0, y), (x1, y), "d-floor")
    d = "".join("M%s %sl%s %s" % (n(x), n(y), n(-depth * 0.7), n(depth * 0.7)) for x in range(int(x0) + 10, int(x1) + 1, 10))
    o.add('<path d="%s" class="d-hatch"/>' % d)


def sector(o, view, centre_mm, yaw_deg, half_deg, radius_mm, refs):
    """Wedge in plan (angles measured from +x towards +y, as in the plan view)."""
    cx, cy = view.xy(centre_mm)
    pts = [(cx, cy)]
    k = 24
    for i in range(k + 1):
        a = math.radians(yaw_deg - half_deg + 2 * half_deg * i / k)
        pts.append(view.xy((centre_mm[0] + radius_mm * math.cos(a), centre_mm[1] + radius_mm * math.sin(a), 0)))
    o.add("<g%s>" % refattr(refs))
    poly(o, pts, "d-sector", True)
    o.add("</g>")


# ------------------------------------------------------------------ general arrangement
W, H = 1280, 1090
SC = 1.2
FLOOR = 925.0


def standing_legs(P):
    names = {q["name"] for q in P["legs"]}
    legs = [solve(P, l) for l in make_legs(P, stance=names)]
    info = {q["name"]: q for q in P["legs"]}
    for l in legs:
        q = info[l["name"]]
        l["bus"] = q["bus"]
        l["number"] = q["number"]
        l["angle"] = q["angle"]
    return legs


def refs_leg(l):
    return "%s bus%s" % (l["name"], l["bus"])


def refs_joint(P, l, kind):
    return "j%d %s bus%s %s" % (servo_number(P, l["name"], kind), l["name"], l["bus"], kind)


def draw_leg(o, view, l, far=False, tab=False):
    pts = [view.xy(p) for p in l["pts"]]
    cls = "d-leg" + (" d-legB" if l["bus"] == "B" else "") + (" far" if far else "")
    o.add("<g%s>" % refattr(refs_leg(l), tab))
    poly(o, pts, "d-hit")
    poly(o, pts, cls)
    fx, fy = pts[3]
    circle(o, fx, fy, 3.2, "d-foot" + (" far" if far else ""))
    o.add("</g>")


def draw_joints(o, P, view, l, far=False, tab=False, numbers=False):
    pts = [view.xy(p) for p in l["pts"]]
    for kind, p in zip(KINDS, pts[:3]):
        marker(o, kind, p[0], p[1], refs_joint(P, l, kind), far, tab)
    if numbers:
        (x1, y1), (x2, y2) = pts[0], pts[3]
        L = math.hypot(x2 - x1, y2 - y1)
        ux, uy = (x2 - x1) / L, (y2 - y1) / L
        px, py = (-uy, ux) if -uy < 0 else (uy, -ux)
        for kind, p in zip(KINDS, pts[:3]):
            k = {"coxa": "kc", "femur": "kf", "tibia": "kt"}[kind]
            text(o, p[0] + px * 13, p[1] + py * 13 + 3.2, str(servo_number(P, l["name"], kind)), "d-tn " + k)


def draw_components(o, view, boxes, kind):
    order = sorted(boxes, key=lambda b: (b["level"] != "between", b["key"] != "head"))
    for b in order:
        cls = "d-comp" + (" d-ph" if b["placeholder"] else "")
        ref = ' data-ref="%s"' % b["key"]
        if kind == "plan":
            (x0, x1), (y0, y1) = b["x"], b["y"]
            if b["shape"] == "cylinder":
                cx, cy = view.xy(((x0 + x1) / 2, (y0 + y1) / 2, 0))
                circle(o, cx, cy, (x1 - x0) / 2 * view.s, cls, ref)
                continue
            ax, ay = view.xy((x0, y1, 0))
            rect(o, ax, ay, (x1 - x0) * view.s, (y1 - y0) * view.s, cls, 0, ref)
        else:
            h = b["x"] if kind == "side" else b["y"]
            (z0, z1) = b["z"]
            ax, ay = view.xy((h[0], 0, z1)) if kind == "side" else view.xy((0, h[0], z1))
            rect(o, ax, ay, (h[1] - h[0]) * view.s, (z1 - z0) * view.s, cls, 0, ref)


def general_arrangement(P):
    G = body_geometry(P)
    legs = standing_legs(P)
    boxes = component_boxes(P)
    key_index = {b["key"]: i + 1 for i, b in enumerate(boxes)}
    L = P["leg"]
    hx, hy = G["hx"], G["hy"]
    plan = View(proj_plan, SC, 330.0, 330.0)
    side = View(proj_side, SC, 330.0, FLOOR)
    front = View(proj_front, SC, 940.0, FLOOR)
    o = Out()
    o.add('<rect x="0" y="0" width="%d" height="%d" class="d-bg"/>' % (W, H))

    feet = [l["pts"][3] for l in legs]
    span_x = (min(f[0] for f in feet), max(f[0] for f in feet))
    span_y = (min(f[1] for f in feet), max(f[1] for f in feet))
    z_low, z_low_top = G["lower"]
    z_up, z_up_top = G["upper"]
    z_all = G["head_z"][1]
    assert abs(z_all - (P["body"]["underside_standing"] + 2 * P["body"]["plate_thickness"]
                        + P["body"]["plate_gap"] + P["head"]["height"])) < 1e-9

    # titles of the views
    text(o, 20, 34, "General arrangement", "d-th")
    text(o, 20, 52, "Standing pose, all eight feet on the floor, each 135 mm from its coxa axis. Plan: from above, forward to the right. Side: seen from the right. Front: seen from the front.", "d-tm")
    text(o, 20, 84, "PLAN", "d-tb")
    text(o, 20, 646, "SIDE", "d-tb")
    text(o, 640, 646, "FRONT", "d-tb")

    # ---- plan -------------------------------------------------------------
    sx0, sx1 = plan.xy((span_x[0] - 22, 0, 0))[0], plan.xy((span_x[1] + 22, 0, 0))[0]
    centre_line(o, (sx0, plan.oy), (sx1, plan.oy))
    centre_line(o, (plan.ox, plan.xy((0, span_y[1] + 14, 0))[1]), (plan.ox, plan.xy((0, span_y[0] - 14, 0))[1]))
    for name in ("L1", "R4"):
        l = [q for q in legs if q["name"] == name][0]
        yaw = math.degrees(math.atan2(l["target"][1] - l["mount"][1], l["target"][0] - l["mount"][0]))
        lim = P["limits"]["coxa"]
        assert lim[0] == -lim[1]
        sector(o, plan, l["mount"], yaw, lim[1], L["foot_reach"], "coxa " + name)
    bx, by = plan.xy((-hx, hy, 0))
    rect(o, bx, by, 2 * hx * SC, 2 * hy * SC, "d-ink")
    draw_components(o, plan, boxes, "plan")
    for l in legs:
        mx, my = plan.xy(l["mount"])
        line(o, (mx - 11, my), (mx + 11, my), "d-cl")
        line(o, (mx, my - 11), (mx, my + 11), "d-cl")
    for l in legs:
        draw_leg(o, plan, l, tab=True)
    for l in legs:
        draw_joints(o, P, plan, l, tab=True, numbers=True)
    # leg labels with the bus tag
    for l in legs:
        (x1, y1), (x2, y2) = plan.xy(l["pts"][0]), plan.xy(l["pts"][3])
        Ld = math.hypot(x2 - x1, y2 - y1)
        ux, uy = (x2 - x1) / Ld, (y2 - y1) / Ld
        lx, ly = x2 + ux * 17, y2 + uy * 17 + 4
        if ux > 0.3:
            tx, anc, gx = lx - 2, "start", lx + 17
        elif ux < -0.3:
            tx, anc, gx = lx + 2, "end", lx - 17 - 14
        else:
            tx, anc, gx = lx - 8, "middle", lx + 6
        o.add("<g%s>" % refattr(refs_leg(l), True))
        text(o, tx, ly, l["name"], "d-tb", anc)
        o.add("</g>")
        o.add("<g%s>" % refattr("bus" + l["bus"], True))
        rect(o, gx, ly - 10.5, 14, 14, "d-tag", 2.5)
        text(o, gx + 7, ly + 0.8, l["bus"], "d-tx", "middle", ' style="font-weight:600"')
        o.add("</g>")
    # sector label
    l = [q for q in legs if q["name"] == "L1"][0]
    yaw = math.degrees(math.atan2(l["target"][1] - l["mount"][1], l["target"][0] - l["mount"][0]))
    lim = P["limits"]["coxa"][1]
    tx, ty = plan.xy((l["mount"][0] + 102 * math.cos(math.radians(yaw + lim - 6)),
                      l["mount"][1] + 102 * math.sin(math.radians(yaw + lim - 6)), 0))
    text(o, tx, ty, "coxa travel", "d-tm", "middle", ' style="font-style:italic"')
    text(o, tx, ty + 12, "-%d to +%d deg" % (lim, lim), "d-tm", "middle", ' style="font-style:italic"')

    # plan dimensions
    sp_x, sp_y = span_x[1] - span_x[0], span_y[1] - span_y[0]
    xr = min(f[0] for f in feet if abs(f[1] - span_y[1]) < 1e-6)  # a pair of feet at the largest width
    xf = plan.xy((-hx, 0, 0))[0]
    dim(o, plan, (-hx, hy, 0), (-hx, -hy, 0), xf - 104, P["body"]["width"], "body width")
    dim(o, plan, (xr, span_y[1], 0), (xr, span_y[0], 0), plan.xy((xr, 0, 0))[0] - 74, sp_y, "span of the feet, width")
    yf = min(f[1] for f in feet if abs(f[0] - span_x[0]) < 1e-6)  # the feet at the largest length
    dim(o, plan, (-hx, -hy, 0), (hx, -hy, 0), 600.0 - plan.xy((0, -hy, 0))[1], P["body"]["length"], "body length")
    dim(o, plan, (span_x[0], yf, 0), (span_x[1], yf, 0), 624.0 - plan.xy((0, yf, 0))[1], sp_x, "span of the feet, length")
    # one leg: coxa, lever, reach (rear left leg, seen in true length in plan)
    l4 = [q for q in legs if q["name"] == "L4"][0]
    M, Hh, F = l4["pts"][0], l4["pts"][1], l4["pts"][3]
    flat = lambda p: (p[0], p[1], 0)
    dim(o, plan, flat(M), flat(Hh), -30, L["coxa"], "coxa")
    dim(o, plan, flat(Hh), flat(F), -30, L["foot_reach"] - L["coxa"], "lever")
    dim(o, plan, flat(M), flat(F), -56, L["foot_reach"], "reach")

    # balloons in plan
    def pt(x, y):
        return plan.xy((x, y, 0))
    head = [b for b in boxes if b["key"] == "head"][0]
    hc = ((head["x"][0] + head["x"][1]) / 2, (head["y"][0] + head["y"][1]) / 2)
    hr = (head["x"][1] - head["x"][0]) / 2
    bpos = (120, 40)
    ang = math.atan2(bpos[1] - hc[1], bpos[0] - hc[0])
    balloon(o, key_index["head"], pt(*bpos), pt(hc[0] + hr * math.cos(ang), hc[1] + hr * math.sin(ang)), "head", True)
    bat = [b for b in boxes if b["key"] == "battery"][0]
    balloon(o, key_index["battery"], pt(150, -10), pt(bat["x"][1], -10), "battery", True)
    hub = [b for b in boxes if b["key"] == "hub"][0]
    balloon(o, key_index["hub"], pt(-130, 0), pt(hub["x"][0], 0), "hub", True)
    ctl = [b for b in boxes if b["key"] == "controller"][0]
    balloon(o, key_index["controller"], pt(0, 108), pt(0, ctl["y"][1]), "controller", True)
    aa = [b for b in boxes if b["key"] == "adapter_a"][0]
    balloon(o, key_index["adapter_a"], pt(115, -52), pt(aa["x"][1], -52), "adapter_a", True)
    ab = [b for b in boxes if b["key"] == "adapter_b"][0]
    balloon(o, key_index["adapter_b"], pt(0, -108), pt((ab["x"][0] + ab["x"][1]) / 2 - 2, ab["y"][0]), "adapter_b", True)

    # ---- side (seen from the right: the right-hand legs are near) --------------
    floor_line(o, 100, 1220, FLOOR)
    text(o, 1220, FLOOR - 7, "floor", "d-tm", "end")
    for x in sorted({q["mount"][0] for q in legs}):
        centre_line(o, side.xy((x, 0, 40)), side.xy((x, 0, 122)))
    centre_line(o, side.xy((0, 0, -4)), side.xy((0, 0, 238)))
    for l in legs:
        if l["side"] == "L":
            draw_leg(o, side, l, far=True)
    bx, by = side.xy((-hx, 0, z_up_top))
    rect(o, bx, by, 2 * hx * SC, (z_up_top - z_low) * SC, "d-bodyf")
    for z0, z1 in (G["lower"], G["upper"]):
        ax, ay = side.xy((-hx, 0, z1))
        rect(o, ax, ay, 2 * hx * SC, (z1 - z0) * SC, "d-plate")
    draw_components(o, side, boxes, "side")
    for l in legs:
        if l["side"] == "L":
            draw_joints(o, P, side, l, far=True)
    for l in legs:
        if l["side"] == "R":
            draw_leg(o, side, l)
    for l in legs:
        if l["side"] == "R":
            draw_joints(o, P, side, l)
    # side dimensions (heights, left) and gap / head (right)
    X0 = side.xy((span_x[0], 0, 0))[0]
    dim(o, side, (span_x[0], 0, 0), (span_x[0], 0, z_low), -(X0 - 104), P["body"]["underside_standing"], "lower plate height")
    xm = min(q["mount"][0] for q in legs)
    dim(o, side, (xm, 0, 0), (xm, 0, L["femur_axis_height"]), -(side.xy((xm, 0, 0))[0] - 76), L["femur_axis_height"], "femur axis height")
    xh = G["head_x"] - G["head_r"]
    total = P["body"]["underside_standing"] + 2 * P["body"]["plate_thickness"] + P["body"]["plate_gap"] + P["head"]["height"]
    dim(o, side, (xh, 0, 0), (xh, 0, z_all), -(side.xy((xh, 0, 0))[0] - 48), total, "overall height")
    XR = side.xy((hx, 0, 0))[0] + 82
    dim(o, side, (hx, 0, z_low_top), (hx, 0, z_up), XR - side.xy((hx, 0, 0))[0], P["body"]["plate_gap"], "plate gap")
    dim(o, side, (G["head_x"] + G["head_r"], 0, z_up_top), (G["head_x"] + G["head_r"], 0, z_all),
        XR - side.xy((G["head_x"] + G["head_r"], 0, 0))[0] + 0, P["head"]["height"], "head height")
    balloon(o, key_index["head"], side.xy((118, 0, 190)), side.xy((G["head_x"] + G["head_r"], 0, 190)), "head")
    balloon(o, key_index["hub"], side.xy((-50, 0, 178)), side.xy((-50, 0, hub["z"][1])), "hub")

    # ---- front (legs of the front pairs are near) -------------------------------
    for y in sorted({q["mount"][1] for q in legs}):
        centre_line(o, front.xy((0, y, 40)), front.xy((0, y, 122)))
    centre_line(o, front.xy((0, 0, -4)), front.xy((0, 0, 262)))
    for l in legs:
        if l["mount"][0] < 0:
            draw_leg(o, front, l, far=True)
    bx, by = front.xy((0, -hy, z_up_top))
    rect(o, bx, by, 2 * hy * SC, (z_up_top - z_low) * SC, "d-bodyf")
    for z0, z1 in (G["lower"], G["upper"]):
        ax, ay = front.xy((0, -hy, z1))
        rect(o, ax, ay, 2 * hy * SC, (z1 - z0) * SC, "d-plate")
    draw_components(o, front, boxes, "front")
    for l in legs:
        if l["mount"][0] < 0:
            draw_joints(o, P, front, l, far=True)
    for l in legs:
        if l["mount"][0] >= 0:
            draw_leg(o, front, l)
    for l in legs:
        if l["mount"][0] >= 0:
            draw_joints(o, P, front, l)
    dim(o, front, (0, span_y[0], 0), (0, span_y[1], 0), 34, sp_y, "span of the feet, width")
    dim(o, front, (0, -hy, z_up_top), (0, hy, z_up_top), (z_all + 30 - z_up_top) * SC * -1, P["body"]["width"], "body width")
    dim(o, front, (0, -G["head_r"], z_all), (0, G["head_r"], z_all), -14, P["head"]["diameter"], "head diameter", tdy=0)
    balloon(o, key_index["head"], front.xy((0, -95, 190)), front.xy((0, -G["head_r"], 190)), "head")
    balloon(o, key_index["battery"], front.xy((0, 0, 28)), front.xy((0, 0, bat["z"][0])), "battery")

    # ---- legend, key, scale bar, title block ---------------------------------------
    lx, ly = 650.0, 96.0
    text(o, lx, ly - 18, "Key", "d-tb")
    rows = [("coxa", "coxa: vertical axis, seen end-on"),
            ("femur", "femur: horizontal axis"),
            ("tibia", "tibia: horizontal axis")]
    for i, (kind, t) in enumerate(rows):
        y = ly + i * 26
        marker(o, kind, lx + 10, y, kind)
        text(o, lx + 28, y + 4, t, "d-tx")
    y = ly + 3 * 26
    text(o, lx + 28, y + 4, "number: servo = 10 x leg + joint (11 to 83)", "d-tx")
    text(o, lx, y + 4, "12", "d-tn kf", None, ' text-anchor="start"')
    y += 26
    o.add("<g%s>" % refattr("busA"))
    poly(o, [(lx, y), (lx + 22, y)], "d-leg")
    rect(o, lx + 26, y - 7, 14, 14, "d-tag", 2.5)
    text(o, lx + 33, y + 4, "A", "d-tx", "middle", ' style="font-weight:600"')
    o.add("</g>")
    text(o, lx + 50, y + 4, "bus A legs: L1, R2, L3, R4 (solid line)", "d-tx")
    y += 26
    o.add("<g%s>" % refattr("busB"))
    poly(o, [(lx, y), (lx + 22, y)], "d-leg d-legB")
    rect(o, lx + 26, y - 7, 14, 14, "d-tag", 2.5)
    text(o, lx + 33, y + 4, "B", "d-tx", "middle", ' style="font-weight:600"')
    o.add("</g>")
    text(o, lx + 50, y + 4, "bus B legs: R1, L2, R3, L4 (dashed line)", "d-tx")
    y += 26
    poly(o, [(lx, y), (lx + 22, y)], "d-leg far")
    text(o, lx + 28, y + 4, "lighter: the legs on the far side of the view", "d-tx")
    y += 26
    rect(o, lx, y - 7, 22, 14, "d-comp d-ph")
    text(o, lx + 28, y + 4, "dashed: size not checked (placeholder)", "d-tx")
    y += 26
    rect(o, lx, y - 7, 22, 14, "d-comp")
    text(o, lx + 28, y + 4, "solid: size taken from a source", "d-tx")
    y += 26
    poly(o, [(lx, y), (lx + 22, y)], "d-cl")
    text(o, lx + 28, y + 4, "centre line: body axes and coxa axes", "d-tx")
    y += 26
    poly(o, [(lx + 2, y + 6), (lx + 11, y - 8), (lx + 20, y + 6)], "d-sector", True)
    text(o, lx + 28, y + 4, "travel of the coxa (drawn for L1 and R4)", "d-tx")
    y += 26
    line(o, (lx, y), (lx + 22, y), "d-dim")
    poly(o, [(lx, y), (lx + 7, y - 2.4), (lx + 7, y + 2.4)], "d-dimf", True)
    poly(o, [(lx + 22, y), (lx + 15, y - 2.4), (lx + 15, y + 2.4)], "d-dimf", True)
    text(o, lx + 28, y + 4, "dimension, in millimetres", "d-tx")

    kx, ky = 1000.0, 78.0
    text(o, kx, ky - 0, "Components (as in table F)", "d-tb")
    for i, b in enumerate(boxes):
        y = ky + 24 + i * 24
        o.add("<g%s>" % refattr(b["key"]))
        circle(o, kx + 10, y - 4, 9.5, "d-bal")
        text(o, kx + 10, y - 0.2, str(i + 1), "d-tb", "middle")
        text(o, kx + 28, y, b["name"] + (" (dashed)" if b["placeholder"] else ""), "d-tx")
        o.add("</g>")

    sbx, sby = 125.0, 1015.0
    line(o, (sbx, sby), (sbx + 100 * SC, sby), "d-ink")
    for k in (0, 50, 100):
        line(o, (sbx + k * SC, sby - 4), (sbx + k * SC, sby + 4), "d-ink")
    text(o, sbx, sby + 18, "0", "d-tm", "middle")
    text(o, sbx + 50 * SC, sby + 18, "50", "d-tm", "middle")
    text(o, sbx + 100 * SC, sby + 18, "100 mm", "d-tm", "middle")
    text(o, sbx + 150, sby + 4, "Femur 75 and tibia 115 are true lengths only in the leg drawing (they are foreshortened here).", "d-tm")

    tx0, ty0, tw, th = 905.0, 1000.0, 355.0, 74.0
    rect(o, tx0, ty0, tw, th, "d-ink")
    line(o, (tx0, ty0 + 30), (tx0 + tw, ty0 + 30), "d-ink")
    line(o, (tx0 + 245, ty0 + 30), (tx0 + 245, ty0 + th), "d-ink")
    text(o, tx0 + 10, ty0 + 21, "brody: general arrangement", "d-tb")
    text(o, tx0 + 10, ty0 + 49, "All dimensions in mm", "d-tx")
    text(o, tx0 + 10, ty0 + 65, "Starting values, not measured", "d-tx")
    text(o, tx0 + 255, ty0 + 49, "Date", "d-tm")
    text(o, tx0 + 255, ty0 + 65, P["meta"]["date"], "d-tx")

    return W, H, o.text(), dict(span_x=sp_x, span_y=sp_y, height=z_all)


# ------------------------------------------------------------------ one leg, larger
def arc_path(cx, cy, r, a1, a2):
    """Arc about (cx, cy) from model angle a1 to a2 (degrees, counter-clockwise, y up), drawn on screen."""
    def p(a):
        return (cx + r * math.cos(math.radians(a)), cy - r * math.sin(math.radians(a)))
    (x1, y1), (x2, y2) = p(a1), p(a2)
    return "M%s %sA%s %s 0 %d 0 %s %s" % (n(x1), n(y1), n(r), n(r), 1 if (a2 - a1) > 180 else 0, n(x2), n(y2))


def rot_rect(cx, cy, w, h, ang_deg):
    """Corner points (screen) of a rectangle w x h centred on (cx, cy), long side along the model angle."""
    a = math.radians(ang_deg)
    ux, uy = math.cos(a), -math.sin(a)
    vx, vy = -uy, ux
    return [(cx + sx * w / 2 * ux + sy * h / 2 * vx, cy + sx * w / 2 * uy + sy * h / 2 * vy)
            for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]


def leg_detail(P):
    L, lim, B = P["leg"], P["limits"], P["body"]
    G = body_geometry(P)
    sw, sh, sz = P["servo"]["size"]
    S, OX, FL = 3.0, 300.0, 500.0
    v = View(proj_side, S, OX, FL)
    xy = lambda r, z: v.xy((r, 0, z))
    fh = L["femur_axis_height"]
    pts, ang, err = leg_joints(P, (0.0, 0.0, fh), (L["foot_reach"], 0.0, 0.0))
    # rest posture: belly on the floor; the height of the femur axis and the reach come from the parameter file
    rest_h, rest_reach = L["rest_femur_axis_height"], L["rest_foot_reach"]
    gpts, gang, gerr = leg_joints(P, (0.0, 0.0, rest_h), (rest_reach, 0.0, 0.0))
    t1, q2 = math.radians(ang[1]), math.radians(ang[2])
    o = Out()
    o.add('<rect x="0" y="0" width="900" height="640" class="d-bg"/>')
    floor_line(o, 10, 890, FL)
    # body plates, cut at the coxa axis (the edge of the body)
    r0 = -64.0
    for z0, z1 in (G["lower"], G["upper"]):
        ax, ay = xy(r0, z1)
        rect(o, ax, ay, -r0 * S, (z1 - z0) * S, "d-plate")
    t = B["plate_thickness"]
    rest_low = (0.0, t)
    rest_up = (rest_low[1] + B["plate_gap"], rest_low[1] + B["plate_gap"] + t)
    for z0, z1 in (rest_low, rest_up):
        ax, ay = xy(r0, z1)
        rect(o, ax, ay, -r0 * S, (z1 - z0) * S, "d-ghost")
    text(o, xy(r0, 0)[0] + 4, xy(0, rest_up[1])[1] - 6, "rest: lower plate on the floor", "d-tm")
    # centre line of the coxa axis
    centre_line(o, xy(0, -6), xy(0, 124))
    # ghost leg
    gp = [xy(p[0], p[2]) for p in gpts]
    poly(o, gp[:4], "d-ghost")
    for p in gp[1:3]:
        circle(o, p[0], p[1], 4, "d-tag")
    circle(o, gp[3][0], gp[3][1], 3.2, "d-tag")
    text(o, gp[3][0] + 12, gp[3][1] - 24, "rest posture", "d-tm")
    text(o, gp[3][0] + 12, gp[3][1] - 12, "(dashed ghost)", "d-tm")
    # servo outlines
    cx, cy = xy(0, fh)
    rect(o, cx - sw / 2 * S, cy - sz / 2 * S, sw * S, sz * S, "d-servo", 0, ' data-ref="coxa"')
    hp = xy(pts[1][0], pts[1][2])
    kp = xy(pts[2][0], pts[2][2])
    fp = xy(pts[3][0], pts[3][2])
    poly(o, rot_rect(hp[0], hp[1], sw * S, sh * S, ang[1]), "d-servo", True, ' data-ref="femur"')
    poly(o, rot_rect(kp[0], kp[1], sw * S, sh * S, ang[1] + ang[2]), "d-servo", True, ' data-ref="tibia"')
    text(o, 20, 28, "Grey outlines: a servo, %s x %s mm in the leg plane (%s mm across it); the coxa servo is seen from the side, %s x %s." % (n(sw), n(sh), n(sh), n(sw), n(sz)), "d-tm")
    # the leg, standing
    cp = xy(0, fh)
    o.add("<g%s>" % refattr("leg"))
    poly(o, [cp, hp, kp, fp], "d-leg", False, ' style="stroke-width:3.4"')
    circle(o, fp[0], fp[1], 4, "d-foot")
    o.add("</g>")
    for kind, p in zip(KINDS, (cp, hp, kp)):
        marker(o, kind, p[0], p[1], kind, False, False, 1.25)
    text(o, fp[0] + 12, fp[1] - 14, "foot", "d-tm")
    # joint travel
    R = 140.0
    fl = lim["femur"]
    o.add('<path d="%s" class="d-arc kf"/>' % arc_path(hp[0], hp[1], R, fl[0], fl[1]))
    for a, lab in ((fl[0], "%d" % fl[0]), (fl[1], "+%d" % fl[1])):
        ca, sa = math.cos(math.radians(a)), -math.sin(math.radians(a))
        line(o, (hp[0] + (R - 9) * ca, hp[1] + (R - 9) * sa), (hp[0] + (R + 9) * ca, hp[1] + (R + 9) * sa), "d-arc kf")
        text(o, hp[0] + (R + 26) * ca, hp[1] + (R + 26) * sa + 4, lab + "\u00b0", "d-tx", "middle")
    text(o, hp[0] + (R + 16) * math.cos(math.radians(-38)), hp[1] + (R + 16) * math.sin(math.radians(38)) + 14, "femur travel", "d-tm", None, ' style="font-style:italic"')
    line(o, hp, (hp[0] + R + 24, hp[1]), "d-cl")
    text(o, hp[0] + 34, hp[1] + 15, "0 = horizontal", "d-tm")
    R2 = 78.0
    tl = lim["tibia"]
    a1, a2 = ang[1] + tl[0], ang[1] + tl[1]
    o.add('<path d="%s" class="d-arc kt"/>' % arc_path(kp[0], kp[1], R2, a1, a2))
    for a, lab in ((a1, "%d" % tl[0]), (a2, "%d" % tl[1])):
        ca, sa = math.cos(math.radians(a)), -math.sin(math.radians(a))
        line(o, (kp[0] + (R2 - 9) * ca, kp[1] + (R2 - 9) * sa), (kp[0] + (R2 + 9) * ca, kp[1] + (R2 + 9) * sa), "d-arc kt")
        text(o, kp[0] + (R2 + 26) * ca, kp[1] + (R2 + 26) * sa + 4, lab + "\u00b0", "d-tx", "middle")
    ca, sa = math.cos(t1), -math.sin(t1)
    line(o, kp, (kp[0] + (R2 + 36) * ca, kp[1] + (R2 + 36) * sa), "d-cl")
    text(o, kp[0] + (R2 + 40) * ca + 2, kp[1] + (R2 + 40) * sa - 4, "0 = line of the femur", "d-tm")
    text(o, kp[0] + 8, kp[1] - R2 - 8, "tibia travel", "d-tm", None, ' style="font-style:italic"')
    # dimensions
    dim(o, v, pts[1], pts[2], -30, L["femur"], "femur")
    dim(o, v, pts[2], pts[3], -30, L["tibia"], "tibia")
    dim(o, v, (0, 0, fh), (L["coxa"], 0, fh), -(146 - fh) * S, L["coxa"], "coxa")
    dim(o, v, (0, 0, 0), (0, 0, fh), -(OX - 34), fh, "femur axis height")
    dim(o, v, (r0, 0, 0), (r0, 0, G["lower"][0]), -44, B["underside_standing"], "lower plate height")
    dim(o, v, (0, 0, 0), (L["foot_reach"], 0, 0), 38, L["foot_reach"], "reach")
    dim(o, v, (L["coxa"], 0, 0), (L["foot_reach"], 0, 0), 70, L["foot_reach"] - L["coxa"], "lever")
    # facts of the posture
    text(o, 480, FL + 100, "standing: femur %s\u00b0, tibia %s\u00b0 from the femur line" % (n(ang[1]), n(ang[2])), "d-tm")
    out = (not fl[0] <= gang[1] <= fl[1]) or (not tl[0] <= gang[2] <= tl[1])
    text(o, 480, FL + 116, "rest: femur %s\u00b0, tibia %s\u00b0%s" % (n(gang[1]), n(gang[2]), ", outside the travel" if out else ""), "d-tm")
    return 900, 640, o.text(), dict(standing=(ang[1], ang[2]), rest=(gang[1], gang[2]), rest_outside=out)


# ------------------------------------------------------------------ power and data
def arrow_head(o, tip, direction, cls, size=8.0):
    ux, uy = direction
    nx, ny = -uy, ux
    base = (tip[0] - ux * size, tip[1] - uy * size)
    poly(o, [tip, (base[0] + nx * 3.4, base[1] + ny * 3.4), (base[0] - nx * 3.4, base[1] - ny * 3.4)], cls, True)


def wire(o, pts, cls, head="d-ah", both=False, refs=""):
    o.add("<g%s>" % refattr(refs))
    poly(o, pts, cls)
    for (p, q, on) in ((pts[-2], pts[-1], True), (pts[1], pts[0], both)):
        if on and head:
            L = math.hypot(q[0] - p[0], q[1] - p[1])
            arrow_head(o, q, ((q[0] - p[0]) / L, (q[1] - p[1]) / L), head)
    o.add("</g>")


def node(o, x, y, w, h, title, sub=None, refs="", cls="d-node", tab=True):
    o.add("<g%s>" % refattr(refs, tab and bool(refs)))
    rect(o, x, y, w, h, cls, 5)
    if sub:
        text(o, x + w / 2, y + h / 2 - 3, title, "d-tb", "middle")
        text(o, x + w / 2, y + h / 2 + 12, sub, "d-tm", "middle")
    else:
        text(o, x + w / 2, y + h / 2 + 4, title, "d-tb", "middle")
    o.add("</g>")


def power_data(P):
    """Block diagram after the section 'The leg hub' of hardware.md."""
    o = Out()
    o.add('<rect x="0" y="0" width="1100" height="610" class="d-bg"/>')
    # legend
    lx, ly = 20.0, 28.0
    items = [("d-w12", "power from the pack: 3S, about 12 V"), ("d-w5", "5 V"), ("d-wd", "data: one serial bus"),
             ("d-ww", "Wi-Fi"), ("d-wc", "control signal")]
    for i, (cls, t) in enumerate(items):
        y = ly + i * 22
        poly(o, [(lx, y), (lx + 40, y)], cls)
        text(o, lx + 50, y + 4, t, "d-tx")
    # power chain
    yc = 270.0
    node(o, 20, 245, 120, 50, "Battery", "or bench supply", "battery")
    node(o, 170, 245, 100, 50, "Main fuse", "20 A", "hub")
    node(o, 300, 245, 100, 50, "Main switch", None, "hub")
    wire(o, [(140, yc), (170, yc)], "d-w12")
    wire(o, [(270, yc), (300, yc)], "d-w12")
    wire(o, [(400, yc), (430, yc)], "d-w12", None)
    wire(o, [(430, 85), (430, 370)], "d-w12", None)
    for y in (85, 185, 370):
        circle(o, 430, y, 3.2, "d-dot")
    node(o, 470, 60, 120, 50, "5 V converter", "for the head", "hub")
    node(o, 470, 160, 120, 50, "5 V converter", "for the controller", "hub")
    node(o, 450, 345, 160, 50, "Servo power switch", "driven by the controller", "hub")
    wire(o, [(430, 85), (470, 85)], "d-w12")
    wire(o, [(430, 185), (470, 185)], "d-w12")
    wire(o, [(430, 370), (450, 370)], "d-w12")
    node(o, 650, 60, 130, 50, "Head", "camera, 5 V on USB", "head")
    node(o, 650, 160, 130, 50, "Controller", "ESP32-S3", "controller")
    wire(o, [(590, 85), (650, 85)], "d-w5")
    wire(o, [(590, 185), (650, 185)], "d-w5")
    text(o, 620, 78, "5 V", "d-tm", "middle")
    text(o, 620, 178, "5 V", "d-tm", "middle")
    text(o, 450, 128, "fed from before the servo switch:", "d-tm")
    text(o, 450, 141, "head and controller stay on at rest", "d-tm")
    node(o, 940, 105, 130, 60, "Home server", None, "")
    wire(o, [(780, 85), (905, 85), (905, 125), (940, 125)], "d-ww", "d-ahm", True)
    wire(o, [(780, 185), (905, 185), (905, 145), (940, 145)], "d-ww", "d-ahm", True)
    text(o, 842, 78, "Wi-Fi", "d-tm", "middle")
    text(o, 842, 178, "Wi-Fi", "d-tm", "middle")
    # control of the servo switch
    wire(o, [(670, 210), (670, 370), (610, 370)], "d-wc", "d-ah")
    text(o, 662, 296, "on and off:", "d-tm", "end")
    text(o, 662, 309, "off at rest and", "d-tm", "end")
    text(o, 662, 322, "on a stop", "d-tm", "end")
    # data
    node(o, 740, 290, 120, 45, "Bus adapter A", "data only", "adapter_a")
    node(o, 880, 290, 120, 45, "Bus adapter B", "data only", "adapter_b")
    wire(o, [(745, 210), (745, 255), (800, 255), (800, 290)], "d-wd", "d-ahd", True)
    wire(o, [(745, 255), (940, 255), (940, 290)], "d-wd", "d-ahd", True)
    circle(o, 745, 255, 3.2, "d-dot")
    text(o, 758, 248, "serial ports", "d-tm")
    # ports
    legs = [q for q in P["legs"]]
    order = sorted(legs, key=lambda q: q["number"])
    x0, w, gap = 30.0, 116.0, 12.0
    centres = [x0 + i * (w + gap) + w / 2 for i in range(8)]
    ya, yb, yp = 402.0, 414.0, 430.0
    wire(o, [(530, 395), (530, yp)], "d-w12", None)
    wire(o, [(centres[0], yp), (centres[-1], yp)], "d-w12", None)
    circle(o, 530, yp, 3.2, "d-dot")
    ax = [c for c, q in zip(centres, order) if q["bus"] == "A"]
    bx = [c for c, q in zip(centres, order) if q["bus"] == "B"]
    wire(o, [(800, 335), (800, ya)], "d-wd", None, False, "busA")
    wire(o, [(min(ax[0], 800), ya), (max(ax[-1], 800), ya)], "d-wd", None, False, "busA")
    wire(o, [(940, 335), (940, yb)], "d-wd", None, False, "busB")
    wire(o, [(min(bx[0], 940), yb), (max(bx[-1], 940), yb)], "d-wd", None, False, "busB")
    text(o, max(ax[-1], 800) + 6, ya + 1, "bus A", "d-tx", None, ' style="font-weight:600"')
    text(o, max(bx[-1], 940) + 8, yb + 9, "bus B", "d-tx", None, ' style="font-weight:600"')
    for c, q in zip(centres, order):
        name, bus = q["name"], q["bus"]
        refs = "%s bus%s" % (name, bus)
        wire(o, [(c, ya if bus == "A" else yb), (c - 0, 455)], "d-wd", None, False, refs)
        wire(o, [(c + 14, yp), (c + 14, 455)], "d-w12", "d-ah", False, refs)
        node(o, c - w / 2, 455, w, 42, "%s  port" % name, "fuse about 5 A, bus %s" % bus, refs)
        wire(o, [(c, 497), (c, 522)], "d-w12", "d-ah", False, refs)
        o.add("<g%s>" % refattr(refs))
        rect(o, c - w / 2, 522, w, 40, "d-node", 5)
        for i, kind in enumerate(KINDS):
            px = c - 34 + i * 34
            if i:
                line(o, (px - 34 + 9, 542), (px - 9, 542), "d-ink")
            marker(o, kind, px, 542, "", False, False, 0.85)
        o.add("</g>")
        text(o, c, 578, " ".join(str(servo_number(P, name, k)) for k in KINDS), "d-tm", "middle")
    text(o, 30, 598, "Each leg: a chain of three servos (coxa, femur, tibia) on one port; the numbers are the servo numbers. The legs are never powered through an adapter.", "d-tm")
    return 1100, 610, o.text()
