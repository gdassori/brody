"""The four views of the replay: projection of the points of the trace onto planes, and the drawing (standard library only).

The site has no kinematics: every point it draws is a point of the trace, projected. This file is the Python
half of the projection; `assets/replay.js` is the other half and repeats `scene()` line by line, and
`test-replay.py` holds the two together. `scene()` returns, for each element of the drawing (by its key), the
attributes it has at one instant; `view_svg()` writes the elements with those attributes, which is the picture
without JavaScript, and the script sets the same attributes at every step.

Units: millimetres and radians here (the trace holds 0.1 mm and 0.01 deg: `runmodel.frame_dict` converts).
Frame of the room: x forward, y left, z up. Panel: 420 x 340 pixels.
"""
import math
from decimal import ROUND_HALF_UP, Decimal

W, H = 420, 340
GRID = 100.0
TOP_S = 0.5                 # pixels a millimetre in the view from above that follows the body
VERT_S = 0.72               # side and front
FLOOR_Y = 275               # row of the floor in the vertical views
OBL_S = 0.75
OBL_Y = 235                 # row of the point of the floor under the body, oblique
AZ, EL = math.radians(35), math.radians(30)
ROOM_MARGIN = 350.0         # mm around the path in the view that stays with the room
PERSON_R = 800.0            # the circle around a person, mm
VIEWS = ("top", "side", "front", "obl")
TITLES = {"top": "From above", "side": "From the side", "front": "From the front", "obl": "Oblique"}
SUBS = {"top": "the floor seen from above, fixed to the room: the room's x axis is up and its y axis is to the left, "
               "so the robot turns on the page when it turns; the arrow is where it faces",
        "side": "vertical plane along the heading, forward to the right",
        "front": "vertical plane across the heading, the robot's left on the right",
        "obl": "tilted, azimuth 35 deg, elevation 30 deg"}


def fmt(v):
    """One decimal, a tie rounded away from zero as in JavaScript's toFixed (the script prints the same text)."""
    s = str(Decimal(v).quantize(Decimal("0.1"), ROUND_HALF_UP))
    return "0.0" if s == "-0.0" else s


def pts_str(pts):
    return " ".join("%s,%s" % (fmt(x), fmt(y)) for x, y in pts)


def hull(points):
    """Convex hull (monotone chain), counter-clockwise in a y-up plane."""
    pts = sorted(set(points))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


def room_fit(frames):
    """(centre x, centre y, pixels a millimetre) of the view from above that stays with the room."""
    xs, ys = [], []
    for F in frames:
        xs.append(F["pos"][0])
        ys.append(F["pos"][1])
        for present, px, py, _ in F["people"]:
            if present:
                xs.append(px)
                ys.append(py)
    if not xs:
        return (0.0, 0.0, TOP_S)
    x0, x1, y0, y1 = min(xs) - ROOM_MARGIN, max(xs) + ROOM_MARGIN, min(ys) - ROOM_MARGIN, max(ys) + ROOM_MARGIN
    s = min(TOP_S, (W - 30.0) / (y1 - y0), (H - 30.0) / (x1 - x0))
    return ((x0 + x1) / 2.0, (y0 + y1) / 2.0, s)


class View:
    """The projection of one view at one instant: xy(p) is the pixel of the point p of the room."""

    def __init__(self, view, F, mode, room):
        self.view = view
        x0, y0 = F["pos"][0], F["pos"][1]
        self.x0, self.y0 = x0, y0
        h = F["yaw"]
        self.ch, self.sh = math.cos(h), math.sin(h)
        if view == "top":
            if mode == "room":
                self.cx, self.cy, self.s = room
            else:
                self.cx, self.cy, self.s = x0, y0, TOP_S
        else:
            self.s = VERT_S if view != "obl" else OBL_S

    def xy(self, p):
        v, s = self.view, self.s
        if v == "top":
            return (W / 2.0 - s * (p[1] - self.cy), H / 2.0 - s * (p[0] - self.cx))
        dx, dy = p[0] - self.x0, p[1] - self.y0
        if v == "side":
            return (W / 2.0 + s * (dx * self.ch + dy * self.sh), FLOOR_Y - s * p[2])
        if v == "front":
            return (W / 2.0 + s * (-dx * self.sh + dy * self.ch), FLOOR_Y - s * p[2])
        u = -math.sin(AZ) * dx + math.cos(AZ) * dy
        w = -math.sin(EL) * math.cos(AZ) * dx - math.sin(EL) * math.sin(AZ) * dy + math.cos(EL) * p[2]
        return (W / 2.0 + s * u, OBL_Y - s * w)


def clusters(items, gap):
    """Names of the feet that fall near each other in a vertical view: [(mean x, 'L1 R1'), ...]."""
    groups = []
    for x, nm in sorted(items):
        if groups and x - groups[-1][-1][0] < gap:
            groups[-1].append((x, nm))
        else:
            groups.append([(x, nm)])
    return [(sum(x for x, _ in g) / len(g), " ".join(nm for _, nm in g)) for g in groups]


# The names of the legs: a box of 15.5 pixels of height around each (more than the text), kept in the frame and
# away from the other names and from the words of the scale. `place_labels` is repeated, line by line, in replay.js.
LAB_UP, LAB_DOWN, LAB_EDGE = 11.5, 4.0, 2.0
LAB_STEPS = (0, 17, -17, 34, -34, 51, -51, 68, -68, 85, -85, 102, -102)


def lab_width(text):
    """A safe width in pixels of a name in 11 px bold: a letter or a digit 7.9, a space 4.4."""
    return sum(4.4 if c == " " else 7.9 for c in text)


def lab_box(x, y, anchor, text):
    w = lab_width(text)
    left = x - w if anchor == "end" else (x - w / 2.0 if anchor == "middle" else x)
    return (left - 1.0, y - LAB_UP, left + w + 1.0, y + LAB_DOWN)


def lab_hit(a, b):
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


def scale_words(view, s):
    """(x, text) of the words of the scale of a view."""
    if view == "top":
        bar = GRID if s >= 0.3 else 5 * GRID
        return 16 + bar * s + 8, "%d mm" % bar if bar < 1000 else "1 m"
    if view == "obl":
        return 28.0, "100 mm height; grid cells 100 mm"
    return 16 + 100 * s + 8, "100 mm"


def place_labels(labs, view, s):
    """The names of the legs, [(x, y, anchor, text)], moved so that every one is inside the frame, none touches another
    and none covers the scale: a name that meets another is moved up or down by whole steps of 17 pixels."""
    sx, stext = scale_words(view, s)
    placed = [(10.0, H - 24.0, sx + 6.6 * len(stext), H - 6.0)]
    out = []
    for x, y, a, tx in labs:
        b = lab_box(x, y, a, tx)
        if b[0] < LAB_EDGE:
            x += LAB_EDGE - b[0]
        elif b[2] > W - LAB_EDGE:
            x -= b[2] - (W - LAB_EDGE)
        lo, hi = LAB_EDGE + LAB_UP, H - LAB_EDGE - LAB_DOWN
        pick = min(max(y, lo), hi)
        for dy in LAB_STEPS:
            yy = min(max(y + dy, lo), hi)
            if not any(lab_hit(lab_box(x, yy, a, tx), q) for q in placed):
                pick = yy
                break
        placed.append(lab_box(x, pick, a, tx))
        out.append((x, pick, a, tx))
    return out


def sensed_attrs(sn, i, true_touch):
    """The attributes of a foot that carry what the body senses: the touch as sensed, the trust, a disagreement with the
    floor, the end of the scale, and the pressure as a share of the scale (--p, 0 to 1) that style.css turns into a red."""
    p = max(0.0, min(1.0, sn["kpa"][i] / sn["range"]))
    return {"data-sensed": "1" if sn["touch"][i] else "0", "data-trusted": "1" if sn["trusted"][i] else "0",
            "data-dis": "1" if bool(sn["touch"][i]) != bool(true_touch) else "0", "data-full": "1" if sn["full"][i] else "0",
            "style": "--p:%.2f" % p}


def scene(view, F, mode, room, trail, names):
    """The attributes of every element of a view at one instant: {key: {attribute: text}}.
    trail: the (x, y) of the body at the frames up to this one. names: the leg names in the order of the trace."""
    v = View(view, F, mode, room)
    s = v.s
    out = {}
    feet_px = []
    for i, nm in enumerate(names):
        pts = [v.xy(p) for p in F["legs"][i]]
        t = "1" if F["touch"][i] else "0"
        out["leg-" + nm] = {"points": pts_str(pts), "data-touch": t}
        for k in range(3):
            out["j-%s-%d" % (nm, k)] = {"cx": fmt(pts[k][0]), "cy": fmt(pts[k][1])}
        out["foot-" + nm] = {"cx": fmt(pts[3][0]), "cy": fmt(pts[3][1]), "data-touch": t}
        sn = F.get("sensed")
        if sn is not None:      # the senses: the foot is coloured by its sensed pressure (style.css, "the senses")
            out["foot-" + nm].update(sensed_attrs(sn, i, F["touch"][i]))
        feet_px.append((pts[0], pts[3]))
    sn = F.get("sensed")
    if sn is not None and view == "top":     # the senses: the touch as sensed beside each foot, the centre of pressure as sensed
        if sn["cop"]:
            qx, qy = v.xy((sn["cop"][0], sn["cop"][1], 0))
            out["cop-d"] = {"d": "M%s %sL%s %sL%s %sL%s %sZ" % (fmt(qx), fmt(qy - 7), fmt(qx + 7), fmt(qy), fmt(qx), fmt(qy + 7), fmt(qx - 7), fmt(qy)),
                            "display": "inline"}
        else:
            out["cop-d"] = {"d": "M0 0", "display": "none"}
    # body: the belly, and in the other views the coxa points too (they hold the height of the plates)
    bp = [v.xy(p) for p in F["corners"]]
    if view != "top":
        bp += [v.xy(F["legs"][i][0]) for i in range(len(names))]
    out["body"] = {"points": pts_str(hull(bp))}
    hx, hy = v.xy(F["head"])
    out["head"] = {"cx": fmt(hx), "cy": fmt(hy), "r": fmt(max(4.0, 24.0 * s))}
    cx, cy = v.xy(F["com"])
    out["com-c"] = {"cx": fmt(cx), "cy": fmt(cy)}
    out["com-x"] = {"d": "M%s %sH%sM%s %sV%s" % (fmt(cx - 5), fmt(cy), fmt(cx + 5), fmt(cx), fmt(cy - 5), fmt(cy + 5))}
    # labels
    labs = []
    if view in ("top", "obl"):
        for i, nm in enumerate(names):
            (x1, y1), (x2, y2) = feet_px[i]
            if view == "top":
                dx, dy = x2 - x1, y2 - y1
                ln = math.hypot(dx, dy) or 1.0
                ux, uy = dx / ln, dy / ln
                labs.append((x2 + ux * 14, y2 + uy * 14 + 4, "start" if ux > 0.4 else ("end" if ux < -0.4 else "middle"), nm))
            else:
                far = nm.startswith("R")
                labs.append((x2 - 8 if far else x2 + 8, y2 + 14, "end" if far else "start", nm))
    else:
        for x, nm in clusters([(feet_px[i][1][0], nm) for i, nm in enumerate(names)], 34.0 if view == "side" else 30.0):
            labs.append((x, FLOOR_Y + 18, "middle", nm))
    labs = place_labels(labs, view, s)
    for k in range(len(names)):
        if k < len(labs):
            x, y, a, tx = labs[k]
            out["lab-%d" % k] = {"x": fmt(x), "y": fmt(y), "text-anchor": a, "#text": tx, "display": "inline"}
        else:
            out["lab-%d" % k] = {"x": "0", "y": "0", "text-anchor": "start", "#text": "", "display": "none"}
    # the rest of each view
    if view == "top":
        sup = F["support"]
        out["support"] = {"points": pts_str([v.xy((x, y, 0)) for x, y in sup]) if len(sup) >= 3 else "",
                          "display": "inline" if len(sup) >= 3 else "none"}
        out["path"] = {"points": pts_str([v.xy((x, y, 0)) for x, y in trail])}
        step = GRID if s >= 0.3 else 5 * GRID
        d = []
        hx_, hy_ = W / 2.0 / s, H / 2.0 / s
        k = math.ceil((v.cx - hy_) / step)
        while k * step <= v.cx + hy_:
            y = v.xy((k * step, 0, 0))[1]
            d.append("M0 %sH%s" % (fmt(y), W))
            k += 1
        k = math.ceil((v.cy - hx_) / step)
        while k * step <= v.cy + hx_:
            x = v.xy((0, k * step, 0))[0]
            d.append("M%s 0V%s" % (fmt(x), H))
            k += 1
        out["grid"] = {"d": "".join(d)}
        px, py = v.xy((F["pos"][0], F["pos"][1], 0))
        h = F["yaw"]
        ex, ey = -math.sin(h), -math.cos(h)
        tx, ty = px + 46 * ex, py + 46 * ey
        bx, by = tx - 9 * ex, ty - 9 * ey
        out["heading"] = {"d": "M%s %sL%s %sM%s %sL%s %sL%s %s" % (
            fmt(px), fmt(py), fmt(tx), fmt(ty), fmt(bx - 5 * ey), fmt(by + 5 * ex), fmt(tx), fmt(ty),
            fmt(bx + 5 * ey), fmt(by - 5 * ex))}
        for k, (present, x, y, yaw) in enumerate(F["people"]):
            qx, qy = v.xy((x, y, 0))
            on = "inline" if present else "none"
            rd = max(5.0, 150.0 * s)
            fl = max(14.0, 400.0 * s)
            fx, fy = qx - math.sin(yaw) * fl, qy - math.cos(yaw) * fl
            out["p-ring-%d" % k] = {"cx": fmt(qx), "cy": fmt(qy), "r": fmt(PERSON_R * s), "display": on}
            out["p-disc-%d" % k] = {"cx": fmt(qx), "cy": fmt(qy), "r": fmt(rd), "display": on}
            out["p-face-%d" % k] = {"x1": fmt(qx), "y1": fmt(qy), "x2": fmt(fx), "y2": fmt(fy), "display": on}
            out["p-lab-%d" % k] = {"x": fmt(qx), "y": fmt(qy - rd - 6), "display": on}
        bar = GRID if s >= 0.3 else 5 * GRID
        sx, text = scale_words(view, s)
        out["scale"] = {"d": bar_path(16, H - 16, bar * s), "#text": text, "x": fmt(sx)}
    else:
        if view == "obl":
            d = []
            for g in range(-3, 4):
                gx = round(v.x0 / GRID) * GRID + g * GRID
                gy = round(v.y0 / GRID) * GRID + g * GRID
                (a, b), (c, e) = v.xy((gx, v.y0 - 300, 0)), v.xy((gx, v.y0 + 300, 0))
                d.append("M%s %sL%s %s" % (fmt(a), fmt(b), fmt(c), fmt(e)))
                (a, b), (c, e) = v.xy((v.x0 - 300, gy, 0)), v.xy((v.x0 + 300, gy, 0))
                d.append("M%s %sL%s %s" % (fmt(a), fmt(b), fmt(c), fmt(e)))
            out["grid"] = {"d": "".join(d)}
            hgt = 100 * math.cos(EL) * s
            out["scale"] = {"d": "M12 %sH20M16 %sV%sM12 %sH20" % (fmt(H - 16), fmt(H - 16), fmt(H - 16 - hgt), fmt(H - 16 - hgt)),
                            "#text": scale_words(view, s)[1], "x": "28"}
        else:
            along = v.x0 * v.ch + v.y0 * v.sh if view == "side" else -v.x0 * v.sh + v.y0 * v.ch
            d = []
            k = math.ceil((along - W / 2.0 / s) / GRID)
            while k * GRID <= along + W / 2.0 / s:
                x = W / 2.0 + s * (k * GRID - along)
                d.append("M%s %sV%s" % (fmt(x), FLOOR_Y, FLOOR_Y + 6))
                k += 1
            out["ticks"] = {"d": "".join(d)}
            out["scale"] = {"d": bar_path(16, H - 16, 100 * s), "#text": "100 mm", "x": fmt(scale_words(view, s)[0])}
    return out


def bar_path(x, y, length):
    return "M%s %sV%sM%s %sH%sM%s %sV%s" % (fmt(x), fmt(y - 4), fmt(y + 4), fmt(x), fmt(y), fmt(x + length),
                                            fmt(x + length), fmt(y - 4), fmt(y + 4))


# ---------------------------------------------------------------- the elements of a view, in drawing order

def esc(t):
    return t.replace("&", "&amp;").replace("<", "&lt;").replace('"', "&quot;")


def elements(view, legs, max_people, senses=False):
    """[(tag, class, key, static attributes)] of a view. legs: [(name, far)] in the order of the trace."""
    els = []

    def leg_group(far_wanted):
        for nm, far in legs:
            if far == far_wanted:
                els.append(("polyline", "leg" + (" far" if far else ""), "leg-" + nm, {}))
                for k in range(3):
                    els.append(("circle", "joint" + (" far" if far else ""), "j-%s-%d" % (nm, k), {"r": "2.4"}))

    if view == "top":
        els.append(("path", "grid", "grid", {}))
        els.append(("polygon", "support", "support", {}))
        for k in range(max_people):
            els.append(("circle", "pring", "p-ring-%d" % k, {}))
        els.append(("polyline", "trail", "path", {}))
        els.append(("polygon", "body", "body", {}))
        leg_group(False)
        els.append(("circle", "head", "head", {}))
    elif view == "obl":
        els.append(("path", "grid", "grid", {}))
        leg_group(True)
        els.append(("polygon", "body", "body", {}))
        els.append(("circle", "head", "head", {}))
        leg_group(False)
    else:
        els.append(("rect", "floorfill", "floorfill", {"x": "0", "y": str(FLOOR_Y), "width": str(W), "height": str(H - FLOOR_Y)}))
        els.append(("line", "floor", "floor", {"x1": "0", "y1": str(FLOOR_Y), "x2": str(W), "y2": str(FLOOR_Y)}))
        els.append(("path", "tick", "ticks", {}))
        leg_group(True)
        els.append(("polygon", "body", "body", {}))
        els.append(("circle", "head", "head", {}))
        leg_group(False)
    for nm, far in legs:
        els.append(("circle", "foot" + (" far" if far else ""), "foot-" + nm, {"r": "4.5"}))
    for k in range(len(legs)):
        far = view == "obl" and legs[k][0].startswith("R")
        els.append(("text", "lblf" if far else "lbl", "lab-%d" % k, {}))
    els.append(("circle", "com", "com-c", {"r": "5"}))
    els.append(("path", "comx", "com-x", {}))
    if senses and view == "top":
        els.append(("path", "cop", "cop-d", {}))
    if view == "top":
        els.append(("path", "arr", "heading", {}))
        for k in range(max_people):
            els.append(("circle", "pdisc", "p-disc-%d" % k, {}))
            els.append(("line", "pface", "p-face-%d" % k, {}))
            els.append(("text", "plab", "p-lab-%d" % k, {"text-anchor": "middle"}))
            # the text of the label is fixed
    els.append(("path", "sb", "scale-bar", {}))
    els.append(("text", "mu", "scale", {"y": str(H - 12)}))
    return els


def view_svg(view, F, mode, room, trail, names, far_of, max_people, aria, uid=""):
    """The svg of one view at one instant (with the keys of its elements, so that the script can set them again)."""
    sc = scene(view, F, mode, room, trail, names)
    legs = [(nm, far_of(view, nm)) for nm in names]
    o = ['<svg class="view" data-view="%s" viewBox="0 0 %d %d" role="img" aria-label="%s">' % (view, W, H, esc(aria)),
         '<defs><clipPath id="clip-%s%s"><rect width="%d" height="%d" rx="8"/></clipPath></defs>' % (uid, view, W, H),
         '<rect class="panel" width="%d" height="%d" rx="8"/>' % (W, H),
         '<g clip-path="url(#clip-%s%s)">' % (uid, view)]
    used = set()
    for tag, cls, key, static in elements(view, legs, max_people, F.get("sensed") is not None):
        if key == "scale-bar":          # the bar and its words are one entry of the scene
            at = dict(static, d=sc["scale"]["d"])
            used.add("scale")
            o.append('<path class="sb" data-e="scale-bar" d="%s"/>' % at["d"])
            continue
        attrs = dict(static)
        text = None
        if key == "scale":
            a = sc["scale"]
            attrs.update({"x": a["x"]})
            text = a["#text"]
        elif key.startswith("p-lab-"):
            attrs.update(sc[key])
            text = "person"
            used.add(key)
        elif key in sc:
            used.add(key)
            for k, val in sc[key].items():
                if k == "#text":
                    text = val
                else:
                    attrs[k] = val
        else:
            used.add(key)
        s = "".join(' %s="%s"' % (k, esc(str(attrs[k]))) for k in sorted(attrs))
        if text is None:
            o.append('<%s class="%s" data-e="%s"%s/>' % (tag, cls, key, s))
        else:
            o.append('<%s class="%s" data-e="%s"%s>%s</%s>' % (tag, cls, key, s, esc(text), tag))
    missing = set(sc) - used
    assert not missing, "elements missing for %s: %s" % (view, sorted(missing))
    o.append("</g></svg>")
    return "".join(o)
