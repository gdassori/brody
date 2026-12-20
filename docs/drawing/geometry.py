"""Geometry of the robot, shared by the drawings (standard library only).

Everything is computed from params/robot.toml. Frame: x forward, y left, z up, origin at the
centre of the body on the floor; lengths in millimetres.
Reusable pieces: load_params, make_legs, planar_ik, leg_joints, body_geometry, projections.
"""
import math
import tomllib
from pathlib import Path

# ---------------------------------------------------------------- geometry (mm)
ROOT = Path(__file__).resolve().parents[2]
DEFAULT_PARAMS = ROOT / "params" / "robot.toml"
STANCE = {"L1", "R2", "L3", "R4"}  # the four feet on the floor in this pose
COM_SHIFT = 8.0
AZ, EL = math.radians(35), math.radians(30)  # oblique view: azimuth, elevation


def load_params(path=DEFAULT_PARAMS):
    with open(path, "rb") as f:
        return tomllib.load(f)


def make_legs(P, stance=STANCE):
    """Legs with mount (on the coxa axis, at femur axis height) and the foot target of this pose."""
    leg = P["leg"]
    legs = []
    for spec in sorted(P["legs"], key=lambda q: (q["name"][0], q["name"][1])):
        name = spec["name"]
        sgn = 1.0 if name[0] == "L" else -1.0
        a = math.radians(spec["angle"])
        d = (math.sin(a), sgn * math.cos(a))
        mx, my = spec["mount"]
        fx, fy = mx + leg["foot_reach"] * d[0], my + leg["foot_reach"] * d[1]
        if name in stance:
            tgt = (fx, fy, 0.0)
        else:
            tgt = (fx + leg["step_length"] / 2, fy, leg["foot_lift"])
        legs.append(dict(name=name, side=name[0], mount=(mx, my, leg["femur_axis_height"]),
                         target=tgt, stance=name in stance))
    return legs


def planar_ik(femur, tibia, r, dz):
    """Two-link solution in a vertical plane, knee up. r: horizontal distance from the femur axis to
    the foot, dz: height of the foot above the femur axis (negative when below).
    Returns (femur angle above horizontal, tibia angle from the line of the femur), in radians."""
    dist = math.hypot(r, dz)
    assert abs(femur - tibia) < dist < femur + tibia, "unreachable target (r=%g, dz=%g)" % (r, dz)
    c2 = (dist ** 2 - femur ** 2 - tibia ** 2) / (2 * femur * tibia)
    q2 = -math.acos(max(-1.0, min(1.0, c2)))  # negative: the knee bends upward
    t1 = math.atan2(dz, r) - math.atan2(tibia * math.sin(q2), femur + tibia * math.cos(q2))
    return t1, q2


def leg_joints(P, mount, target):
    """Joint positions for a foot target. Returns ([mount, femur axis, knee, foot],
    (yaw, femur, knee) angles in degrees, error of the foot in mm)."""
    L = P["leg"]
    coxa, femur, tibia = L["coxa"], L["femur"], L["tibia"]
    mx, my, mz = mount
    tx, ty, tz = target
    yaw = math.atan2(ty - my, tx - mx)
    r = math.hypot(tx - mx, ty - my) - coxa
    dz = tz - mz
    t1, q2 = planar_ik(femur, tibia, r, dz)
    cy, sy_ = math.cos(yaw), math.sin(yaw)

    def at(rad, z):
        return (mx + (coxa + rad) * cy, my + (coxa + rad) * sy_, z)

    hip = at(0.0, mz)
    knee = at(femur * math.cos(t1), mz + femur * math.sin(t1))
    foot = at(femur * math.cos(t1) + tibia * math.cos(t1 + q2),
              mz + femur * math.sin(t1) + tibia * math.sin(t1 + q2))
    err = math.dist(foot, target)
    assert err < 0.01, "foot mismatch: %g" % err
    return [mount, hip, knee, foot], (math.degrees(yaw), math.degrees(t1), math.degrees(q2)), err


def solve(P, leg):
    leg["pts"], leg["angles"], leg["err"] = leg_joints(P, leg["mount"], leg["target"])
    return leg


def body_geometry(P):
    b, h = P["body"], P["head"]
    z0 = b["underside_standing"]
    t = b["plate_thickness"]
    z1 = z0 + t + b["plate_gap"]  # underside of the upper plate
    return dict(hx=b["length"] / 2, hy=b["width"] / 2, lower=(z0, z0 + t), upper=(z1, z1 + t),
                head_x=h["x"], head_r=h["diameter"] / 2, head_z=(z1 + t, z1 + t + h["height"]))


def proj_top(p):  # from above, forward is up
    return (-p[1], p[0])


def proj_plan(p):  # plan view of a drawing: forward to the right, left of the robot up
    return (p[0], p[1])


def proj_side(p):  # seen from the robot's right, forward to the right
    return (p[0], p[2])


def proj_front(p):  # seen from the front
    return (p[1], p[2])


def proj_obl(p):  # axonometric
    u = -math.sin(AZ) * p[0] + math.cos(AZ) * p[1]
    v = (-math.sin(EL) * math.cos(AZ) * p[0] - math.sin(EL) * math.sin(AZ) * p[1] + math.cos(EL) * p[2])
    return (u, v)


def hull(points):
    pts = sorted(set(points))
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
    return lo[:-1] + up[:-1]  # counter-clockwise


def margin(poly, c):
    best, foot = None, None
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        ex, ey = b[0] - a[0], b[1] - a[1]
        cr = ex * (c[1] - a[1]) - ey * (c[0] - a[0])
        assert cr > 0, "centre of mass outside the support polygon"
        el = math.hypot(ex, ey)
        d = cr / el
        if best is None or d < best:
            t = ((c[0] - a[0]) * ex + (c[1] - a[1]) * ey) / el ** 2
            best, foot = d, (a[0] + t * ex, a[1] + t * ey)
    return best, foot




def servo_number(P, name, joint):
    """Servo number = 10 x leg number + joint (1 coxa, 2 femur, 3 tibia)."""
    num = [q["number"] for q in P["legs"] if q["name"] == name][0]
    return 10 * num + {"coxa": 1, "femur": 2, "tibia": 3}[joint]


def travel(P, joint):
    return tuple(P["limits"][joint])


def component_boxes(P):
    """Each component as a box: (key, name, level, shape, (x0, x1), (y0, y1), (z0, z1), placeholder)."""
    b = body_geometry(P)
    out = []
    for c in P["components"]:
        cx, cy = c["at"]
        sx, sy, sz = c["size"]
        z0 = b["upper"][1] if c["level"] == "top" else b["lower"][1]
        out.append(dict(key=c["key"], name=c["name"], level=c["level"], shape=c["shape"],
                        x=(cx - sx / 2, cx + sx / 2), y=(cy - sy / 2, cy + sy / 2), z=(z0, z0 + sz),
                        placeholder=c["size_from"].startswith("placeholder")))
    return out
