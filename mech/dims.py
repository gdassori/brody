"""The numbers of the leg: mech/dims.toml (mechanical) and params/robot.toml (lengths, travel, masses).
The environment variables BRODY_DIMS and BRODY_PARAMS name other copies of the two files (for trying a change).

Frame of the leg ("leg frame"): x outward from the coxa axis, y along the axes of femur and tibia, z up. The coxa axis
is vertical through x = y = 0. The femur axis is at x = coxa, z = 0, along y. Joint angles as in docs/hardware.md:
femur 0 = horizontal, + up; tibia measured from the line of the femur, negative = folded down.
"""
import math
import os
import tomllib
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
DIMS = Path(os.environ.get("BRODY_DIMS", HERE / "dims.toml"))
PARAMS = Path(os.environ.get("BRODY_PARAMS", ROOT / "params" / "robot.toml"))


def _flat(d, prefix=""):
    """{'servo.length': {...}} from nested tables whose leaves have a 'v' key."""
    out = {}
    for k, v in d.items():
        if isinstance(v, dict) and "v" in v:
            out[prefix + k] = v
        elif isinstance(v, dict):
            out.update(_flat(v, prefix + k + "."))
    return out


class Dims:
    def __init__(self, dims_path=DIMS, params_path=PARAMS):
        with open(dims_path, "rb") as f:
            self.entries = _flat(tomllib.load(f))
        with open(params_path, "rb") as f:
            self.params = tomllib.load(f)
        p = self.params
        self.coxa = float(p["leg"]["coxa"])
        self.femur = float(p["leg"]["femur"])
        self.tibia = float(p["leg"]["tibia"])
        self.limits = {k: [float(a) for a in p["limits"][k]] for k in ("coxa", "femur", "tibia")}
        self.mass_estimate = {k: float(p["mass"][k]) - float(p["servo"]["mass"]) for k in ("coxa", "femur", "tibia")}
        self.servo_mass = float(p["servo"]["mass"])

    def __call__(self, key):
        return self.entries[key]["v"]

    def estimates(self):
        return sorted(k for k, e in self.entries.items() if e["kind"] == "estimate")

    def bulb(self, size):
        return {k: self("bulb.%s.%s" % (size, k)) for k in ("d", "neck_out", "neck_in", "neck_len", "wall")}

    def bulbs(self):
        return sorted({k.split(".")[1] for k in self.entries if k.startswith("bulb.")}, key=lambda s: float(s[:-2]))


def planar_ik(d, foot_x, foot_z):
    """Femur and tibia angles (degrees, the convention above) for a foot at (foot_x, foot_z) from the femur axis;
    the knee up (femur higher than the line to the foot)."""
    r = math.hypot(foot_x, foot_z)
    a, b = d.femur, d.tibia
    if r > a + b or r < abs(a - b):
        raise ValueError("foot out of reach")
    base = math.atan2(foot_z, foot_x)
    inner = math.acos((a * a + r * r - b * b) / (2 * a * r))
    phi = base + inner
    kx, kz = a * math.cos(phi), a * math.sin(phi)
    alpha = math.atan2(foot_z - kz, foot_x - kx)
    return math.degrees(phi), math.degrees(alpha - phi)


def poses(d):
    """The named poses of the leg: {name: (femur, tibia)} in degrees (coxa 0)."""
    p = d.params
    fh = float(p["leg"]["femur_axis_height"])
    reach = float(p["leg"]["foot_reach"]) - d.coxa
    out = {"standing": planar_ik(d, reach, -fh)}
    rh = float(p["leg"]["rest_femur_axis_height"])
    out["rest"] = planar_ik(d, float(p["leg"]["rest_foot_reach"]) - d.coxa, -rh)
    f, t = d.limits["femur"], d.limits["tibia"]
    for i, (a, b) in enumerate([(f[0], t[0]), (f[0], t[1]), (f[1], t[0]), (f[1], t[1])]):
        out["corner%d" % (i + 1)] = (a, b)
    # the middle of each edge of the travel
    fm, tm = sum(f) / 2, sum(t) / 2
    for i, (a, b) in enumerate([(f[0], tm), (f[1], tm), (fm, t[0]), (fm, t[1])]):
        out["edge%d" % (i + 1)] = (a, b)
    return out
