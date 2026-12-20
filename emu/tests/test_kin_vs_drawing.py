"""The core's forward kinematics against the design drawing (docs/drawing/geometry.py).

The drawing puts its origin on the floor; the core puts it at the height of the femur axes. Both are
brought to the core's frame by subtracting the height of the femur axes from the drawing's z.
"""
import math
import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "docs" / "drawing"))
import brodylib  # noqa: E402
import geometry  # noqa: E402

P = geometry.load_params()
LEGS = sorted(P["legs"], key=lambda s: s["number"])  # the order of the core's table


def pose_target(spec, reach, foot_z_above_floor):
    """Foot target in the drawing's frame: `reach` from the coxa axis along the mount direction."""
    sgn = 1.0 if spec["name"][0] == "L" else -1.0
    a = math.radians(spec["angle"])
    mx, my = spec["mount"]
    return (mx + reach * math.sin(a), my + sgn * reach * math.cos(a), foot_z_above_floor)


POSES = {
    "standing": (P["leg"]["foot_reach"], P["leg"]["femur_axis_height"], 0.0),
    "rest": (P["leg"]["rest_foot_reach"], P["leg"]["rest_femur_axis_height"], 0.0),
}


@pytest.mark.parametrize("pose", sorted(POSES))
@pytest.mark.parametrize("index", range(len(LEGS)), ids=[s["name"] for s in LEGS])
def test_fk_matches_drawing(pose, index):
    reach, axis_height, foot_z = POSES[pose]
    spec = LEGS[index]
    mount = (*spec["mount"], axis_height)
    pts, (yaw, femur, knee), _ = geometry.leg_joints(P, mount, pose_target(spec, reach, foot_z))

    # coxa angle: drawing's yaw is a heading from +x; convert to mount angle + coxa from the sideways axis
    heading_offset = 90.0 - spec["angle"] if spec["name"][0] == "L" else spec["angle"] - 90.0
    coxa = math.radians(yaw - heading_offset)
    coxa = (coxa + math.pi) % (2 * math.pi) - math.pi
    got = brodylib.leg_fk(index, [coxa, math.radians(femur), math.radians(knee)])

    assert abs(coxa) < 1e-6
    # drawing points: mount, femur axis, knee, foot
    for name, want in zip(("mount", "femur_axis", "tibia_axis", "foot"), pts):
        have = getattr(got, name).tuple()
        want = (want[0], want[1], want[2] - axis_height)
        assert math.dist(have, want) < 0.01, f"{spec['name']} {pose} {name}: core {have}, drawing {want}"
