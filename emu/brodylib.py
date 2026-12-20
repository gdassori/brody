"""The C libraries of the robot (core, bus, body) loaded into Python.

The emulator runs the real C code through this module: one shared library
built from the sources of the three libraries (`make -C emu shared`).
"""
import ctypes
import pathlib

ROOT = pathlib.Path(__file__).resolve().parent.parent
LIB_PATH = ROOT / "build" / "libbrody.so"


def load(path=None):
    """Load the shared library; raise a clear error if it is not built."""
    path = pathlib.Path(path) if path else LIB_PATH
    if not path.exists():
        raise FileNotFoundError(
            f"{path} not found: build it with `make -C emu shared` (or `make check`)"
        )
    lib = ctypes.CDLL(str(path))
    for name in ("core", "bus", "body"):
        fn = getattr(lib, f"brody_{name}_version")
        fn.restype = ctypes.c_char_p
        fn.argtypes = []
    _declare_kin(lib)
    return lib


class Vec3(ctypes.Structure):
    _fields_ = [("x", ctypes.c_float), ("y", ctypes.c_float), ("z", ctypes.c_float)]

    def tuple(self):
        return (self.x, self.y, self.z)


class LegPoints(ctypes.Structure):
    """brody_leg_points: points of a leg in the body frame (z = 0 at the femur axes)."""
    _fields_ = [("mount", Vec3), ("femur_axis", Vec3), ("tibia_axis", Vec3), ("foot", Vec3)]


Angles = ctypes.c_float * 3

# brody_kin_status
KIN_OK, KIN_BAD_INPUT, KIN_TOO_FAR, KIN_TOO_NEAR, KIN_COXA_LIMIT, KIN_FEMUR_LIMIT, KIN_TIBIA_LIMIT = range(7)


def _declare_kin(lib):
    lib.brody_leg_fk.restype = ctypes.c_int
    lib.brody_leg_fk.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_float), ctypes.POINTER(LegPoints)]
    lib.brody_leg_ik.restype = ctypes.c_int
    lib.brody_leg_ik.argtypes = [ctypes.c_int, ctypes.POINTER(Vec3), ctypes.POINTER(ctypes.c_float)]
    lib.brody_leg_within_limits.restype = ctypes.c_int
    lib.brody_leg_within_limits.argtypes = [ctypes.POINTER(ctypes.c_float)]
    lib.brody_leg_clamp.restype = None
    lib.brody_leg_clamp.argtypes = [ctypes.POINTER(ctypes.c_float)]
    lib.brody_servo_step_from_angle.restype = ctypes.c_int
    lib.brody_servo_step_from_angle.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_float]
    lib.brody_servo_angle_from_step.restype = ctypes.c_float
    lib.brody_servo_angle_from_step.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int]


def leg_fk(leg, angles, lib=None):
    """Forward kinematics of core leg index `leg` (order of the generated header, by servo number):
    returns the LegPoints in the body frame, or raises ValueError with the status code."""
    lib = lib or load()
    out = LegPoints()
    st = lib.brody_leg_fk(leg, Angles(*angles), ctypes.byref(out))
    if st != KIN_OK:
        raise ValueError(f"brody_leg_fk status {st}")
    return out


def versions(lib=None):
    """The version strings of core, bus and body."""
    lib = lib or load()
    return {n: getattr(lib, f"brody_{n}_version")().decode() for n in ("core", "bus", "body")}
