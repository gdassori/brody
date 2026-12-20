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
    _declare_bus(lib)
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


# --- the driver of the servo bus (bus/include/brody/bus.h) -------------------------------------------

# brody_bus_err
(BUS_OK, BUS_ERR_BUSY, BUS_ERR_BAD_ARGS, BUS_ERR_TIMEOUT, BUS_ERR_BAD_CHECKSUM, BUS_ERR_SHORT,
 BUS_ERR_WRONG_ID, BUS_ERR_FRAMING, BUS_ERR_SERVO) = range(9)
BUS_ERR_NAMES = ["OK", "BUSY", "BAD_ARGS", "TIMEOUT", "BAD_CHECKSUM", "SHORT", "WRONG_ID", "FRAMING", "SERVO"]
# brody_bus_state
BUS_IDLE, BUS_BUSY, BUS_DONE, BUS_FAILED = range(4)
BUS_MAX_SERVOS = 16
BUS_MAX_DATA = 32


class BusConfig(ctypes.Structure):
    _fields_ = [("baud", ctypes.c_uint32), ("answer_delay_us", ctypes.c_uint32),
                ("margin_us", ctypes.c_uint32), ("recover_us", ctypes.c_uint32), ("echo", ctypes.c_uint8)]


class Goal(ctypes.Structure):
    _fields_ = [("acceleration", ctypes.c_uint8), ("position", ctypes.c_int16),
                ("time", ctypes.c_uint16), ("speed", ctypes.c_uint16)]


class ServoState(ctypes.Structure):
    _fields_ = [("position", ctypes.c_int16), ("speed", ctypes.c_int16), ("load", ctypes.c_int16),
                ("voltage", ctypes.c_uint8), ("temperature", ctypes.c_uint8)]

    def tuple(self):
        return (self.position, self.speed, self.load, self.voltage, self.temperature)


def _declare_bus(lib):
    vp, u8, u64, sz = ctypes.c_void_p, ctypes.c_uint8, ctypes.c_uint64, ctypes.c_size_t
    pu8 = ctypes.POINTER(ctypes.c_uint8)
    sigs = {
        "brody_bus_size": (sz, []),
        "brody_bus_init": (ctypes.c_int, [vp, ctypes.POINTER(BusConfig)]),
        "brody_bus_ping": (ctypes.c_int, [vp, u8, u64]),
        "brody_bus_read": (ctypes.c_int, [vp, u8, u8, u8, u64]),
        "brody_bus_write": (ctypes.c_int, [vp, u8, u8, pu8, u8, u64]),
        "brody_bus_sync_write": (ctypes.c_int, [vp, u8, u8, pu8, pu8, u8, u64]),
        "brody_bus_sync_read": (ctypes.c_int, [vp, u8, u8, pu8, u8, u64]),
        "brody_bus_tx_take": (sz, [vp, pu8, sz, u64]),
        "brody_bus_rx": (None, [vp, pu8, sz, u64]),
        "brody_bus_poll": (ctypes.c_int, [vp, u64]),
        "brody_bus_deadline": (u64, [vp]),
        "brody_bus_next_poll": (u64, [vp]),
        "brody_bus_error": (ctypes.c_int, [vp]),
        "brody_bus_result_count": (sz, [vp]),
        "brody_bus_result_status": (ctypes.c_int, [vp, sz]),
        "brody_bus_result_servo_error": (u8, [vp, sz]),
        "brody_bus_result_data": (ctypes.c_void_p, [vp, sz, ctypes.POINTER(sz)]),
        "brody_bus_write_goals": (ctypes.c_int, [vp, pu8, ctypes.POINTER(Goal), u8, u64]),
        "brody_bus_read_states": (ctypes.c_int, [vp, pu8, u8, u64]),
        "brody_bus_get_state": (ctypes.c_int, [vp, sz, ctypes.POINTER(ServoState)]),
    }
    for name, (res, args) in sigs.items():
        fn = getattr(lib, name)
        fn.restype, fn.argtypes = res, args


def _u8(data):
    data = bytes(data)
    return (ctypes.c_uint8 * max(len(data), 1)).from_buffer_copy(data or b"\0")


class Bus:
    """One `brody_bus` of the C driver. It does no input or output: a pump (see the tests) moves its
    bytes to a wire. Every call that has a time takes `now` in microseconds."""

    def __init__(self, baud=1000000, answer_delay_us=300, margin_us=500, recover_us=1200, echo=0, lib=None):
        self.lib = lib or load()
        size = self.lib.brody_bus_size()
        self._mem = (ctypes.c_uint64 * ((size + 7) // 8))()  # 8-byte aligned, as the C struct needs
        self.ptr = ctypes.cast(self._mem, ctypes.c_void_p)
        cfg = BusConfig(baud, answer_delay_us, margin_us, recover_us, echo)
        assert self.lib.brody_bus_init(self.ptr, ctypes.byref(cfg)) == BUS_OK

    def ping(self, now, sid):
        return self.lib.brody_bus_ping(self.ptr, sid, now)

    def read(self, now, sid, addr, length):
        return self.lib.brody_bus_read(self.ptr, sid, addr, length, now)

    def write(self, now, sid, addr, data):
        return self.lib.brody_bus_write(self.ptr, sid, addr, _u8(data), len(data), now)

    def sync_write(self, now, addr, length, ids, rows):
        """rows: one bytes of `length` for each id."""
        return self.lib.brody_bus_sync_write(self.ptr, addr, length, _u8(ids), _u8(b"".join(rows)), len(ids), now)

    def sync_read(self, now, addr, length, ids):
        return self.lib.brody_bus_sync_read(self.ptr, addr, length, _u8(ids), len(ids), now)

    def write_goals(self, now, ids, goals):
        """goals: (acceleration, position, time, speed) for each id."""
        arr = (Goal * len(ids))(*[Goal(*g) for g in goals])
        return self.lib.brody_bus_write_goals(self.ptr, _u8(ids), arr, len(ids), now)

    def read_states(self, now, ids):
        return self.lib.brody_bus_read_states(self.ptr, _u8(ids), len(ids), now)

    def tx_take(self, now, limit=512):
        buf = (ctypes.c_uint8 * limit)()
        n = self.lib.brody_bus_tx_take(self.ptr, buf, limit, now)
        return bytes(buf[:n])

    def rx(self, now, data):
        if data:
            self.lib.brody_bus_rx(self.ptr, _u8(data), len(data), now)

    def poll(self, now):
        return self.lib.brody_bus_poll(self.ptr, now)

    def deadline(self):
        return self.lib.brody_bus_deadline(self.ptr)

    def next_poll(self):
        return self.lib.brody_bus_next_poll(self.ptr)

    def error(self):
        return self.lib.brody_bus_error(self.ptr)

    def count(self):
        return self.lib.brody_bus_result_count(self.ptr)

    def status(self, i):
        return self.lib.brody_bus_result_status(self.ptr, i)

    def statuses(self):
        return [self.status(i) for i in range(self.count())]

    def servo_error(self, i):
        return self.lib.brody_bus_result_servo_error(self.ptr, i)

    def data(self, i):
        n = ctypes.c_size_t(0)
        p = self.lib.brody_bus_result_data(self.ptr, i, ctypes.byref(n))
        return ctypes.string_at(p, n.value) if p else b""

    def state(self, i):
        """(status, ServoState or None) of servo i after read_states()."""
        out = ServoState()
        st = self.lib.brody_bus_get_state(self.ptr, i, ctypes.byref(out))
        return st, (out if st in (BUS_OK, BUS_ERR_SERVO) else None)
