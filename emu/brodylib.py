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
    _declare_body(lib)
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


# --- the posture sequences of the core (core/include/brody/posture.h) ----------------------------------

def sequence_duration(lib=None):
    lib = lib or load()
    lib.brody_sequence_duration.restype = ctypes.c_float
    lib.brody_sequence_duration.argtypes = []
    return lib.brody_sequence_duration()


def sequence_goals(u, lib=None):
    """The 24 joint angles (rad, index 3 * leg + joint) at time u of the standing-up sequence: u = 0 is the rest
    pose, u = sequence_duration() the standing pose."""
    lib = lib or load()
    lib.brody_sequence_goals.restype = ctypes.c_int
    lib.brody_sequence_goals.argtypes = [ctypes.c_float, ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float)]
    q = (ctypes.c_float * 24)()
    assert lib.brody_sequence_goals(u, q, None) == 0
    return list(q)


def servo_steps(angles, lib=None):
    """Servo number -> step for 24 joint angles (the servo number of brody_legs[] in params.h order, as in model.json)."""
    lib = lib or load()
    from model import load as load_model
    legs = load_model()["legs"]
    return {leg["servos"][j]: lib.brody_servo_step_from_angle(i, j, angles[3 * i + j])
            for i, leg in enumerate(legs) for j in range(3)}


# --- the body (body/include/brody/body.h) --------------------------------------------------------------

# brody_state
(STATE_REST, STATE_STANDING_UP, STATE_STANDING, STATE_WALKING, STATE_SITTING_DOWN, STATE_FAULT) = range(6)
STATE_NAMES = ["rest", "standing up", "standing", "walking", "sitting down", "fault"]
# brody_msg_in_kind
MSG_NONE, MSG_HELLO, MSG_STAND, MSG_SIT, MSG_TWIST, MSG_POSE, MSG_STOP = range(7)
# brody_msg_out_kind
MSG_STATE, MSG_TELEMETRY, MSG_EVENT = 1, 2, 3
# brody_report
(REPORT_NONE, REPORT_STAND_REFUSED, REPORT_SIT_REFUSED, REPORT_POSE_REFUSED, REPORT_EDGE, REPORT_IDLE_TIMEOUT,
 REPORT_LINK_LOST, REPORT_BATTERY_LOW, REPORT_SERVO_FAULT, REPORT_BUS_FAULT, REPORT_TIPPED, REPORT_IMU_STALE,
 REPORT_FOOT_NO_FLOOR, REPORT_LEVEL_LIMIT) = range(14)
REPORT_NAMES = ["none", "stand_refused", "sit_refused", "pose_refused", "edge", "idle_timeout", "link_lost",
                "battery_low", "servo_fault", "bus_fault", "tipped", "imu_stale", "foot_no_floor", "level_limit"]


class MsgIn(ctypes.Structure):
    _fields_ = [("kind", ctypes.c_int), ("version", ctypes.c_int),
                ("vx_m_s", ctypes.c_float), ("vy_m_s", ctypes.c_float), ("wz_rad_s", ctypes.c_float),
                ("z_m", ctypes.c_float), ("roll_rad", ctypes.c_float), ("pitch_rad", ctypes.c_float),
                ("yaw_rad", ctypes.c_float)]


class MsgOut(ctypes.Structure):
    _fields_ = [("kind", ctypes.c_int), ("time_us", ctypes.c_uint64),
                ("state", ctypes.c_int), ("moving", ctypes.c_int), ("fault", ctypes.c_int),
                ("voltage_v", ctypes.c_float), ("hottest_c", ctypes.c_float), ("hottest_servo", ctypes.c_int),
                ("contact", ctypes.c_uint8 * 8), ("load", ctypes.c_int16 * 8),
                ("cycle_us", ctypes.c_uint32 * 2), ("failed_packets", ctypes.c_uint32 * 2),
                ("overruns", ctypes.c_uint32),
                ("sensors", ctypes.c_uint8), ("pressure_kpa", ctypes.c_float * 8),
                ("foot_touch", ctypes.c_uint8 * 8), ("foot_trusted", ctypes.c_uint8 * 8),
                ("foot_saturated", ctypes.c_uint8 * 8),
                ("cop_x_mm", ctypes.c_float), ("cop_y_mm", ctypes.c_float), ("cop_valid", ctypes.c_int),
                ("roll_sensed_rad", ctypes.c_float), ("pitch_sensed_rad", ctypes.c_float),
                ("feet_age_us", ctypes.c_uint32), ("imu_age_us", ctypes.c_uint32),
                ("event", ctypes.c_int), ("servo", ctypes.c_int), ("bus", ctypes.c_int)]


class LegsStatus(ctypes.Structure):
    _fields_ = [("state", ctypes.c_int), ("moving", ctypes.c_int), ("torque", ctypes.c_int), ("power", ctypes.c_int),
                ("fault", ctypes.c_int), ("report_seq", ctypes.c_uint32), ("report", ctypes.c_int),
                ("report_servo", ctypes.c_int), ("report_bus", ctypes.c_int),
                ("voltage_v", ctypes.c_float), ("hottest_c", ctypes.c_float), ("hottest_servo", ctypes.c_int),
                ("contact", ctypes.c_uint8 * 8), ("load", ctypes.c_int16 * 8),
                ("cycle_us", ctypes.c_uint32 * 2), ("failed_packets", ctypes.c_uint32 * 2),
                ("overruns", ctypes.c_uint32), ("cycles", ctypes.c_uint32), ("air_mask", ctypes.c_uint)]


class Sense(ctypes.Structure):
    """brody_sense: the latest readings of the senses and their time."""
    _fields_ = [("foot_time_us", ctypes.c_uint64), ("imu_time_us", ctypes.c_uint64),
                ("foot_counts", ctypes.c_int32 * 8), ("foot_seq", ctypes.c_uint32), ("imu_seq", ctypes.c_uint32),
                ("roll_rad", ctypes.c_float), ("pitch_rad", ctypes.c_float), ("yaw_rad", ctypes.c_float),
                ("rate_rad_s", ctypes.c_float * 3), ("gravity", ctypes.c_float * 3)]


class SensesStatus(ctypes.Structure):
    """brody_senses_status: what the body makes of the senses."""
    _fields_ = [("have", ctypes.c_uint8), ("pressure_kpa", ctypes.c_float * 8),
                ("touch", ctypes.c_uint8 * 8), ("trusted", ctypes.c_uint8 * 8), ("saturated", ctypes.c_uint8 * 8),
                ("zeroed", ctypes.c_uint8 * 8),
                ("cop_x_mm", ctypes.c_float), ("cop_y_mm", ctypes.c_float), ("cop_valid", ctypes.c_int),
                ("roll_rad", ctypes.c_float), ("pitch_rad", ctypes.c_float),
                ("feet_age_us", ctypes.c_uint32), ("imu_age_us", ctypes.c_uint32)]


_BUS_SEND = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_int, ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t)
_BUS_RECV = ctypes.CFUNCTYPE(ctypes.c_size_t, ctypes.c_void_p, ctypes.c_int, ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t)
_NOW_US = ctypes.CFUNCTYPE(ctypes.c_uint64, ctypes.c_void_p)
_POWER = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_int)
_SEND = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.POINTER(MsgOut))
_SENSE = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.POINTER(Sense))


class Machine(ctypes.Structure):
    """brody_machine: the five functions the body asks of its machine, and `sense`, which may be null."""
    _fields_ = [("user", ctypes.c_void_p), ("bus_send", _BUS_SEND), ("bus_recv", _BUS_RECV),
                ("now_us", _NOW_US), ("power", _POWER), ("send", _SEND), ("sense", _SENSE)]


def _declare_body(lib):
    vp, sz, u64 = ctypes.c_void_p, ctypes.c_size_t, ctypes.c_uint64
    for name, res, args in (
            ("brody_body_size", sz, []),
            ("brody_body_init", None, [vp, ctypes.POINTER(Machine)]),
            ("brody_body_push", ctypes.c_int, [vp, ctypes.POINTER(MsgIn)]),
            ("brody_body_run", u64, [vp]),
            ("brody_body_status", ctypes.POINTER(LegsStatus), [vp]),
            ("brody_body_senses", ctypes.POINTER(SensesStatus), [vp])):
        fn = getattr(lib, name)
        fn.restype, fn.argtypes = res, args


class Body:
    """The C body (body/) with its machine given as Python callables:
    bus_send(bus, bytes), bus_recv(bus, max) -> bytes, now_us() -> int, power(on), send(MsgOut), and
    sense(Sense) (fills the structure; None for a machine with no sensors, the function is then null)."""

    def __init__(self, bus_send, bus_recv, now_us, power, send, lib=None, sense=None):
        self.lib = lib or load()
        size = self.lib.brody_body_size()
        self._mem = (ctypes.c_uint64 * ((size + 7) // 8))()
        self.ptr = ctypes.cast(self._mem, ctypes.c_void_p)

        def c_send(_u, bus, data, n):
            bus_send(bus, ctypes.string_at(data, n))

        def c_recv(_u, bus, out, mx):
            got = bus_recv(bus, mx)
            ctypes.memmove(out, got, len(got))
            return len(got)

        self._cb = (_BUS_SEND(c_send), _BUS_RECV(c_recv), _NOW_US(lambda _u: now_us()),
                    _POWER(lambda _u, on: power(on)), _SEND(lambda _u, m: send(m.contents)))
        if sense is not None:
            self._cb += (_SENSE(lambda _u, out: sense(out.contents)),)
        else:
            self._cb += (_SENSE(),)   # a null function pointer
        self._machine = Machine(None, *self._cb)
        self.lib.brody_body_init(self.ptr, ctypes.byref(self._machine))

    def push(self, kind, **fields):
        msg = MsgIn(kind=kind, **fields)
        return self.lib.brody_body_push(self.ptr, ctypes.byref(msg))

    def run(self):
        """Run what can be run now; returns the time (us) at which the body wants to be called next."""
        return self.lib.brody_body_run(self.ptr)

    def status(self):
        return self.lib.brody_body_status(self.ptr).contents

    def set_gait(self, wave):
        """Choose the gait of the core: the wave if `wave`, else the tetrapod (the default); allowed at rest and while
        standing. Returns True if it was taken. For tests: no message of the link does this yet. The core sits
        in the body after the machine and the pointer to it (brody_body, brody_legs_loop)."""
        core = ctypes.c_void_p(self.ptr.value + ctypes.sizeof(Machine) + ctypes.sizeof(ctypes.c_void_p))
        fn = self.lib.brody_core_set_gait
        fn.restype, fn.argtypes = ctypes.c_int, [ctypes.c_void_p, ctypes.c_int]
        return bool(fn(core, 1 if wave else 0))

    def senses(self):
        """What the body makes of the senses (SensesStatus), live: it changes at the next run."""
        return self.lib.brody_body_senses(self.ptr).contents
