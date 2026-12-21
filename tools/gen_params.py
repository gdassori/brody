#!/usr/bin/env python3
"""Generate the C header of the core and the model of the emulator from params/robot.toml.

    gen_params.py                         write core/include/brody/params.h and emu/model.json
    gen_params.py --check                 exit 0 if the committed files are what would be written
    gen_params.py --params F --out-dir D  read F, write the two files under D (for tests)

Standard library only. The same input always gives the same bytes.
"""
import argparse
import hashlib
import json
import math
import sys
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PARAMS = ROOT / "params" / "robot.toml"
HEADER = Path("core/include/brody/params.h")
MODEL = Path("emu/model.json")

JOINTS = ("coxa", "femur", "tibia")


class ParamError(Exception):
    pass


# ---- validation: every message names the key -------------------------------------------------

def _get(d, path):
    cur = d
    for i, k in enumerate(path):
        if not isinstance(cur, dict) or k not in cur:
            raise ParamError("missing key: %s" % ".".join(path[: i + 1]))
        cur = cur[k]
    return cur


def _num(d, path, positive=False, nonneg=False):
    v = _get(d, path)
    name = ".".join(path)
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ParamError("%s: not a number: %r" % (name, v))
    if positive and v <= 0:
        raise ParamError("%s: must be positive, found %s" % (name, v))
    if nonneg and v < 0:
        raise ParamError("%s: must not be negative, found %s" % (name, v))
    return float(v)


def _pair(v, name):
    if (not isinstance(v, list) or len(v) != 2
            or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in v)):
        raise ParamError("%s: expected a pair of numbers, found %r" % (name, v))
    return [float(x) for x in v]


def validate(p):
    for k in ("length", "width", "plate_thickness", "plate_gap"):
        _num(p, ("body", k), positive=True)
    for k in ("underside_standing", "underside_rest"):
        _num(p, ("body", k), nonneg=True)
    for k in ("coxa", "femur", "tibia", "femur_axis_height", "foot_reach", "foot_lift",
              "step_length", "rest_foot_reach"):
        _num(p, ("leg", k), positive=True)
    _num(p, ("leg", "rest_femur_axis_height"), nonneg=True)
    for j in JOINTS:
        lo, hi = _pair(_get(p, ("limits", j)), "limits." + j)
        if lo > hi:
            raise ParamError("limits.%s: min %s is above max %s" % (j, lo, hi))
    for k in ("size",):
        v = _get(p, ("servo", k))
        if not isinstance(v, list) or len(v) != 3 or any(not isinstance(x, (int, float)) or x <= 0 for x in v):
            raise ParamError("servo.size: expected three positive numbers, found %r" % (v,))
    for k in ("mass", "steps_per_turn", "stall_torque_kgcm", "rated_torque_kgcm",
              "no_load_speed_s_per_60deg", "voltage_nominal", "voltage_min", "voltage_max",
              "current_stall", "current_limit", "current_limit_time", "overload_time",
              "temperature_limit", "thermal_capacity", "thermal_resistance",
              "winding_resistance"):
        _num(p, ("servo", k), positive=True)
    for k in ("current_no_load", "current_idle", "answer_delay_ms", "temperature_operating_max",
              "ambient_temperature"):
        _num(p, ("servo", k), nonneg=True)
    if _num(p, ("servo", "voltage_min")) > _num(p, ("servo", "voltage_max")):
        raise ParamError("servo.voltage_min is above servo.voltage_max")
    if not 0 < _num(p, ("servo", "overload_fraction")) <= 1:
        raise ParamError("servo.overload_fraction: must be in (0, 1], found %s" % p["servo"]["overload_fraction"])
    if int(p["servo"]["steps_per_turn"]) != p["servo"]["steps_per_turn"]:
        raise ParamError("servo.steps_per_turn: must be a whole number")
    zs = _num(p, ("servo", "zero_step"), nonneg=True)
    if zs != int(zs) or zs >= p["servo"]["steps_per_turn"]:
        raise ParamError("servo.zero_step: must be a whole number below steps_per_turn, found %s" % zs)
    _num(p, ("bus", "baud"), positive=True)
    _num(p, ("bus", "bits_per_byte"), positive=True)
    names = _get(p, ("bus", "names"))
    if (not isinstance(names, list) or not names or any(not isinstance(n, str) or not n for n in names)
            or len(set(names)) != len(names)):
        raise ParamError("bus.names: expected a list of distinct names, found %r" % (names,))
    _num(p, ("control", "period_ms"), positive=True)
    for k in ("engage_time_min", "lift_height", "lift_time", "move_time", "rise_time",
              "reverse_ramp_time", "pose_time_min", "idle_timeout"):
        _num(p, ("posture", k), positive=True)
    _num(p, ("posture", "belly_clearance_min"), nonneg=True)
    _num(p, ("posture", "stuck_foot_clearance"), nonneg=True)
    _num(p, ("posture", "stuck_foot_lift"), positive=True)
    if not 0 < _num(p, ("posture", "joint_speed_fraction")) <= 1:
        raise ParamError("posture.joint_speed_fraction: must be in (0, 1], found %s" % p["posture"]["joint_speed_fraction"])
    for k in ("tetrapod_cycle", "wave_cycle", "max_vx", "max_vy", "max_radial", "max_wz", "accel_lin", "accel_ang",
              "quick_stop_time"):
        _num(p, ("gait", k), positive=True)
    for k in ("tetrapod_swing_fraction", "wave_swing_fraction"):
        if not 0 < _num(p, ("gait", k)) < 0.5:
            raise ParamError("gait.%s: must be in (0, 0.5), found %s" % (k, p["gait"][k]))
    for k in ("twist_timeout", "link_timeout", "telemetry_period", "power_wake_time", "stand_wait_max",
              "bus_fault_cycles", "fault_clear_cycles", "battery_low_voltage", "battery_low_cycles", "contact_load", "bus_margin", "bus_recover"):
        _num(p, ("bodyctl", k), positive=True)
    for k in ("bus_fault_cycles", "fault_clear_cycles", "battery_low_cycles", "bus_margin", "bus_recover"):
        if p["bodyctl"][k] != int(p["bodyctl"][k]):
            raise ParamError("bodyctl.%s: must be a whole number, found %s" % (k, p["bodyctl"][k]))
    for k in ("range", "sample_rate", "adc_bits", "counts_per_kpa", "bulb_area", "leak_tau", "touch_on", "touch_off",
              "zero_delay", "zero_tau", "zero_refuse", "cop_min_sum", "distrust_time", "retrust_time"):
        _num(p, ("feet", k), positive=True)
    for k in ("noise", "offset", "drift"):
        _num(p, ("feet", k), nonneg=True)
    if not 0 <= _num(p, ("feet", "wall_share")) < 1:
        raise ParamError("feet.wall_share: must be in [0, 1), found %s" % p["feet"]["wall_share"])
    if not p["feet"]["touch_off"] < p["feet"]["touch_on"]:
        raise ParamError("feet.touch_off: must be below feet.touch_on")
    if p["feet"]["adc_bits"] != int(p["feet"]["adc_bits"]) or not 2 <= p["feet"]["adc_bits"] <= 31:
        raise ParamError("feet.adc_bits: must be a whole number from 2 to 31, found %s" % p["feet"]["adc_bits"])
    if p["feet"]["range"] * p["feet"]["counts_per_kpa"] > 2.0 ** (int(p["feet"]["adc_bits"]) - 1) - 1:
        raise ParamError("feet: range x counts_per_kpa does not fit in the counts of the converter")
    _num(p, ("imu", "sample_rate"), positive=True)
    for k in ("attitude_noise", "attitude_bias", "yaw_drift", "rate_noise", "rate_bias", "gravity_noise"):
        _num(p, ("imu", k), nonneg=True)
    for k in ("tipped_limit", "tipped_time", "tipped_clear_limit", "tipped_clear_time", "imu_stale_time", "feet_stale_time",
              "level_tolerance", "level_deadband", "level_gain", "level_rate", "level_max", "foot_no_floor_time"):
        _num(p, ("balance", k), positive=True)
    for k in ("tipped_limit", "tipped_clear_limit"):
        if not p["balance"][k] < 90:
            raise ParamError("balance.%s: must be below 90 degrees, found %s" % (k, p["balance"][k]))
    if not p["balance"]["tipped_clear_limit"] < p["balance"]["tipped_limit"]:
        raise ParamError("balance.tipped_clear_limit: must be below balance.tipped_limit")
    if not p["balance"]["level_deadband"] < p["balance"]["level_tolerance"]:
        raise ParamError("balance.level_deadband: must be below balance.level_tolerance")
    for k in ("feel_above", "feel_below", "feel_speed", "touch_gap", "height_time", "depth_dead", "seek_after", "seek_speed", "seek_max", "retry_lift", "untrusted_speed"):
        _num(p, ("reflex", k), positive=True)
    if not 0 < _num(p, ("reflex", "feel_xy_end")) <= 1:
        raise ParamError("reflex.feel_xy_end: must be in (0, 1], found %s" % p["reflex"]["feel_xy_end"])
    if not p["reflex"]["untrusted_speed"] <= 1:
        raise ParamError("reflex.untrusted_speed: must be at most 1, found %s" % p["reflex"]["untrusted_speed"])
    for k in ("touchdown", "retry_max"):
        if _num(p, ("reflex", k), nonneg=True) != int(p["reflex"][k]):
            raise ParamError("reflex.%s: must be a whole number, found %s" % (k, p["reflex"][k]))
    if p["reflex"]["touchdown"] not in (0, 1):
        raise ParamError("reflex.touchdown: must be 0 or 1, found %s" % p["reflex"]["touchdown"])
    for k in ("body", "coxa", "femur", "tibia"):
        _num(p, ("mass", k), positive=True)
    _num(p, ("head", "mass"), positive=True)

    legs = _get(p, ("legs",))
    if not isinstance(legs, list) or not legs:
        raise ParamError("legs: expected at least one [[legs]]")
    seen_n, seen_name = {}, {}
    for i, leg in enumerate(legs):
        where = "legs[%d]" % i
        for k in ("name", "number", "mount", "angle", "bus"):
            if k not in leg:
                raise ParamError("missing key: %s.%s" % (where, k))
        n = leg["number"]
        if isinstance(n, bool) or not isinstance(n, int) or not 1 <= n <= 25:
            raise ParamError("%s.number: expected a whole number from 1 to 25 (servo = 10 x leg + joint), found %r" % (where, n))
        if n in seen_n:
            raise ParamError("%s.number: %d is used twice (%s and %s)" % (where, n, seen_n[n], leg["name"]))
        seen_n[n] = leg["name"]
        if not isinstance(leg["name"], str) or not leg["name"] or leg["name"] in seen_name:
            raise ParamError("%s.name: expected a name not used before, found %r" % (where, leg["name"]))
        seen_name[leg["name"]] = True
        _pair(leg["mount"], where + ".mount")
        if not isinstance(leg["angle"], (int, float)) or isinstance(leg["angle"], bool) or not math.isfinite(leg["angle"]):
            raise ParamError("%s.angle: not a number: %r" % (where, leg["angle"]))
        sg = leg.get("servo_sign")
        if (not isinstance(sg, list) or len(sg) != 3
                or any(isinstance(x, bool) or not isinstance(x, int) or x not in (-1, 1) for x in sg)):
            raise ParamError("%s.servo_sign: expected three values, each 1 or -1, found %r" % (where, sg))
        if leg["bus"] not in names:
            raise ParamError("%s.bus: unknown bus %r (bus.names is %s)" % (where, leg["bus"], names))
    for k in ("key", "name", "level", "at", "size"):
        for i, c in enumerate(p.get("components", [])):
            if k not in c:
                raise ParamError("missing key: components[%d].%s" % (i, k))


# ---- derived data ----------------------------------------------------------------------------

def derive(p):
    """Servo numbers of each leg and of each bus; legs sorted by number."""
    legs = []
    for leg in sorted(p["legs"], key=lambda l: l["number"]):
        legs.append(dict(leg, servos=[10 * leg["number"] + j for j in (1, 2, 3)],
                         bus_index=p["bus"]["names"].index(leg["bus"])))
    buses = {n: sorted(s for l in legs if l["bus"] == n for s in l["servos"]) for n in p["bus"]["names"]}
    return legs, buses


# ---- the two outputs -------------------------------------------------------------------------

def f(x):
    """A C float literal of a double."""
    s = "%.9g" % x
    if s in ("-0", "0"):
        s = "0"
    if not any(c in s for c in ".en"):
        s += ".0"
    return s + "f"


def rad(deg):
    return f(math.radians(deg))


def header(p, legs):
    L = []
    w = L.append
    w("/* GENERATED by tools/gen_params.py from params/robot.toml: do not edit; run `make params`. */")
    w("#ifndef BRODY_PARAMS_H")
    w("#define BRODY_PARAMS_H")
    w("")
    w("/* Lengths in millimetres, angles in radians, masses in grams, time in milliseconds. */")
    w("")
    w("#define BRODY_LEG_COUNT %d" % len(legs))
    w("#define BRODY_JOINTS_PER_LEG 3")
    w("#define BRODY_SERVO_COUNT %d" % (3 * len(legs)))
    w("#define BRODY_BUS_COUNT %d" % len(p["bus"]["names"]))
    w("#define BRODY_SERVO_STEPS_PER_TURN %d" % p["servo"]["steps_per_turn"])
    w("#define BRODY_SERVO_ZERO_STEP %d" % p["servo"]["zero_step"])
    w("#define BRODY_BUS_BAUD %d" % p["bus"]["baud"])
    w("#define BRODY_CONTROL_PERIOD_MS %s" % f(p["control"]["period_ms"]))
    w("")
    w("enum { BRODY_JOINT_COXA, BRODY_JOINT_FEMUR, BRODY_JOINT_TIBIA };")
    w("enum { " + ", ".join("BRODY_BUS_%s" % n.upper() for n in p["bus"]["names"]) + " };")
    w("")
    w("/* Leg segments: coxa axis to femur axis, femur axis to tibia axis, tibia axis to the foot. */")
    for k in JOINTS:
        w("#define BRODY_LEG_%s_MM %s" % (k.upper(), f(p["leg"][k])))
    w("#define BRODY_FEMUR_AXIS_HEIGHT_MM %s" % f(p["leg"]["femur_axis_height"]))
    w("#define BRODY_FOOT_REACH_MM %s" % f(p["leg"]["foot_reach"]))
    w("#define BRODY_FOOT_LIFT_MM %s" % f(p["leg"]["foot_lift"]))
    w("#define BRODY_STEP_LENGTH_MM %s" % f(p["leg"]["step_length"]))
    w("#define BRODY_REST_FEMUR_AXIS_HEIGHT_MM %s" % f(p["leg"]["rest_femur_axis_height"]))
    w("#define BRODY_REST_FOOT_REACH_MM %s" % f(p["leg"]["rest_foot_reach"]))
    w("#define BRODY_BODY_LENGTH_MM %s" % f(p["body"]["length"]))
    w("#define BRODY_BODY_WIDTH_MM %s" % f(p["body"]["width"]))
    w("#define BRODY_UNDERSIDE_STANDING_MM %s" % f(p["body"]["underside_standing"]))
    w("")
    w("/* Servo: no-load speed, radians per second (60 degrees in servo.no_load_speed_s_per_60deg). */")
    w("#define BRODY_SERVO_MAX_SPEED_RAD_S %s" % f(math.radians(60.0) / p["servo"]["no_load_speed_s_per_60deg"]))
    w("")
    w("/* Posture, sequences and states (choices of task 2.4, see [posture] of the parameter file). Seconds and millimetres. */")
    for k, u in (("engage_time_min", "S"), ("lift_height", "MM"), ("lift_time", "S"), ("move_time", "S"),
                 ("rise_time", "S"), ("reverse_ramp_time", "S"), ("pose_time_min", "S"),
                 ("joint_speed_fraction", ""), ("belly_clearance_min", "MM"), ("idle_timeout", "S"),
                 ("stuck_foot_clearance", "MM"), ("stuck_foot_lift", "MM")):
        w("#define BRODY_POSTURE_%s%s %s" % (k.upper(), "_" + u if u else "", f(p["posture"][k])))
    w("")
    w("/* Gaits (choices of task 2.5, see [gait] of the parameter file). Seconds, millimetres and radians. */")
    for k, u in (("tetrapod_cycle", "S"), ("tetrapod_swing_fraction", ""), ("wave_cycle", "S"),
                 ("wave_swing_fraction", ""), ("max_vx", "MM_S"), ("max_vy", "MM_S"), ("max_radial", "MM_S"), ("accel_lin", "MM_S2"),
                 ("quick_stop_time", "S")):
        w("#define BRODY_GAIT_%s%s %s" % (k.upper(), "_" + u if u else "", f(p["gait"][k])))
    w("#define BRODY_GAIT_MAX_WZ_RAD_S %s" % rad(p["gait"]["max_wz"]))
    w("#define BRODY_GAIT_ACCEL_ANG_RAD_S2 %s" % rad(p["gait"]["accel_ang"]))
    w("")
    w("/* Servo: the temperature above which a servo is taken as hot (servo.temperature_operating_max), degrees C. */")
    w("#define BRODY_SERVO_HOT_C %s" % f(p["servo"]["temperature_operating_max"]))
    w("/* Servo: what it waits before it answers, microseconds (servo.answer_delay_ms; an estimate). */")
    w("#define BRODY_SERVO_ANSWER_DELAY_US %d" % round(p["servo"]["answer_delay_ms"] * 1000))
    w("")
    w("/* The program of the body (see [bodyctl] of the parameter file). Seconds, milliseconds and counts as in the names. */")
    for k, n, kind in (("twist_timeout", "TWIST_TIMEOUT_S", "f"), ("link_timeout", "LINK_TIMEOUT_S", "f"),
                       ("telemetry_period", "TELEMETRY_PERIOD_S", "f"), ("power_wake_time", "POWER_WAKE_MS", "f"),
                       ("stand_wait_max", "STAND_WAIT_MAX_MS", "f"), ("bus_fault_cycles", "BUS_FAULT_CYCLES", "i"),
                       ("fault_clear_cycles", "FAULT_CLEAR_CYCLES", "i"), ("battery_low_voltage", "BATTERY_LOW_V", "f"),
                       ("battery_low_cycles", "BATTERY_LOW_CYCLES", "i"), ("contact_load", "CONTACT_LOAD_PERMILLE", "f"), ("bus_margin", "BUS_MARGIN_US", "i"),
                       ("bus_recover", "BUS_RECOVER_US", "i")):
        w("#define BRODY_BODYCTL_%s %s" % (n, f(p["bodyctl"][k]) if kind == "f" else int(p["bodyctl"][k])))
    w("")
    w("/* The feet (see [feet] of the parameter file): kPa, seconds, hertz. The reading of a foot is a signed count of `ADC_BITS` bits. */")
    w("#define BRODY_FEET_RANGE_KPA %s" % f(p["feet"]["range"]))
    w("#define BRODY_FEET_SAMPLE_HZ %s" % f(p["feet"]["sample_rate"]))
    w("#define BRODY_FEET_ADC_BITS %d" % int(p["feet"]["adc_bits"]))
    w("#define BRODY_FEET_COUNTS_PER_KPA %s" % f(p["feet"]["counts_per_kpa"]))
    for k in ("touch_on", "touch_off", "zero_delay", "zero_tau", "zero_refuse", "cop_min_sum", "distrust_time", "retrust_time"):
        unit = {"touch_on": "KPA", "touch_off": "KPA", "cop_min_sum": "KPA"}.get(k, "S")
        w("#define BRODY_FEET_%s_%s %s" % (k.upper(), unit, f(p["feet"][k])))
    w("/* The inertial sensor (see [imu]). */")
    w("#define BRODY_IMU_SAMPLE_HZ %s" % f(p["imu"]["sample_rate"]))
    w("")
    w("/* What the core does with the senses (see [balance]): seconds, radians, 1/s, radians per second. */")
    for k, n, kind in (("tipped_limit", "TIPPED_LIMIT_RAD", "r"), ("tipped_time", "TIPPED_TIME_S", "f"),
                       ("tipped_clear_limit", "TIPPED_CLEAR_LIMIT_RAD", "r"), ("tipped_clear_time", "TIPPED_CLEAR_TIME_S", "f"),
                       ("imu_stale_time", "IMU_STALE_TIME_S", "f"), ("feet_stale_time", "FEET_STALE_TIME_S", "f"),
                       ("level_tolerance", "LEVEL_TOLERANCE_RAD", "r"), ("level_deadband", "LEVEL_DEADBAND_RAD", "r"),
                       ("level_gain", "LEVEL_GAIN_PER_S", "f"), ("level_rate", "LEVEL_RATE_RAD_S", "r"),
                       ("level_max", "LEVEL_MAX_RAD", "r"), ("foot_no_floor_time", "FOOT_NO_FLOOR_TIME_S", "f")):
        w("#define BRODY_BALANCE_%s %s" % (n, f(p["balance"][k]) if kind == "f" else rad(p["balance"][k])))
    w("")
    w("/* The reflexes of the legs on uneven ground (see [reflex]): millimetres, seconds, mm/s, counts. TOUCHDOWN is 1 or 0. */")
    w("#define BRODY_REFLEX_TOUCHDOWN %d" % int(p["reflex"]["touchdown"]))
    for k, n in (("feel_above", "FEEL_ABOVE_MM"), ("feel_below", "FEEL_BELOW_MM"), ("feel_speed", "FEEL_SPEED_MM_S"),
                 ("touch_gap", "TOUCH_GAP_MM"), ("height_time", "HEIGHT_TIME_S"), ("depth_dead", "DEPTH_DEAD_MM"), ("seek_after", "SEEK_AFTER_S"), ("seek_speed", "SEEK_SPEED_MM_S"), ("seek_max", "SEEK_MAX_MM"), ("feel_xy_end", "FEEL_XY_END"), ("retry_lift", "RETRY_LIFT_MM"),
                 ("untrusted_speed", "UNTRUSTED_SPEED")):
        w("#define BRODY_REFLEX_%s %s" % (n, f(p["reflex"][k])))
    w("#define BRODY_REFLEX_RETRY_MAX %d" % int(p["reflex"]["retry_max"]))
    w("")
    w("/* Masses of the rigid parts, grams. The body is without the head, which is at x forward of the centre. */")
    w("#define BRODY_MASS_BODY_G %s" % f(p["mass"]["body"]))
    w("#define BRODY_MASS_HEAD_G %s" % f(p["head"]["mass"]))
    w("#define BRODY_HEAD_X_MM %s" % f(p["head"]["x"]))
    for k in JOINTS:
        w("#define BRODY_MASS_%s_G %s" % (k.upper(), f(p["mass"][k])))
    w("")
    w("/* Travel of each joint, radians: [min, max], the same for every leg. */")
    w("static const float brody_joint_limit_rad[3][2] = {")
    for k in JOINTS:
        lo, hi = p["limits"][k]
        w("    { %s, %s }, /* %s */" % (rad(lo), rad(hi), k))
    w("};")
    w("")
    w("typedef struct {")
    w("    const char *name;")
    w("    int number;             /* servo number = 10 x number + joint (1 coxa, 2 femur, 3 tibia) */")
    w("    float mount_x_mm;       /* place of the coxa axis in the body frame */")
    w("    float mount_y_mm;")
    w("    float mount_angle_rad;  /* direction of the leg, from the sideways axis towards the front */")
    w("    int bus;                /* index into the bus enum */")
    w("    int servo[3];           /* coxa, femur, tibia */")
    w("} brody_leg_params;")
    w("")
    w("static const brody_leg_params brody_legs[BRODY_LEG_COUNT] = {")
    for l in legs:
        w('    { "%s", %d, %s, %s, %s, %d, { %d, %d, %d } },' % (
            l["name"], l["number"], f(l["mount"][0]), f(l["mount"][1]), rad(l["angle"]),
            l["bus_index"], *l["servos"]))
    w("};")
    w("")
    w("/* Direction of each servo, +1 or -1, in the order of brody_legs: coxa, femur, tibia. */")
    w("static const int brody_servo_sign[BRODY_LEG_COUNT][3] = {")
    for l in legs:
        w("    { %d, %d, %d }, /* %s */" % (*l["servo_sign"], l["name"]))
    w("};")
    w("")
    w("#endif")
    return "\n".join(L) + "\n"


def model(p, legs, buses, sha):
    m = {k: v for k, v in p.items()}
    m["legs"] = [dict(l) for l in legs]
    for l in m["legs"]:
        del l["bus_index"]
    m["derived"] = dict(buses=buses, servo_count=3 * len(legs),
                        servo_numbers=sorted(s for l in legs for s in l["servos"]))
    m["params_sha256"] = sha
    return json.dumps(m, sort_keys=True, indent=2, ensure_ascii=False) + "\n"


def generate(params_path):
    raw = Path(params_path).read_bytes()
    try:
        p = tomllib.loads(raw.decode("utf-8"))
    except tomllib.TOMLDecodeError as e:
        raise ParamError("%s: not valid TOML: %s" % (params_path, e))
    validate(p)
    legs, buses = derive(p)
    return {HEADER: header(p, legs).encode(),
            MODEL: model(p, legs, buses, hashlib.sha256(raw).hexdigest()).encode()}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true", help="exit 1 if the committed files are stale")
    ap.add_argument("--params", default=str(PARAMS), help="parameter file (default params/robot.toml)")
    ap.add_argument("--out-dir", default=str(ROOT), help="root under which the two files are written")
    a = ap.parse_args(argv)
    try:
        out = generate(a.params)
    except (ParamError, OSError) as e:
        print("gen_params: %s" % e, file=sys.stderr)
        return 1
    root = Path(a.out_dir)
    if a.check:
        stale = [str(rel) for rel, data in out.items()
                 if not (root / rel).is_file() or (root / rel).read_bytes() != data]
        if stale:
            print("gen_params: stale or missing: %s (run `make params`)" % ", ".join(stale), file=sys.stderr)
            return 1
        return 0
    for rel, data in out.items():
        (root / rel).parent.mkdir(parents=True, exist_ok=True)
        (root / rel).write_bytes(data)
    return 0


if __name__ == "__main__":
    sys.exit(main())
