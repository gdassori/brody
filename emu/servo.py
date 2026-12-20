"""A fake Feetech STS3215: a memory table, the packets of the maker's protocol, and a small motor.

What is real: the addresses, widths and signs of the registers and the bytes of the packets come
from the maker's Python library (third_party/FTServo_Python, sms_sts.py and protocol_packet_handler.py)
and the test compares them with it. Every number of the servo itself comes from the model
(emu/model.json, generated from params/robot.toml). What neither gives is a constant below
marked `estimate`.
"""
import math

# The memory table (addresses of sms_sts.py). Two-byte registers are low byte first.
MODEL_NUMBER = 3
ID = 5
BAUD_RATE = 6
MIN_ANGLE_LIMIT = 9
MAX_ANGLE_LIMIT = 11
MODE = 33
TORQUE_ENABLE = 40
ACC = 41
GOAL_POSITION = 42
GOAL_TIME = 44
GOAL_SPEED = 46
LOCK = 55
PRESENT_POSITION = 56
PRESENT_SPEED = 58
PRESENT_LOAD = 60
PRESENT_VOLTAGE = 62
PRESENT_TEMPERATURE = 63
STATUS = 65  # estimate: the library defines no name for it; 65 is where the Feetech table keeps it
MOVING = 66
PRESENT_CURRENT = 69
TABLE_SIZE = 71
EPROM_END = 40  # addresses below this are EPROM: writable only while the lock register is 0

# Instructions and bits (scservo_def.py, protocol_packet_handler.py)
INST_PING, INST_READ, INST_WRITE, INST_REG_WRITE, INST_ACTION = 1, 2, 3, 4, 5
INST_SYNC_READ, INST_SYNC_WRITE = 0x82, 0x83
BROADCAST_ID = 0xFE
ERR_VOLTAGE, ERR_SENSOR, ERR_OVERHEAT, ERR_CURRENT, ERR_ANGLE, ERR_OVERLOAD = 1, 2, 4, 8, 16, 32
LATCHED = ERR_OVERHEAT | ERR_CURRENT | ERR_OVERLOAD  # stay until a new command (voltage follows the supply)

# Constants that the sources and the model do not give. All are estimates.
MODEL_NUMBER_VALUE = 777  # estimate: 0x0309 as read from STS3215 servos in third-party posts; the library only reads it
ACC_UNIT_STEPS_S2 = 100.0  # estimate: one count of the acceleration register, steps/s^2 (Feetech convention)
CURRENT_UNIT_A = 0.0065  # estimate: one count of the current register, ampere
LOAD_FULL_SCALE = 1000  # estimate: the load register is in 0.1 % of the maximum torque, sign in bit 10
LIMP_FRICTION_KGCM = 0.3  # estimate: torque that a limp joint resists (gears, no motor)
RX_GAP_US = 1000  # estimate: a packet that stops for longer than this is dropped by the servo
TORQUE_OFF_BY_PROTECTION = True  # estimate: a trip switches the torque off (hardware.md says so for overload)


def _sm(value, bit):
    """Sign-magnitude as the library writes it (scs_toscs): negative sets `bit`."""
    return (-value | (1 << bit)) if value < 0 else value


def _unsm(raw, bit):
    return -(raw & ~(1 << bit)) if raw & (1 << bit) else raw


def checksum(body):
    return (~sum(body)) & 0xFF


def status_packet(servo_id, error, data=b""):
    body = bytes([servo_id, len(data) + 2, error]) + bytes(data)
    return b"\xff\xff" + body + bytes([checksum(body)])


class Servo:
    def __init__(self, clock, wire, servo_id, model, supply_voltage=None, position=2048, name=None):
        s = model["servo"]
        self.clock = clock
        self.wire = wire
        self.name = name or "servo%d" % servo_id
        self.m = s
        self.steps = s["steps_per_turn"]
        self.answer_delay_us = int(round(s["answer_delay_ms"] * 1000))  # estimate (in the model, marked so)
        # no-load speed in steps/s: 60 degrees in no_load_speed_s_per_60deg seconds
        self.max_speed = (self.steps / 6.0) / s["no_load_speed_s_per_60deg"]
        self.torque_constant = s["stall_torque_kgcm"] / s["current_stall"]  # kg.cm per A (11)
        self.table = bytearray(TABLE_SIZE)
        self._w16(MODEL_NUMBER, MODEL_NUMBER_VALUE)
        self.table[ID] = servo_id
        self._w16(MIN_ANGLE_LIMIT, 0)
        self._w16(MAX_ANGLE_LIMIT, self.steps - 1)
        self.table[LOCK] = 1
        # state outside the table
        self.position = float(position)  # steps, 0 to 4095
        self.speed = 0.0  # steps/s, signed
        self.ext_torque = 0.0  # kg.cm, positive pushes towards larger positions
        self.supply = s["voltage_nominal"] if supply_voltage is None else supply_voltage
        self.temperature = s["ambient_temperature"]
        self.current = s["current_idle"]
        self.load = 0.0  # fraction of the stall torque, signed
        self.powered = True
        self.silent = False
        self.latched = 0
        self._protect_off = False
        self._overload_s = 0.0
        self._overcurrent_s = 0.0
        self._vmax = self.max_speed
        self._pending = None  # REG_WRITE waiting for ACTION: (address, data)
        self._buf = bytearray()
        self._last_rx = 0
        self._w16(GOAL_POSITION, int(position))
        self._refresh()
        wire.attach(self)

    # --- table helpers -------------------------------------------------------------------------
    def _w16(self, addr, value):
        self.table[addr] = value & 0xFF
        self.table[addr + 1] = (value >> 8) & 0xFF

    def _r16(self, addr):
        return self.table[addr] | (self.table[addr + 1] << 8)

    @property
    def id(self):
        return self.table[ID]

    @property
    def torque_on(self):
        return self.table[TORQUE_ENABLE] == 1

    @property
    def status(self):
        return self.table[STATUS]

    def goal_position(self):
        g = _unsm(self._r16(GOAL_POSITION), 15)
        lo, hi = self._r16(MIN_ANGLE_LIMIT), self._r16(MAX_ANGLE_LIMIT)
        if hi > lo:
            g = min(max(g, lo), hi)
        return min(max(g, 0), self.steps - 1)

    # --- the outside ---------------------------------------------------------------------------
    def set_external_torque(self, kgcm):
        """The floor's torque on the joint, kg.cm, positive towards larger positions."""
        self.ext_torque = float(kgcm)

    def set_supply_voltage(self, volts):
        self.supply = float(volts)

    def set_silent(self, silent=True):
        self.silent = bool(silent)
        self._buf.clear()

    def set_power(self, on):
        """A leg without power: the servo hears nothing, answers nothing and goes limp."""
        on = bool(on)
        if on and not self.powered:  # power-up: the table starts as after a reset
            self.table[TORQUE_ENABLE] = 0
            self.latched = 0
            self._protect_off = False
            self._overload_s = self._overcurrent_s = 0.0
            self._w16(GOAL_POSITION, int(round(self.position)))
        self.powered = on
        self._buf.clear()
        if not on:
            self.table[TORQUE_ENABLE] = 0
            self.speed = 0.0
        self._refresh()

    def set_temperature(self, celsius):
        self.temperature = float(celsius)
        self._refresh()

    # --- the motor and the protections ---------------------------------------------------------
    def step(self, dt_us):
        dt = dt_us / 1e6
        s = self.m
        if not self.powered:
            self._cool(0.0, dt)
            self._limp(dt)
            self.load = 0.0
            self.current = 0.0
            return
        tau = self.ext_torque
        stall = s["stall_torque_kgcm"]
        if self.torque_on:
            if abs(tau) > stall:  # more than the servo can give: the joint yields
                self.speed = math.copysign((abs(tau) - stall) / stall * self.max_speed, tau)
                self.position += self.speed * dt
            else:
                self._trapezoid(dt)
            self.load = math.copysign(min(abs(tau), stall) / stall, tau) if tau else 0.0
            moving = abs(self.speed) > 0.5
            self.current = min((s["current_no_load"] if moving else s["current_idle"])
                               + abs(self.load) * stall / self.torque_constant, s["current_stall"])
        else:
            self._limp(dt)
            self.load = 0.0
            self.current = s["current_idle"]
        self.position = min(max(self.position, 0.0), self.steps - 1.0)
        self._protections(dt)
        self._cool(self.current, dt)
        self._refresh()

    def _limp(self, dt):
        tau = self.ext_torque
        stall = self.m["stall_torque_kgcm"]
        if abs(tau) > LIMP_FRICTION_KGCM:
            self.speed = math.copysign((abs(tau) - LIMP_FRICTION_KGCM) / stall * self.max_speed, tau)
            self.position = min(max(self.position + self.speed * dt, 0.0), self.steps - 1.0)
        else:
            self.speed = 0.0

    def _trapezoid(self, dt):
        goal = self.goal_position()
        d = goal - self.position
        acc = self.table[ACC] * ACC_UNIT_STEPS_S2
        if abs(d) < 0.5 and abs(self.speed) < 1.0:
            self.position, self.speed = float(goal), 0.0
            return
        vmax = self._vmax
        want = math.copysign(min(vmax, math.sqrt(2.0 * acc * abs(d)) if acc > 0 else vmax), d)
        if acc > 0:
            dv = acc * dt
            self.speed += min(max(want - self.speed, -dv), dv)
        else:
            self.speed = want
        move = self.speed * dt
        if abs(move) >= abs(d):
            self.position, self.speed = float(goal), 0.0
        else:
            self.position += move

    def _cool(self, amps, dt):
        s = self.m
        power = amps * amps * s["winding_resistance"]
        loss = (self.temperature - s["ambient_temperature"]) / s["thermal_resistance"]
        self.temperature += (power - loss) / s["thermal_capacity"] * dt

    def _protections(self, dt):
        s = self.m
        status = self.latched
        if self.torque_on and abs(self.load) >= s["overload_fraction"]:
            self._overload_s += dt
        else:
            self._overload_s = 0.0
        if self.torque_on and self.current > s["current_limit"]:
            self._overcurrent_s += dt
        else:
            self._overcurrent_s = 0.0
        if self._overload_s >= s["overload_time"]:
            status |= ERR_OVERLOAD
        if self._overcurrent_s >= s["current_limit_time"]:
            status |= ERR_CURRENT
        if self.temperature >= s["temperature_limit"]:
            status |= ERR_OVERHEAT
        elif status & ERR_OVERHEAT and self.temperature < s["temperature_operating_max"]:
            status &= ~ERR_OVERHEAT
        if status & ~self.latched and TORQUE_OFF_BY_PROTECTION:
            self._trip()
        self.latched = status & LATCHED

    def _trip(self):
        self.table[TORQUE_ENABLE] = 0
        self._protect_off = True
        self.speed = 0.0
        self._overload_s = self._overcurrent_s = 0.0

    def _voltage_error(self):
        return self.supply < self.m["voltage_min"] or self.supply > self.m["voltage_max"]

    def _refresh(self):
        """Copy the live state into the read-only part of the table."""
        t = self.table
        self._w16(PRESENT_POSITION, int(round(self.position)))
        self._w16(PRESENT_SPEED, _sm(int(round(self.speed)), 15) & 0xFFFF)
        load = int(round(abs(self.load) * LOAD_FULL_SCALE))
        self._w16(PRESENT_LOAD, load | (1 << 10 if self.load < 0 else 0))
        volts = self.supply if self.powered else 0.0
        t[PRESENT_VOLTAGE] = min(255, int(round(volts * 10)))
        t[PRESENT_TEMPERATURE] = min(255, max(0, int(round(self.temperature))))
        t[MOVING] = 1 if (abs(self.speed) > 0.5 or (self.torque_on and abs(self.goal_position() - self.position) >= 1.0)) else 0
        self._w16(PRESENT_CURRENT, min(0x7FFF, int(round(self.current / CURRENT_UNIT_A))))
        volt_err = ERR_VOLTAGE if (self.powered and self._voltage_error()) else 0
        if volt_err and self.torque_on:
            self._trip()
        t[STATUS] = self.latched | volt_err

    # --- the table, as the packets reach it ----------------------------------------------------
    def read_mem(self, address, length):
        self._refresh()
        return bytes(self.table[address:address + length]) + bytes(max(0, address + length - TABLE_SIZE))

    def write_mem(self, address, data):
        data = bytes(data)
        if address + len(data) > TABLE_SIZE:
            return
        touched = set()
        for i, b in enumerate(data):
            a = address + i
            if a < 5 or (a < EPROM_END and self.table[LOCK] == 1) or a >= PRESENT_POSITION:
                continue  # read-only, or EPROM behind the lock
            if a == TORQUE_ENABLE:
                continue
            self.table[a] = b
            touched.add(a)
        if TORQUE_ENABLE in range(address, address + len(data)):
            self._set_torque(data[TORQUE_ENABLE - address])
        if touched & set(range(ACC, GOAL_SPEED + 2)):
            self._new_command()

    def _set_torque(self, value):
        if value == 0:
            self.table[TORQUE_ENABLE] = 0
            self._protect_off = False
        elif value == 1:
            self._clear_protection()
            if not self._active_error():
                self.table[TORQUE_ENABLE] = 1
                self._protect_off = False
        self._refresh_goal_speed()

    def _active_error(self):
        return self.temperature >= self.m["temperature_limit"] or (self.powered and self._voltage_error())

    def _clear_protection(self):
        keep = ERR_OVERHEAT if self.temperature >= self.m["temperature_limit"] else 0
        self.latched &= keep

    def _new_command(self):
        """A new position command clears the overload and over-current trips (hardware.md)."""
        if self.latched or self._protect_off:
            self._clear_protection()
            if self._protect_off and not self._active_error():
                self.table[TORQUE_ENABLE] = 1
                self._protect_off = False
        self._refresh_goal_speed()

    def _refresh_goal_speed(self):
        speed = abs(_unsm(self._r16(GOAL_SPEED), 15))
        vmax = min(speed, self.max_speed) if speed else self.max_speed
        t_ms = self._r16(GOAL_TIME)
        if t_ms:  # estimate: a goal time wins over the goal speed: cover the distance in that time
            vmax = min(self.max_speed, abs(self.goal_position() - self.position) / (t_ms / 1000.0)) or vmax
        self._vmax = vmax

    # --- the packets ---------------------------------------------------------------------------
    def rx(self, byte, time_us):
        if time_us - self._last_rx > RX_GAP_US:
            self._buf.clear()
        self._last_rx = time_us
        if not self.powered or self.silent:
            return
        b = self._buf
        b.append(byte)
        while b:
            if b[0] != 0xFF:
                del b[0]
            elif len(b) >= 2 and b[1] != 0xFF:
                del b[0:2]
            elif len(b) >= 4 and b[3] < 2:
                del b[0]
            else:
                break
        if len(b) >= 4 and len(b) == b[3] + 4:
            pkt = bytes(b)
            b.clear()
            self._packet(pkt, time_us)

    def _packet(self, pkt, now):
        if checksum(pkt[2:-1]) != pkt[-1]:
            return  # a wrong checksum is ignored
        sid, inst, params = pkt[2], pkt[4], pkt[5:-1]
        if sid != self.id and sid != BROADCAST_ID:
            return
        direct = sid == self.id
        me = self.id  # a write of the number is answered with the old number
        if inst == INST_PING:
            if direct:
                self._answer(b"", 0)
        elif inst == INST_READ and len(params) == 2:
            if direct:
                self._answer(self.read_mem(params[0], params[1]), 0)
        elif inst == INST_WRITE and len(params) >= 1:
            self.write_mem(params[0], params[1:])
            if direct:
                self._answer(b"", 0, me)
        elif inst == INST_REG_WRITE and len(params) >= 1:
            self._pending = (params[0], params[1:])
            if direct:
                self._answer(b"", 0)
        elif inst == INST_ACTION:
            if self._pending:
                self.write_mem(*self._pending)
                self._pending = None
            if direct:
                self._answer(b"", 0)
        elif inst == INST_SYNC_WRITE and not direct and len(params) >= 2:
            addr, n = params[0], params[1]
            entry = n + 1
            for i in range(2, len(params) - entry + 1, entry):
                if params[i] == self.id:
                    self.write_mem(addr, params[i + 1:i + 1 + n])
        elif inst == INST_SYNC_READ and not direct and len(params) >= 2:
            addr, n = params[0], params[1]
            ids = list(params[2:])
            if self.id in ids:
                k = ids.index(self.id)
                # estimate: servo k answers one delay after the answer before it has ended
                slot = self.answer_delay_us + (6 + n) * self.wire.byte_us
                self._answer(self.read_mem(addr, n), k * slot)

    def _answer(self, data, extra_us, me=None):
        self._refresh()
        pkt = status_packet(self.id if me is None else me, self.table[STATUS], data)
        self.wire.transmit(self, pkt, at=self.clock.now + self.answer_delay_us + extra_us)


def build_servos(clock, wires, model, supply_voltage=None, positions=None):
    """The 24 servos of the model, each on its wire. `wires` maps the bus name to a Wire."""
    servos = {}
    for bus, ids in model["derived"]["buses"].items():
        for sid in ids:
            pos = 2048 if positions is None else positions.get(sid, 2048)
            servos[sid] = Servo(clock, wires[bus], sid, model, supply_voltage, pos)
    return servos


def start_stepping(clock, servos, period_us=1000):
    """Step every servo each `period_us` of virtual time (the emulator does it every 1 ms)."""
    def tick():
        for s in servos.values():
            s.step(period_us)
        clock.schedule(clock.now + period_us, tick)
    clock.schedule(clock.now + period_us, tick)
