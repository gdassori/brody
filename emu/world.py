"""The world of the emulator: one virtual clock, two fake wires, the 24 fake servos, the fake leg hub, and
the C body (body/) running on top of them as it will run on the controller (task 2.12).

The body is given its machine (the five functions of docs/emulation.md, "The line between real and fake") as
`ctypes` callbacks: bytes out and in on the two wires, the virtual clock, the power switch of the leg hub,
and the messages with the server. Nothing waits: the world moves the clock from event to event (a byte
arriving, the servos' step every 1 ms, the floor's step every 5 ms, the time the body asked for), so that a
minute of emulated time takes seconds. Nothing reads the clock on the wall: the same script gives the same
bytes on the wires.

What it records, for the run writer of a later task:
  `timeline`  the messages in and out, the faults and the power switch, as dicts with `t_us` and `what`;
  `series`    every `sample_us`: state, voltage, the exchange and the failed packets of each bus,
              and load, current and temperature of each servo.

The hook for the floor: `floor(angles)` is called every `floor_us` (5 ms) of virtual time with the 24 joint
angles in radians, index 3 * leg + joint (the order of brody_legs[] in params.h). It may return None, or 24
torques in kg.cm (positive towards larger positions) that are set as the external torque of the joints
(`Servo.set_external_torque`). The floor of emu/floor.py plugs in here; with none, the servos carry no load.
"""
import pathlib
import random
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import brodylib as bl  # noqa: E402
import bus as bus_mod  # noqa: E402
import faults as faults_mod  # noqa: E402
import model as model_mod  # noqa: E402
import senses as senses_mod  # noqa: E402
import servo as servo_mod  # noqa: E402
from clock import Clock  # noqa: E402

BUS_NAMES = ("A", "B")


class FastWire(bus_mod.Wire):
    """The fake wire at the cost of a packet instead of the cost of a byte (emu/bus.py is the reference).

    A minute of the body is about 1.7 million bytes on the two wires, and the plain wire gives every byte to
    every device as an event of its own: too slow for the minute in 20 s that task 2.12 asks. This wire has the
    same timing, the same damage by collision and by noise, the same counters and the same exchange
    measure, and differs in three ways, all for the speed:
      - a packet is delivered once, at the end of its last byte, with the time of each byte;
      - the servos do not hear one another's answers (they are addressed to the host, and the fake servo
        ignores them anyway); a damaged answer therefore cannot leave a half packet in another servo;
      - the packets of the host are framed once for all the servos of the wire (they all hear the same
        bytes), then each powered, not silent servo gets the whole packet.
    emu/tests/test_body.py compares it with the plain wire on the same traffic."""

    def __init__(self, clock, model_bus, name="A"):
        super().__init__(clock, model_bus, name)
        self.packet_log = []  # (end_us, sender name, bytes sent, bytes heard, damaged flags)
        self._framer = bytearray()
        self._framer_last = 0
        self._servos = []

    def attach(self, device):
        super().attach(device)
        if hasattr(device, "_packet"):
            self._servos.append(device)

    @property
    def log(self):
        out = []
        for end, name, sent, heard, dmg in self.packet_log:
            n = len(sent)
            out.extend((end - (n - 1 - i) * self.byte_us, name, sent[i], heard[i], bool(dmg[i])) for i in range(n))
        return out

    @log.setter
    def log(self, value):  # Wire.__init__ sets it; the packets are the record here
        pass

    def transmit(self, sender, data, at=None):
        now = self.clock.now
        start = max(now if at is None else int(at), self._busy_until.get(sender, 0), now)
        data = bytes(data)
        end = start + len(data) * self.byte_us
        self.packets += 1
        self._slots.append((start, end, sender, data))
        self._ex = [start, end] if self._ex is None else [min(self._ex[0], start), max(self._ex[1], end)]
        self.clock.schedule(end, lambda: self._deliver_packet(start, end, sender, data))
        self._busy_until[sender] = end
        return start

    def _heard(self, start, end, sender, data):
        bu = self.byte_us
        others = [x for x in self._slots if x[2] is not sender and x[0] < end and x[1] > start]
        heard, dmg = bytearray(data), bytearray(len(data))
        if others:
            for i in range(len(data)):
                s, e = start + i * bu, start + (i + 1) * bu
                clash = [d[j] for (s0, _e0, _who, d) in others for j in range(len(d))
                         if s0 + j * bu < e and s0 + (j + 1) * bu > s]
                if clash:
                    h = data[i]
                    for v in clash:
                        h ^= v
                    heard[i], dmg[i] = (h ^ bus_mod.DAMAGE_MASK) & 0xFF, 1
                elif self._noisy(sender):
                    self._noise_byte(i, data, heard, dmg)
        elif self._noisy(sender):
            for i in range(len(data)):
                self._noise_byte(i, data, heard, dmg)
        for i in range(len(data)):  # a damaged byte always differs
            if dmg[i] and heard[i] == data[i]:
                heard[i] ^= bus_mod.DAMAGE_MASK
        return bytes(heard), bytes(dmg)

    def _noisy(self, sender):
        return self.noise_rate > 0 and (self.noise_senders is None or sender in self.noise_senders)

    def _noise_byte(self, i, data, heard, dmg):
        if self.noise_rng.random() < self.noise_rate:
            heard[i] = (data[i] ^ (1 + self.noise_rng.randrange(255))) & 0xFF
            dmg[i] = 1

    def _deliver_packet(self, start, end, sender, data):
        bu = self.byte_us
        heard, dmg = self._heard(start, end, sender, data)
        n = len(data)
        self.bytes += n
        self.damaged_bytes += sum(dmg)
        self.packet_log.append((end, getattr(sender, "name", "host"), data, heard, dmg))
        if sender is self.host:
            self._frame_for_servos(start, heard)
        else:
            for i in range(n):
                self.host.rx(heard[i], start + (i + 1) * bu)
        if len(self._slots) > 64:  # forget what can no longer overlap with anything queued
            self._slots = [x for x in self._slots if x[1] > self.clock.now - 10 * bu]

    def _frame_for_servos(self, start, heard):
        b = self._framer
        for i, byte in enumerate(heard):
            t = start + (i + 1) * self.byte_us
            if t - self._framer_last > servo_mod.RX_GAP_US:
                b.clear()
            self._framer_last = t
            b.append(byte)
            while b:  # the same framing as Servo.rx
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
                for sv in self._servos:
                    if sv.powered and not sv.silent:
                        sv._packet(pkt, t)

    def wire_bytes(self):
        out = [(e, h) for (e, _n, _s, h, _d) in self._expand()]
        return out

    def _expand(self):
        rows = []
        for end, name, sent, heard, dmg in self.packet_log:
            n = len(sent)
            rows.extend((end - (n - 1 - i) * self.byte_us, name, sent[i], heard[i], dmg[i]) for i in range(n))
        rows.sort(key=lambda r: r[0])  # stable: packets that overlap in time interleave as the plain wire has them
        return [(t, n, s, h, d) for (t, n, s, h, d) in rows]


class Hub:
    """The fake leg hub: the switch of the servos' power, and a fuse for each leg. A servo has power when the
    switch is on and its leg's fuse is whole."""

    def __init__(self, servos, legs):
        self.servos = servos
        self.legs = legs  # the legs of the model: name, servos
        self.main = False
        self.blown = set()  # indices of the legs whose fuse has blown

    def _apply(self):
        for i, leg in enumerate(self.legs):
            on = self.main and i not in self.blown
            for sid in leg["servos"]:
                self.servos[sid].set_power(on)

    def set_main(self, on):
        self.main = bool(on)
        self._apply()

    def blow(self, leg):
        self.blown.add(leg)
        self._apply()

    def restore(self, leg):
        self.blown.discard(leg)
        self._apply()


class World:
    def __init__(self, noise_seed=7, floor=None, servo_us=1000, floor_us=5000, sample_us=50000, rx_latency_us=100,
                 fast=True, sleepy_servos=True, model=None, lib=None, floor_state=None):
        """`rx_latency_us`: how long after a byte reaches the port the body is called (estimate: the interrupt
        and the driver of the serial port; the bytes that arrive in that time are taken together).
        `fast`: the wires of FastWire (the cost of a packet, not of a byte); `sleepy_servos`: a servo that has
        nothing to do (at its goal, no load, no protection running) is stepped every 20 ms and not every ms,
        and wakes at once when it is written to or touched from outside. Both are there for the speed.
        `floor_state`: a function that returns the latest state of the floor; with it the body has senses
        (emu/senses.py: the pressure of the eight feet and the inertial sensor); without it its machine has
        none (`sense` is null)."""
        self.lib = lib or bl.load()
        self.model = model or model_mod.load()
        self.clock = Clock()
        self.rng = random.Random(noise_seed)
        self.floor = floor
        self.servo_us, self.floor_us, self.sample_us, self.rx_latency_us = servo_us, floor_us, sample_us, rx_latency_us
        m = self.model
        wire_class = FastWire if fast else bus_mod.Wire
        self.wires = {n: wire_class(self.clock, m["bus"], n) for n in m["bus"]["names"]}
        # the servos start on their belly: the rest pose of the core
        rest = bl.servo_steps(bl.sequence_goals(0.0, self.lib), self.lib)
        self.servos = servo_mod.build_servos(self.clock, self.wires, m, positions=rest)
        self.legs = m["legs"]
        self.joint_servo = [sid for leg in self.legs for sid in leg["servos"]]  # servo number of joint 3 * leg + joint
        self.hub = Hub(self.servos, self.legs)
        self.hub.set_main(False)
        self.faults = faults_mod.Faults(self.clock, self.servos, self.wires)
        self.bus_ids = {n: i for i, n in enumerate(m["bus"]["names"])}
        self.timeline = []
        self.on_out = None   # a function called with each message of the body (a MsgOut): the server of emu/bodyserver.py
        self.series = {"t_us": [], "state": [], "voltage_v": [], "torque": [], "power": [], "overruns": [],
                       "exchange_us": {n: [] for n in self.wires}, "failed_packets": {n: [] for n in self.wires},
                       "load": {s: [] for s in self.servos}, "current": {s: [] for s in self.servos},
                       "temperature": {s: [] for s in self.servos}, "position": {s: [] for s in self.servos}}
        self.exchange_us = {n: 0 for n in self.wires}
        self._cycles = 0
        self._plan = None
        self._rx_wake = False
        self._alive = False
        self._fast = fast
        self._wires_by_index = [self.wires[n] for n in m["bus"]["names"]]
        for w in self._wires_by_index:
            self._hook_rx(w.host)
        self.senses = None
        if floor_state is not None:
            self.senses = senses_mod.FakeSenses(self.clock, self.model, noise_seed, floor_state,
                                                on_sample=lambda: self.clock.schedule(self.clock.now, self._run_body))
        self.body = bl.Body(self._bus_send, self._bus_recv, lambda: self.clock.now, self._power, self._send, self.lib,
                            sense=self.senses.fill if self.senses is not None else None)
        # the servos and the floor step on the clock; the body is called when it asked, and when bytes arrive
        self._sleepy = sleepy_servos
        self._awake = set(self.servos)
        self._ticks = 0
        if sleepy_servos:
            for sid, sv in self.servos.items():
                self._wake_on_touch(sid, sv)
        self.clock.schedule(self.clock.now + servo_us, self._servo_tick)
        if floor is not None:
            self.clock.schedule(self.clock.now + floor_us, self._floor_tick)
        self.clock.schedule(self.clock.now, self._sample)
        self.clock.schedule(self.clock.now, self._run_body)

    # --- the five functions of the border -------------------------------------------------------
    def _bus_send(self, bus, data):
        self._wires_by_index[bus].host.write(data)

    def _bus_recv(self, bus, limit):
        return self._wires_by_index[bus].host.read(limit)

    def _power(self, on):
        self.timeline.append({"t_us": self.clock.now, "what": "power", "on": bool(on)})
        self.hub.set_main(on)

    def _send(self, m):
        e = {"t_us": self.clock.now, "what": "out", "kind": ("", "state", "telemetry", "event")[m.kind]}
        if m.kind == bl.MSG_STATE:
            e.update(state=bl.STATE_NAMES[m.state], moving=bool(m.moving), fault=bl.REPORT_NAMES[m.fault])
        elif m.kind == bl.MSG_TELEMETRY:
            e.update(state=bl.STATE_NAMES[m.state], voltage_v=round(m.voltage_v, 2), hottest_c=m.hottest_c,
                     hottest_servo=m.hottest_servo, contact=list(m.contact), load=list(m.load),
                     cycle_us=list(m.cycle_us), failed_packets=list(m.failed_packets), overruns=m.overruns)
            if m.sensors:
                e.update(pressure_kpa=[round(x, 3) for x in m.pressure_kpa], foot_touch=list(m.foot_touch),
                         foot_trusted=list(m.foot_trusted), foot_saturated=list(m.foot_saturated),
                         cop_mm=[round(m.cop_x_mm, 2), round(m.cop_y_mm, 2)] if m.cop_valid else None,
                         roll_sensed_rad=round(m.roll_sensed_rad, 5), pitch_sensed_rad=round(m.pitch_sensed_rad, 5),
                         feet_age_us=m.feet_age_us, imu_age_us=m.imu_age_us)
        else:
            e.update(event=bl.REPORT_NAMES[m.event], servo=m.servo, bus=m.bus)
        self.timeline.append(e)
        if self.on_out is not None:
            self.on_out(m)

    # --- the loop -------------------------------------------------------------------------------
    def _hook_rx(self, host):
        plain = host.rx

        def rx(byte, time_us):
            if self._fast:
                host._rx.append(byte)
            else:
                plain(byte, time_us)
            if not self._rx_wake:
                self._rx_wake = True
                self.clock.schedule(self.clock.now + self.rx_latency_us, self._run_body)
        host.rx = rx

    def _run_body(self):
        self._rx_wake = False
        wanted = self.body.run()
        wanted = max(int(wanted), self.clock.now + 1)
        if self._plan is not None and self._plan[0] == wanted:
            return
        if self._plan is not None:
            Clock.cancel(self._plan[1])
        self._plan = (wanted, self.clock.schedule(wanted, self._run_planned)) if wanted < 2 ** 62 else None
        self._note_cycle()

    def _run_planned(self):
        self._plan = None
        self._run_body()

    def _note_cycle(self):
        """At the end of a control cycle: close the exchange of each bus, as counted on the wire."""
        st = self.body.status()
        if st.cycles != self._cycles:
            self._cycles = st.cycles
            for n, w in self.wires.items():
                self.exchange_us[n] = w.exchange_end()
                w.exchange_begin()

    SLEEP_TICKS = 20

    def _wake_on_touch(self, sid, sv):
        for name in ("write_mem", "set_external_torque", "set_supply_voltage", "set_silent", "set_power",
                     "set_temperature"):
            def touched(*a, _plain=getattr(sv, name), **k):
                self._awake.add(sid)
                return _plain(*a, **k)
            setattr(sv, name, touched)

    @staticmethod
    def _quiet(s):
        return (s.speed == 0.0 and s.ext_torque == 0.0 and not s.latched and not s._protect_off
                and s._overload_s == 0.0 and s._overcurrent_s == 0.0
                and (not s.torque_on or abs(s.goal_position() - s.position) < 0.5))

    def _servo_tick(self):
        if not self._sleepy:
            for s in self.servos.values():
                s.step(self.servo_us)
        else:
            self._ticks += 1
            for sid in sorted(self._awake):
                sv = self.servos[sid]
                sv.step(self.servo_us)
                if self._quiet(sv):
                    self._awake.discard(sid)
            if self._ticks % self.SLEEP_TICKS == 0:
                for sid, sv in self.servos.items():
                    if sid not in self._awake:
                        sv.step(self.servo_us * self.SLEEP_TICKS)
        self.clock.schedule(self.clock.now + self.servo_us, self._servo_tick)

    def angles(self):
        """The 24 joint angles, rad, as the servos really are (not as the body read them)."""
        out = []
        for i, leg in enumerate(self.legs):
            for j, sid in enumerate(leg["servos"]):
                out.append(self.lib.brody_servo_angle_from_step(i, j, int(round(self.servos[sid].position))))
        return out

    def _floor_tick(self):
        torques = self.floor(self.angles())
        if torques is not None:
            for sid, t in zip(self.joint_servo, torques):
                self.servos[sid].set_external_torque(t)
        self.clock.schedule(self.clock.now + self.floor_us, self._floor_tick)

    def _sample(self):
        st, s = self.body.status(), self.series
        s["t_us"].append(self.clock.now)
        s["state"].append(bl.STATE_NAMES[st.state])
        s["voltage_v"].append(round(st.voltage_v, 2))
        s["torque"].append(st.torque)
        s["power"].append(st.power)
        s["overruns"].append(st.overruns)
        for n, i in self.bus_ids.items():
            s["exchange_us"][n].append(self.exchange_us[n])
            s["failed_packets"][n].append(st.failed_packets[i])
        for sid, sv in self.servos.items():
            s["load"][sid].append(round(sv.load, 4))
            s["current"][sid].append(round(sv.current, 4))
            s["temperature"][sid].append(round(sv.temperature, 2))
            s["position"][sid].append(round(sv.position, 1))
        self.clock.schedule(self.clock.now + self.sample_us, self._sample)

    # --- the script: messages from the server, faults ----------------------------------------------
    def send(self, kind, **fields):
        """A message from the server now. `kind` is a name ("hello", "stand", "sit", "twist", "pose", "stop").
        Fields: vx_m_s, vy_m_s, wz_rad_s; z_m, roll_rad, pitch_rad, yaw_rad; version."""
        return self.send_result(kind, **fields) == 0

    def send_result(self, kind, **fields):
        """Like send, but returns what the link answered: 0 if it took the message, else why not (BRODY_LINK_*)."""
        code = getattr(bl, "MSG_" + kind.upper())
        taken = self.body.push(code, **fields)
        self.timeline.append({"t_us": self.clock.now, "what": "in", "kind": kind, "taken": taken == 0, **fields})
        self.clock.schedule(self.clock.now, self._run_body)
        return taken

    def send_at(self, t_us, kind, **fields):
        self.clock.schedule(int(t_us), lambda: self.send(kind, **fields))

    def keep_alive(self, every_s=1.0):
        """A server that is there: a hello every `every_s` seconds of virtual time, until stop_keep_alive()."""
        self._alive = True

        def beat():
            if self._alive:
                self.send("hello", version=1)
                self.clock.schedule(self.clock.now + int(every_s * 1e6), beat)
        beat()

    def stop_keep_alive(self):
        self._alive = False

    def blow_fuse(self, leg, at=None):
        """The fuse of leg `leg` (index in brody_legs[]) opens: its three servos have no power."""
        self.faults._when(at, "leg %s fuse blown" % self.legs[leg]["name"], lambda: self.hub.blow(leg))

    def leak_hose(self, leg, at=None):
        """The hose of the pressure sensor of foot `leg` (index in brody_legs[]) leaks: its pressure falls to zero with a
        time constant of `feet.leak_tau`, whatever the load."""
        if self.senses is None:
            raise ValueError("this world has no senses")
        self.faults._when(at, "hose of foot %s leaks" % self.legs[leg]["name"],
                          lambda: self.senses.leak(leg))

    def stop_imu(self, at=None):
        """The inertial sensor stops giving samples (from `at`, now if None): the body is left with an old reading."""
        if self.senses is None:
            raise ValueError("this world has no senses")
        self.faults._when(at, "inertial sensor stops", self.senses.stop_imu)

    def start_imu(self, at=None):
        if self.senses is None:
            raise ValueError("this world has no senses")
        self.faults._when(at, "inertial sensor gives samples again", self.senses.start_imu)

    def run_until(self, t_us):
        self.clock.run_until(int(t_us))

    def run_for(self, seconds):
        self.clock.run_until(self.clock.now + int(round(seconds * 1e6)))

    def run_while(self, cond, limit_s=60.0):
        """Run until cond(world) is true (checked after every event) or `limit_s` of virtual time has passed;
        returns whether cond held."""
        end = self.clock.now + int(limit_s * 1e6)
        while self.clock.now < end:
            if cond(self):
                return True
            if not self.clock.run_next():
                break
        return cond(self)

    # --- the views ---------------------------------------------------------------------------------
    def state(self):
        return bl.STATE_NAMES[self.body.status().state]

    def messages(self, what=None, kind=None):
        return [e for e in self.timeline
                if (what is None or e["what"] == what) and (kind is None or e.get("kind") == kind)]

    def events(self, name=None):
        return [e for e in self.messages("out", "event") if name is None or e["event"] == name]

    def all_timeline(self):
        """The timeline with the scripted faults, in time order."""
        extra = [{"t_us": t, "what": "fault", "text": text} for t, text in self.faults.events]
        return sorted(self.timeline + extra, key=lambda e: e["t_us"])

    def wire_bytes(self):
        return {n: w.wire_bytes() for n, w in self.wires.items()}
