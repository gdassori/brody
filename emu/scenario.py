"""A scenario of the emulator: a small Python file with a script and its checks (docs/emulation.md, "Scenarios").

A scenario file in emu/scenarios/ has this shape (see stand_sit.py):

    NAME = "stand_sit"
    DESCRIPTION = "one line"

    def script(sim):               # things with a time, run in order on the virtual clock
        sim.send("hello", version=1)
        sim.keep_alive()
        sim.run_for(0.5)
        sim.send("stand")
        sim.wait_state("standing", 15)

    @check("starts-on-belly", "body", "The body starts on its belly")
    def starts_on_belly(r):        # reads the finished run `r`
        return ok("...") or bad("...", t=1.2) or skip("why")

`Sim` is what a script drives: the world of emu/world.py with the floor under it and the battery behind it.
`Run` is what a check reads: the finished sim, with the ticks of the floor and the frames kept for the trace.
A check returns `ok(detail)`, `bad(detail)` or `skip(why)`; `t=` (seconds) says the instant it concerns.
"""
import importlib
import math
import sys
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import brodylib as bl  # noqa: E402
import floor as floor_mod  # noqa: E402
import senserec  # noqa: E402
import world as world_mod  # noqa: E402

FRAME_US = 50_000                # a frame of the trace every 50 ms (20 a second)
# The battery: the supply voltage of every servo is the nominal voltage of the model minus a drop in proportion to the
# total current the 24 servos draw. The resistance of the pack, its fuse, the hub and the wires is not in the parameter
# file and nothing measured it (the pack is chosen at phase 6).
BATTERY_RESISTANCE_OHM = 0.15    # estimate
JOINT_KEYS = ("coxa", "femur", "tibia")
FLOORS = ("quasi-static",)


@dataclass
class Result:
    status: str
    detail: str
    t: float = None


def ok(detail, t=None):
    return Result("pass", detail, t)


def bad(detail, t=None):
    return Result("fail", detail, t)


def skip(why):
    return Result("skip", why)


@dataclass
class Check:
    id: str
    part: str
    title: str
    fn: object

    def __call__(self, run):
        return self.fn(run)


def check(cid, part, title=None):
    """Marks a function of the finished run as a check; the scenario lists its checks in CHECKS, in order."""
    def mark(fn):
        return Check(cid, part, title, fn)
    return mark


def load_scenario(name):
    if not name.isidentifier():
        raise SystemExit("run.py: %r is not a scenario name" % name)
    try:
        return importlib.import_module("scenarios." + name)
    except ModuleNotFoundError as e:
        if e.name == "scenarios." + name:
            names = sorted(p.stem for p in (HERE / "scenarios").glob("*.py") if p.stem != "__init__")
            raise SystemExit("run.py: no scenario %r (there are: %s)" % (name, ", ".join(names)))
        raise


class Sim:
    """The world, the floor under it and the battery behind it, with what a script needs."""

    def __init__(self, seed=1, floor="quasi-static", ground=None):
        if floor not in FLOORS:
            raise ValueError("unknown floor %r" % floor)
        self.floor = floor_mod.QuasiStaticFloor()
        self.floor.set_ground(ground)    # None or no piece: the flat floor, with nothing of the ground in the run
        self.ground_events = []      # (t_us, kind, leg, value, text): what the ground did (emu/floor.py, "the events of the ground")
        self.world = world_mod.World(noise_seed=seed, floor=self._floor_step, floor_state=lambda: self.last)
        w = self.world
        self.model = w.model
        self.supply_nominal = self.model["servo"]["voltage_nominal"]
        self.limits = [self.model["limits"][k] for k in JOINT_KEYS]
        self.battery_v = self.supply_nominal
        self._supply = self.supply_nominal
        self.ticks = []              # one row for each step of the floor, see _floor_step
        self.frames = []             # (t_us, FloorState, battery volts, total amps) every 50 ms
        self.floor_events = []       # (t_us, text, part)
        self.sense = senserec.SenseLog(w)   # what the senses said, kept for the run (emu/senserec.py)
        self._step_floor(w.angles())  # the state at t = 0
        self.t_end_us = 0
        self.params = {}             # --param key=value of run.py, for a scenario that takes parameters

    # --- the floor and the battery under the world -------------------------------------------------
    def _floor_step(self, angles):
        return self._step_floor(angles)

    def _step_floor(self, angles):
        w = self.world
        t = w.clock.now
        st = self.floor.step(angles)
        self.last = st               # the latest state of the floor, for a script that steers by the pose
        amps = sum(s.current for s in w.servos.values())      # the fake servo's current is in amperes
        self.battery_v = self.supply_nominal - BATTERY_RESISTANCE_OHM * amps if amps else self.supply_nominal
        volts = round(self.battery_v, 2)
        if volts != self._supply:
            self._supply = volts
            for s in w.servos.values():
                s.set_supply_voltage(volts)
        deg = [math.degrees(a) for a in angles]
        lim = min(min(a - self.limits[i % 3][0], self.limits[i % 3][1] - a) for i, a in enumerate(deg))
        scrub = max((st.scrub[i] for i in range(8) if st.foot_force[i] > 0), default=0.0)
        self.ticks.append((t, lim, scrub, st.margin, amps, st.tilt))
        for text in st.events:
            self.floor_events.append((t, text, _event_part(text)))
        for kind, leg, value, text in st.ground_events:
            self.ground_events.append((t, kind, leg, value, text))
        self.sense.record_tick(t, st)
        if t % FRAME_US == 0:
            self.frames.append((t, st, self.battery_v, amps))
            self.sense.record_frame(t, st)
        return st.joint_torque

    # --- the script ------------------------------------------------------------------------------------
    @property
    def now(self):
        return self.world.clock.now / 1e6

    def pose(self):
        """The pose of the body now, as the floor gives it: x, y, z, yaw, pitch, roll (mm and radians)."""
        return self.last.pose

    def send(self, kind, **fields):
        return self.world.send(kind, **fields)

    def keep_alive(self, every_s=1.0):
        self.world.keep_alive(every_s)

    def stop_keep_alive(self):
        self.world.stop_keep_alive()

    def run_for(self, seconds):
        self.world.run_for(seconds)

    def wait_state(self, state, limit_s=30.0):
        """Run until the body is in `state`; False if it is not there after `limit_s`."""
        return self.world.run_while(lambda w: w.state() == state, limit_s)

    def wait_until(self, cond, limit_s=30.0):
        return self.world.run_while(cond, limit_s)

    @property
    def ground(self):
        """The ground of pieces under the floor, or None if it is flat."""
        return self.floor.ground

    def set_ramp(self, degrees, axis_deg=0.0):
        """The environment: the floor is a ramp of `degrees`, turned about the horizontal axis at `axis_deg` (counter-clockwise
        from x; for 0 the +y side rises). The frame of the run stays the plane of the floor; 0 makes it level again."""
        self.floor.set_ramp(math.radians(degrees), math.radians(axis_deg))
        text = ("the floor is a ramp of %g degrees, turned about the axis at %g degrees" % (degrees, axis_deg)) if degrees else "the floor is level"
        self.floor_events.append((self.world.clock.now, text, "body"))

    def turn_over(self, roll_deg=0.0, pitch_deg=0.0):
        """The environment: someone lifts the body and holds it at this roll and pitch against the floor. The feet carry
        nothing and the floor does not move the body until `put_back`."""
        self.floor.hold_pose(math.radians(roll_deg), math.radians(pitch_deg))
        self.floor_events.append((self.world.clock.now, "someone lifts the body and turns it: roll %g, pitch %g degrees" % (roll_deg, pitch_deg), "body"))

    def put_back(self):
        """The environment: the body is put down where it was, the way it stood."""
        self.floor.release()
        self.floor_events.append((self.world.clock.now, "someone puts the body back on the floor", "body"))

    def silence(self, servo):
        """The servo stops answering now."""
        self.world.faults.silence(servo)

    def unsilence(self, servo):
        self.world.faults.unsilence(servo)

    def finish(self):
        """Close the run on a frame of the trace (a multiple of 50 ms)."""
        end = -(-self.world.clock.now // FRAME_US) * FRAME_US
        self.world.run_until(end)
        self.t_end_us = end
        return Run(self)


def _event_part(text):
    if "slips" in text or text.startswith(("a foot touches early", "a foot hits", "a foot finds nothing")):
        return "feet"
    if "tips" in text or text.startswith(("the body tilts", "the centre of mass leaves")):
        return "stability"
    return "body"


EVENT_PARTS = {"servo_fault": "safety", "bus_fault": "safety", "battery_low": "safety", "idle_timeout": "safety",
               "link_lost": "link", "tipped": "stability", "edge": "gait", "imu_stale": "safety", "foot_no_floor": "feet",
               "level_limit": "stability"}


def contract_timeline(sim):
    """The timeline of the run as docs/campaign/run-json.md writes it: [{t, actor, part, what}], in order of time.
    The keep-alive `hello` of the server is written once; the telemetry is in the series, not here."""
    out, hellos, last_state = [], 0, None
    w = sim.world

    def add(t_us, actor, part, what):
        out.append({"t": t_us / 1e6, "actor": actor, "part": part, "what": what})
    for e in w.all_timeline():
        t, what = e["t_us"], e["what"]
        if what == "in":
            if e["kind"] == "hello":
                hellos += 1
                if hellos > 1:
                    continue
            args = ", ".join("%s %g" % (k, e[k]) for k in e if k not in ("t_us", "what", "kind", "taken"))
            add(t, "host", "link" if e["kind"] == "hello" else "body",
                "command: %s%s%s" % (e["kind"], " " + args if args else "", "" if e["taken"] else " (not taken)"))
        elif what == "out" and e["kind"] == "state":
            if e["state"] != last_state:
                add(t, "body", "body", "state: %s" % e["state"])
                last_state = e["state"]
        elif what == "out" and e["kind"] == "event":
            ev = e["event"]
            where = " servo %d on bus %s" % (e["servo"], "AB"[e["bus"]]) if e["servo"] else ""
            add(t, "body", EVENT_PARTS.get(ev, "body"), "event: %s%s" % (ev, where))
        elif what == "power":
            add(t, "body", "power", "power %s" % ("on" if e["on"] else "off"))
        elif what == "fault":
            add(t, "env", "servo" if "servo" in e["text"] else "system", e["text"])
    for t, leg, trusted in sim.sense.trust_changes():
        add(t, "body", "feet", "sensor of foot %s is %s" % (w.legs[leg]["name"], "trusted again" if trusted else "not trusted"))
    for t, text, part in sim.floor_events:
        if t:                        # what the floor says at t = 0 is the body being put down, not an event
            add(t, "env", part, text)
    out.sort(key=lambda e: e["t"])  # stable: events of one instant keep their order
    return out


class Run:
    """The finished run, as a check reads it. Times are in seconds unless the name says `_us`."""

    def __init__(self, sim):
        self.sim, self.world, self.model = sim, sim.world, sim.model
        self.duration = sim.t_end_us / 1e6
        self.ticks = sim.ticks
        self.frames = sim.frames
        self.sense = sim.sense
        s = sim.world.series
        self.t_series = [t / 1e6 for t in s["t_us"]]
        self.timeline = contract_timeline(sim)

    def state_changes(self):
        """[(t, state)]: the states the body reported, a repeat taken once."""
        out = []
        for e in self.world.messages("out", "state"):
            if not out or out[-1][1] != e["state"]:
                out.append((e["t_us"] / 1e6, e["state"]))
        return out

    def state_at(self, t):
        cur = None
        for tc, s in self.state_changes():
            if tc <= t:
                cur = s
        return cur

    def first_time(self, state, after=0.0):
        for tc, s in self.state_changes():
            if s == state and tc >= after:
                return tc
        return None

    def events(self, name=None):
        """The events the body sent: [{t, event, servo, bus}]."""
        return [dict(e, t=e["t_us"] / 1e6) for e in self.world.events(name)]

    def injected(self, text):
        """Times (s) of the injected faults whose text contains `text`."""
        return [t / 1e6 for t, x in self.world.faults.events if text in x]

    def series(self, name, servo=None, bus=None):
        s = self.world.series
        if servo is not None:
            return s[name][servo]
        if bus is not None:
            return s[name][bus]
        return s[name]

    def frame_rows(self, t0, t1):
        """The kept frames with t0 <= t <= t1: [(t, FloorState)]."""
        return [(t / 1e6, st) for t, st, _v, _a in self.frames if t0 <= t / 1e6 <= t1]

    def tick_rows(self, t0=0.0, t1=1e9):
        return [r for r in self.ticks if t0 <= r[0] / 1e6 <= t1]
