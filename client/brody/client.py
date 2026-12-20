"""A client that speaks the body protocol: connect, hello, commands, the messages of the body as dicts, and the
keep-alive that a walk needs.

Every wait counts in the time of the body (`time_us` of its messages), not of the PC: an emulated body that runs
fast or slow is no problem, and the keep-alive is never late. `recv_timeout_s` is a guard on the wall clock for a
body that says nothing at all."""
import contextlib
import json

from websockets.exceptions import ConnectionClosed
from websockets.sync.client import connect

PROTOCOL_VERSION = 1
TWIST_PERIOD_S = 0.09       # a twist is valid for 0.5 s: renewed with every telemetry (every 0.1 s), in the time of the body
HELLO_PERIOD_S = 1.0        # the link is lost after 5 s of silence: a hello at least this often when nothing else is sent
STATES = ("rest", "standing up", "standing", "walking", "sitting down", "fault")


class ProtocolError(Exception):
    """The body answered with an `error` message, or the session could not be opened."""

    def __init__(self, code, field=None):
        super().__init__(code if not field else "%s (%s)" % (code, field))
        self.code, self.field = code, field


class BodyClient:
    def __init__(self, url, token="emu", role="command", recv_timeout_s=15.0, on_message=None):
        """`on_message(msg)` is called for every message of the body that goes through `messages()` (a printer, a log)."""
        self.url, self.token, self.role_asked = url, token, role
        self.recv_timeout_s = recv_timeout_s
        self.on_message = on_message
        self.role = None            # what the body gave: "command" or "watch"
        self.state = None           # the last state seen, a name of STATES
        self.moving = False
        self.fault = None
        self.telemetry = None       # the last telemetry message
        self.events = []            # every event seen
        self.time_us = 0            # the clock of the body, from the last message that carries it
        self._last_hello_us = None
        self._hellos_sent = 0       # every hello is answered with a hello: the count tells which answer is which
        self._hellos_answered = 0
        self._hello_time_us = 0     # the clock of the body in the last answer
        self._last_twist_us = None
        self._ws = None

    # --- connection ---------------------------------------------------------------------------
    def connect(self):
        """Open the connection and the session. Raises ProtocolError if the body refuses the hello."""
        self._stack = contextlib.ExitStack()
        self._ws = self._stack.enter_context(connect(self.url, open_timeout=10, max_size=65536))
        self._send({"t": "hello", "v": PROTOCOL_VERSION, "token": self.token, "role": self.role_asked})
        msg = self._recv()
        if msg.get("t") == "error":
            self.close()
            raise ProtocolError(msg.get("code"), msg.get("field"))
        if msg.get("t") != "hello" or msg.get("v") != PROTOCOL_VERSION:
            self.close()
            raise ProtocolError("unexpected_answer", msg.get("t"))
        self.role = msg["role"]
        self._hellos_sent = self._hellos_answered = 1
        self._hello_time_us = msg.get("time_us", 0)
        return self

    def close(self):
        if self._ws is not None:
            try:
                self._stack.close()
            except Exception:  # noqa: BLE001
                pass
            self._ws = None

    def __enter__(self):
        return self.connect()

    def __exit__(self, *exc):
        self.close()

    # --- the wire -----------------------------------------------------------------------------
    def _send(self, obj):
        self._ws.send(json.dumps(obj, separators=(",", ":")))

    def _recv(self):
        try:
            raw = self._ws.recv(timeout=self.recv_timeout_s)
        except TimeoutError:
            raise TimeoutError("the body said nothing for %g s (wall clock)" % self.recv_timeout_s) from None
        except ConnectionClosed as e:
            raise ConnectionError("the body closed the connection: %s" % e) from None
        return json.loads(raw)

    def _note(self, msg):
        t = msg.get("t")
        if "time_us" in msg:
            self.time_us = max(self.time_us, msg["time_us"])
        if t in ("state", "telemetry"):
            self.state, self.moving, self.fault = msg["state"], msg["moving"], msg["fault"]
            if t == "telemetry":
                self.telemetry = msg
        elif t == "event":
            self.events.append(msg)
        elif t == "hello":
            self.role = msg["role"]
            self._hellos_answered += 1
            self._hello_time_us = msg.get("time_us", self._hello_time_us)

    # --- commands -----------------------------------------------------------------------------
    def send(self, kind, **fields):
        """A message of the server: `send("twist", vx=0.05, vy=0, wz=0)`."""
        self._send({"t": kind, "v": PROTOCOL_VERSION, **fields})
        if kind == "hello":
            self._last_hello_us = self.time_us
            self._hellos_sent += 1
        if kind == "twist":
            self._last_twist_us = self.time_us

    def hello(self):
        self.send("hello", token=self.token, role=self.role_asked)

    def stand(self):
        self.send("stand")

    def sit(self):
        self.send("sit")

    def stop(self):
        self.send("stop")

    def twist(self, vx, vy, wz):
        self.send("twist", vx=vx, vy=vy, wz=wz)

    def pose(self, z, roll, pitch, yaw):
        self.send("pose", z=z, roll=roll, pitch=pitch, yaw=yaw)

    # --- the messages of the body -------------------------------------------------------------
    def messages(self, keep_alive=True, twist=None):
        """Every message of the body, as a dict, until the connection closes. Raises ProtocolError for an `error`
        message. With `keep_alive` the body hears from us at least every second of its time (a hello; a client that only
        reads does not send one); `twist=(vx, vy, wz)` is also renewed every 0.2 s of its time, for a walk."""
        while True:
            try:
                msg = self._recv()
            except ConnectionError:
                return
            self._note(msg)
            if self.on_message:
                self.on_message(msg)
            if msg.get("t") == "error":
                raise ProtocolError(msg.get("code"), msg.get("field"))
            if self.role == "command":
                self._renew(keep_alive, twist)
            yield msg

    def _renew(self, keep_alive, twist):
        now = self.time_us
        if twist is not None and (self._last_twist_us is None or now - self._last_twist_us >= TWIST_PERIOD_S * 1e6):
            self.twist(*twist)
        elif keep_alive and (self._last_hello_us is None or now - self._last_hello_us >= HELLO_PERIOD_S * 1e6):
            self.hello()

    def wait_state(self, names, seconds, twist=None, keep_alive=True):
        """Read until the body is in one of `names`; False if `seconds` of its time pass first (or it closes)."""
        names = (names,) if isinstance(names, str) else tuple(names)
        if self.state in names:
            return True
        end = self.time_us + seconds * 1e6
        for _ in self.messages(keep_alive, twist):
            if self.state in names:
                return True
            if self.time_us >= end:
                return False
        return False

    def run_for(self, seconds, twist=None, keep_alive=True):
        """Read (and keep the body company) for `seconds` of the body's time; returns the messages seen."""
        seen, end = [], self.time_us + seconds * 1e6
        for msg in self.messages(keep_alive, twist):
            seen.append(msg)
            if self.time_us >= end:
                break
        return seen

    def barrier(self, settle_s=0.1):
        """Say hello and read on until the body has answered it and a message later than the answer by `settle_s` has
        come: everything that the body made of what was sent before is then in `state`, `events` and the rest. (The
        messages that were already on their way when we sent are older than the answer, and are read on the way.)"""
        self.hello()
        want = self._hellos_sent
        for _ in self.messages(keep_alive=False):
            if self._hellos_answered >= want and self.time_us >= self._hello_time_us + settle_s * 1e6:
                return True
        return False

    def sync(self):
        """Learn the state of the body now."""
        self.barrier()
        return self.state

    # --- what brodyctl does, as methods -------------------------------------------------------
    def do_stand(self, seconds=30.0):
        self.sync()
        if self.state == "standing":
            return True
        if self.state in ("rest",):
            self.stand()
        return self.wait_state("standing", seconds)

    def do_sit(self, seconds=30.0):
        self.sync()
        if self.state == "rest":
            return True
        self.sit()
        return self.wait_state("rest", seconds)

    def do_stop(self, seconds=10.0):
        self.sync()
        self.stop()
        return self.wait_state(("standing", "rest", "fault"), seconds) and self.state != "fault"

    def do_walk(self, vx, vy, wz, seconds):
        """Stand if needed, walk for `seconds` of the body's time at (vx, vy, wz), and stop. True if the body walked
        (it was seen in the state `walking`; a walk of zeros need not) and is standing again at the end."""
        if not self.do_stand():
            return False
        moving = vx != 0 or vy != 0 or wz != 0
        began = None               # the time of the body when it was first seen walking: the walk is counted from there
        waited = 0                 # messages read while it did not walk yet (ten a second): about 15 s of the body's time
        self.twist(vx, vy, wz)
        for _ in self.messages(twist=(vx, vy, wz)):
            if self.state in ("fault", "sitting down", "rest"):
                return False
            if began is None:
                waited += 1
                if self.state == "walking":
                    began = self.time_us
                elif waited > (150 if moving else seconds * 10):   # (a walk of zeros never shows `walking`: it lasts the time asked)
                    break
            if began is not None and self.time_us >= began + seconds * 1e6:
                break
        self.twist(0.0, 0.0, 0.0)
        ok = self.wait_state("standing", 15.0)
        return ok and (began is not None or not moving)

    def do_pose(self, z, roll, pitch, yaw, settle_s=10.0):
        """Stand if needed, give the pose and wait for the body to settle in it (standing, not moving: a body that has
        just stopped walking first brings its feet back): True if no `pose_refused` came and it settled."""
        if not self.do_stand():
            return False
        before = len(self.events)
        self.pose(z, roll, pitch, yaw)
        self.barrier()              # the body has taken it: `moving` is on, or the refusal is here
        end = self.time_us + settle_s * 1e6
        for _ in self.messages():
            if any(e["event"] == "pose_refused" for e in self.events[before:]):
                return False
            if (self.state == "standing" and not self.moving) or self.time_us >= end:
                break
        refused = [e for e in self.events[before:] if e["event"] == "pose_refused"]
        return not refused and self.state == "standing" and not self.moving
