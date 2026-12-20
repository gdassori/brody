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

    # --- commands -----------------------------------------------------------------------------
    def send(self, kind, **fields):
        """A message of the server: `send("twist", vx=0.05, vy=0, wz=0)`."""
        self._send({"t": kind, "v": PROTOCOL_VERSION, **fields})
        if kind == "hello":
            self._last_hello_us = self.time_us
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

    def sync(self, seconds=3.0):
        """Learn the state of the body: read until a state or a telemetry message has come."""
        end = self.time_us + seconds * 1e6
        for _ in self.messages():
            if self.state is not None or self.time_us >= end:
                break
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
        walking = False
        end = self.time_us + seconds * 1e6
        self.twist(vx, vy, wz)
        for _ in self.messages(twist=(vx, vy, wz)):
            walking = walking or self.state == "walking"
            if self.time_us >= end:
                break
            if self.state in ("fault", "sitting down", "rest"):
                return False
        self.twist(0.0, 0.0, 0.0)
        ok = self.wait_state("standing", 15.0)
        return ok and (walking or (vx == 0 and vy == 0 and wz == 0))

    def do_pose(self, z, roll, pitch, yaw, settle_s=1.5):
        """Stand if needed, give the pose and watch `settle_s` of the body's time: True if no `pose_refused` came and
        the body still stands."""
        if not self.do_stand():
            return False
        before = len(self.events)
        self.pose(z, roll, pitch, yaw)
        self.run_for(settle_s)
        refused = [e for e in self.events[before:] if e["event"] == "pose_refused"]
        return not refused and self.state == "standing"
