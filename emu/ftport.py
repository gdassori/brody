"""A port for the maker's Python library (third_party/FTServo_Python), on a fake wire.

The library is used as it is. It talks to a `PortHandler`, which opens a pyserial port with
`timeout=0` and reads the wall clock (`time.time()`) for its timeouts. Here:

- `VirtualPortHandler` is a subclass of the library's `PortHandler` (no file of the library is
  edited and nothing is patched): it replaces `setupPort`, so that the serial object is a
  `VirtualSerial` on the host end of a wire, and `getCurrentTime`, so that the library's clock is the
  virtual clock.
- `VirtualSerial.write` queues the bytes on the wire. `VirtualSerial.read` returns what has arrived;
  when nothing has, it moves the virtual clock to the next event, but never past the moment when the
  library's own timeout of the packet expires (plus 2 us), so that a silent bus costs the library
  its timeout in virtual time and no time on the wall.
"""
import math
import pathlib
import sys

THIRD_PARTY = pathlib.Path(__file__).resolve().parents[1] / "third_party" / "FTServo_Python"
if str(THIRD_PARTY) not in sys.path:
    sys.path.insert(0, str(THIRD_PARTY))

from scservo_sdk import PortHandler  # noqa: E402  (the maker's library, from third_party/)


class VirtualSerial:
    def __init__(self, clock, host, handler):
        self.clock, self.host, self.handler = clock, host, handler
        self.is_open = True

    def write(self, data):
        return self.host.write(bytes(data))

    @property
    def in_waiting(self):
        return self.host.available

    def reset_input_buffer(self):
        self.host.clear()

    def close(self):
        self.is_open = False

    def read(self, size=1):
        h = self.handler
        # the library's deadline for this packet, in whole virtual microseconds
        deadline = math.floor((h.packet_start_time + h.packet_timeout) * 1000.0) + 2
        while not self.host.available and self.clock.now < deadline:
            t = self.clock.next_time()
            self.clock.run_until(deadline if t is None or t > deadline else t)
        return self.host.read(size)


class VirtualPortHandler(PortHandler):
    def __init__(self, clock, wire, name=None):
        super().__init__(name or "wire " + wire.name)
        self.clock = clock
        self.wire = wire

    def setupPort(self, cflag_baud):
        self.ser = VirtualSerial(self.clock, self.wire.host, self)
        self.is_open = True
        self.ser.reset_input_buffer()
        self.tx_time_per_byte = (1000.0 / self.baudrate) * 10.0
        return True

    def getCurrentTime(self):
        return self.clock.now / 1000.0  # ms, as the library counts them
