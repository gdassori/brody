"""One half-duplex wire, at the baud rate of the model, on the virtual clock.

Each byte takes `bits_per_byte` bit times (10 us at 1 Mbit/s). A byte is heard by every device on
the wire when its last bit has gone (the time `start + byte time`). If two devices send at the same
moment, the bytes that overlap in time are damaged, for everybody. The wire counts bytes, packets and
damaged bytes, and measures the duration of an exchange on the virtual clock.

A device on the wire is any object with `rx(byte, time_us)`. The host side is `Wire.host`, a
non-blocking endpoint: `write()` queues bytes from the present time, `read()` returns what has
arrived so far, and nothing waits. This is the shape the C driver of task 2.11 is given.
"""

# What a damaged byte is made of: the XOR of every byte that overlapped, then this mask. Fixed, so a
# run is the same every time; it is never zero in the end, so a damaged byte always differs.
DAMAGE_MASK = 0xA5


class HostPort:
    """The host end of the wire (the controller's serial port). Non-blocking.

    `hear_own` is False by default: the adapter between the controller and the bus (a tri-state
    buffer, hardware.md "The bus adapter") does not echo what the controller sends, and the maker's
    library clears its input before every write and does not skip an echo. Set it True to model a
    plain wired-OR line; the host then hears its own bytes, as every other device does.
    """

    def __init__(self, wire, hear_own=False):
        self.wire = wire
        self.hear_own = hear_own
        self._rx = bytearray()
        self.arrivals = []  # (time_us, byte) of everything heard, for tests

    def write(self, data):
        """Queue bytes on the wire from the present time (after the host's own earlier bytes)."""
        data = bytes(data)
        self.wire.transmit(self, data)
        return len(data)

    def read(self, n=None):
        """The bytes that have arrived so far (at most n); they are removed."""
        if n is None or n >= len(self._rx):
            out, self._rx = bytes(self._rx), bytearray()
        else:
            out, self._rx = bytes(self._rx[:n]), self._rx[n:]
        return out

    @property
    def available(self):
        return len(self._rx)

    def clear(self):
        self._rx.clear()

    def rx(self, byte, time_us):
        self._rx.append(byte)
        self.arrivals.append((time_us, byte))


class Wire:
    def __init__(self, clock, model_bus, name="A", hear_own=False):
        self.clock = clock
        self.name = name
        self.baud = model_bus["baud"]
        self.byte_us = model_bus["bits_per_byte"] * 1000000 // self.baud
        self.devices = []
        self.host = HostPort(self, hear_own)
        self.devices.append(self.host)
        self._busy_until = {}  # sender -> time its queued bytes end
        self._slots = []  # (start, end, sender, value) of recent bytes, for overlap checks
        self.noise_rate = 0.0
        self.noise_rng = None
        self.noise_senders = None
        # counters
        self.bytes = 0
        self.packets = 0
        self.damaged_bytes = 0
        self.log = []  # (end_time_us, sender name, sent value, heard value, damaged)
        self.exchanges = []  # durations in us of the finished exchanges
        self._ex = None

    def attach(self, device):
        self.devices.append(device)

    def set_noise(self, rate, rng=None, senders=None):
        """Damage each byte (of `senders` only, if given) with probability `rate`, from the seeded `rng`."""
        if rate > 0 and rng is None:
            raise ValueError("a noisy line needs a seeded random generator")
        self.noise_rate = float(rate)
        self.noise_rng = rng
        self.noise_senders = None if senders is None else set(senders)

    def transmit(self, sender, data, at=None):
        """Queue a packet from `sender`, starting at `at` (not before now, not before its own earlier bytes)."""
        now = self.clock.now
        start = max(now if at is None else int(at), self._busy_until.get(sender, 0), now)
        self.packets += 1
        for i, value in enumerate(bytes(data)):
            s = start + i * self.byte_us
            e = s + self.byte_us
            self._slots.append((s, e, sender, value))
            if self._ex is None:
                self._ex = [s, e]
            else:
                self._ex[0] = min(self._ex[0], s)
                self._ex[1] = max(self._ex[1], e)
            self.clock.schedule(e, lambda s=s, e=e, sender=sender, value=value: self._deliver(s, e, sender, value))
        self._busy_until[sender] = start + len(data) * self.byte_us
        return start

    def _deliver(self, start, end, sender, value):
        clash = [v for (s, e, who, v) in self._slots if who is not sender and s < end and e > start]
        heard = value
        damaged = False
        if clash:
            for v in clash:
                heard ^= v
            heard ^= DAMAGE_MASK
            damaged = True
        elif self.noise_rate > 0 and (self.noise_senders is None or sender in self.noise_senders):
            if self.noise_rng.random() < self.noise_rate:
                heard = value ^ (1 + self.noise_rng.randrange(255))
                damaged = True
        heard &= 0xFF
        if damaged and heard == value:
            heard ^= DAMAGE_MASK
        self.bytes += 1
        self.damaged_bytes += damaged
        self.log.append((end, getattr(sender, "name", "host"), value, heard, damaged))
        for d in self.devices:
            if d is sender and not (d is self.host and self.host.hear_own):
                continue
            d.rx(heard, end)
        if len(self._slots) > 64:  # forget what can no longer overlap with anything queued
            self._slots = [x for x in self._slots if x[1] > self.clock.now - 10 * self.byte_us]

    # An exchange is what the host does from its first byte to the last byte that anybody sends.
    def exchange_begin(self):
        self._ex = None

    def exchange_end(self):
        """Duration in us on the virtual clock of what was sent since exchange_begin()."""
        if self._ex is None:
            return 0
        d = self._ex[1] - self._ex[0]
        self.exchanges.append(d)
        self._ex = None
        return d

    def wire_bytes(self):
        """The sequence of bytes as heard, with their times: the thing two runs must agree on."""
        return [(t, h) for (t, _, _, h, _) in self.log]
