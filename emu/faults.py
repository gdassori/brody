"""Faults, scripted from outside by time or by call.

Every method acts now, or at `at` (a time in us on the virtual clock). Each one is written in
`events` as (time_us, text), for the timeline of a run.
"""


class Faults:
    def __init__(self, clock, servos=None, wires=None):
        self.clock = clock
        self.servos = servos or {}
        self.wires = wires or {}
        self.events = []

    def _when(self, at, text, fn):
        def run():
            fn()
            self.events.append((self.clock.now, text))
        if at is None or at <= self.clock.now:
            run()
        else:
            self.clock.schedule(at, run)

    def silence(self, servo_id, at=None):
        self._when(at, "servo %d silent" % servo_id, lambda: self.servos[servo_id].set_silent(True))

    def unsilence(self, servo_id, at=None):
        self._when(at, "servo %d answers again" % servo_id, lambda: self.servos[servo_id].set_silent(False))

    def leg_power(self, servo_ids, on, at=None):
        """A leg without power (a blown fuse): its servos are silent and limp."""
        def run():
            for i in servo_ids:
                self.servos[i].set_power(on)
        self._when(at, "leg %s %s" % (list(servo_ids), "powered" if on else "without power"), run)

    def noise(self, bus, rate, rng=None, senders=None, at=None):
        """Damage bytes of the wire at `rate` (0 ends it). `senders`: only the bytes of these devices."""
        self._when(at, "bus %s noise %g" % (bus, rate), lambda: self.wires[bus].set_noise(rate, rng, senders))

    def supply_voltage(self, volts, servo_ids=None, at=None):
        ids = list(self.servos) if servo_ids is None else servo_ids

        def run():
            for i in ids:
                self.servos[i].set_supply_voltage(volts)
        self._when(at, "supply %.1f V" % volts, run)

    def temperature(self, servo_id, celsius, at=None):
        """Put a servo at a temperature (its limit, say). Later calls with a lower value remove the fault."""
        self._when(at, "servo %d at %.0f C" % (servo_id, celsius), lambda: self.servos[servo_id].set_temperature(celsius))
