"""The fake senses of the body: eight pressure sensors (one for each foot) and one inertial sensor, fed by the floor
at their own rates on the virtual clock (docs/emulation.md, "The fake senses"; design D13).

Pressure. The floor gives the vertical force of each foot. The air in the bulb carries all of it but the share
that the rubber wall carries (`feet.wall_share`), over the area that touches the floor (`feet.bulb_area`):
    kPa = (1 - wall_share) x force / area, cut at the range of the sensor (40 kPa),
then a hose that leaks (a fault) pulls it to zero with a time constant, and each sensor adds a reading of its own
with no load (`offset`), a slow drift (a random walk) and noise. The converter turns it into signed counts,
clipped at the end of the scale. The eight are sampled together every 25 ms.

Inertial sensor. The pose of the body on the floor (roll, pitch, yaw), the turn rates (the change of the pose
between two samples: the first floor has no dynamics, so these are those of a slow body), and the direction of
gravity in the body axes, each with noise and a fixed bias; the yaw also drifts. One sample every 10 ms.

Not modelled: temperature, the dynamics of the hose (its volume, its delay), the creep of the rubber, the
accelerations of a body that moves fast. The noise comes from a random stream of its own, seeded from the seed of
the run, so that nothing else in a run changes.
"""
import math
import random

N_FEET = 8


class FakeSenses:
    def __init__(self, clock, model, seed, state_fn, on_sample=None):
        """`state_fn()` returns the latest FloorState (emu/floor.py); `on_sample()`, if given, is called after
        every sample of the feet (the world uses it to call the body at once)."""
        self.clock = clock
        self.state_fn = state_fn
        self.on_sample = on_sample
        f, m = model["feet"], model["imu"]
        self.f, self.m = f, m
        # a stream of its own: it is not the one of the wires, and drawing from it changes nothing else
        self.rng = random.Random("senses/%d" % seed)
        self.feet_us = int(round(1e6 / f["sample_rate"]))
        self.imu_us = int(round(1e6 / m["sample_rate"]))
        self.offset = [self.rng.uniform(f["offset"] / 3.0, f["offset"]) for _ in range(N_FEET)]
        self.walk = [0.0] * N_FEET
        self.leak_t0 = [None] * N_FEET
        bias = math.radians(m["attitude_bias"])
        self.att_bias = [self.rng.uniform(-bias, bias) for _ in range(2)]
        rbias = math.radians(m["rate_bias"])
        self.rate_bias = [self.rng.uniform(-rbias, rbias) for _ in range(3)]
        self.yaw_bias = self.rng.uniform(-bias, bias)
        self.max_counts = int(round(f["range"] * f["counts_per_kpa"]))
        # the latest readings: the structure the body is given
        self.foot_counts = [0] * N_FEET
        self.foot_seq = self.imu_seq = 0
        self.foot_time_us = self.imu_time_us = 0
        self.roll = self.pitch = self.yaw = 0.0
        self.rate = [0.0, 0.0, 0.0]
        self.gravity = [0.0, 0.0, -1.0]
        self._prev = None
        self.imu_stopped = False
        self._last_kpa = [0.0] * N_FEET
        clock.schedule(clock.now + self.feet_us, self._feet_tick)
        clock.schedule(clock.now + self.imu_us, self._imu_tick)

    # --- faults ---------------------------------------------------------------------------------------
    def leak(self, leg, at_us=None):
        """The hose of foot `leg` (index in brody_legs[]) leaks from `at_us` (now if None): its pressure falls to
        zero with the time constant `feet.leak_tau`, whatever the load."""
        self.leak_t0[leg] = self.clock.now if at_us is None else at_us

    def stop_imu(self):
        """The inertial sensor gives no new samples: its latest reading stays, and grows old."""
        self.imu_stopped = True

    def start_imu(self):
        self.imu_stopped = False
        self._prev = None

    # --- the pressure of the feet -----------------------------------------------------------------------
    def true_kpa(self, st, leg, t_us):
        """The pressure of a foot as the sensor would read it with no offset, drift or noise."""
        f = self.f
        p = (1.0 - f["wall_share"]) * float(st.foot_force[leg]) / (f["bulb_area"] * 0.1)   # N over cm2 = 10 kPa, so N / (cm2 x 0.1)
        p = min(f["range"], p)
        t0 = self.leak_t0[leg]
        if t0 is not None and t_us >= t0:
            p *= math.exp(-(t_us - t0) / 1e6 / f["leak_tau"])
        return p

    def _feet_tick(self):
        t = self.clock.now
        st = self.state_fn()
        f = self.f
        dt = self.feet_us / 1e6
        step = f["drift"] * math.sqrt(dt)
        for i in range(N_FEET):
            self.walk[i] += self.rng.gauss(0.0, step)
            kpa = self.true_kpa(st, i, t) + self.offset[i] + self.walk[i] + self.rng.gauss(0.0, f["noise"])
            c = int(round(kpa * f["counts_per_kpa"]))
            self.foot_counts[i] = max(0, min(self.max_counts, c))
        self.foot_seq += 1
        self.foot_time_us = t
        self.clock.schedule(t + self.feet_us, self._feet_tick)
        if self.on_sample is not None:
            self.on_sample()

    # --- the inertial sensor ------------------------------------------------------------------------------
    def _imu_tick(self):
        t = self.clock.now
        if self.imu_stopped:
            self.clock.schedule(t + self.imu_us, self._imu_tick)
            return
        st = self.state_fn()
        m = self.m
        yaw = float(st.pose[3])
        # against true vertical: the pose on the floor, or, on a ramp, what the floor says of it (emu/floor.py)
        roll, pitch = st.att if getattr(st, "att", None) is not None else (float(st.pose[5]), float(st.pose[4]))
        dt = self.imu_us / 1e6
        if self._prev is not None:
            p_yaw, p_pitch, p_roll = self._prev
            true_rate = [(roll - p_roll) / dt, (pitch - p_pitch) / dt, (yaw - p_yaw) / dt]
        else:
            true_rate = [0.0, 0.0, 0.0]
        self._prev = (yaw, pitch, roll)
        an, rn, gn = math.radians(m["attitude_noise"]), math.radians(m["rate_noise"]), m["gravity_noise"]
        self.roll = roll + self.att_bias[0] + self.rng.gauss(0.0, an)
        self.pitch = pitch + self.att_bias[1] + self.rng.gauss(0.0, an)
        drift = math.radians(m["yaw_drift"]) * t / 1e6
        raw_yaw = yaw + self.yaw_bias + drift + self.rng.gauss(0.0, an)
        self.yaw = (raw_yaw + math.pi) % (2 * math.pi) - math.pi
        self.rate = [true_rate[k] + self.rate_bias[k] + self.rng.gauss(0.0, rn) for k in range(3)]
        sp, cp, sr, cr = math.sin(pitch), math.cos(pitch), math.sin(roll), math.cos(roll)
        g = [sp + self.rng.gauss(0.0, gn), -cp * sr + self.rng.gauss(0.0, gn), -cp * cr + self.rng.gauss(0.0, gn)]
        n = math.sqrt(sum(x * x for x in g))
        self.gravity = [x / n for x in g]
        self.imu_seq += 1
        self.imu_time_us = t
        self.clock.schedule(t + self.imu_us, self._imu_tick)

    # --- what the body asks for ----------------------------------------------------------------------------
    def fill(self, out):
        """Write the latest readings into a brodylib.Sense."""
        out.foot_time_us, out.imu_time_us = self.foot_time_us, self.imu_time_us
        for i in range(N_FEET):
            out.foot_counts[i] = self.foot_counts[i]
        out.foot_seq, out.imu_seq = self.foot_seq, self.imu_seq
        out.roll_rad, out.pitch_rad, out.yaw_rad = self.roll, self.pitch, self.yaw
        for k in range(3):
            out.rate_rad_s[k] = self.rate[k]
            out.gravity[k] = self.gravity[k]
