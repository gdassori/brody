"""What a run records of the senses (docs/campaign/run-json.md, "The senses"): at every step of the floor the touch of
the floor and the touch, the trust and the attitude the body senses (to check them to the millisecond), and at every
frame of the trace (every 50 ms) the pressures, the centre of pressure as sensed and as the floor has it, the attitude.
The body is read as the floor steps, so a sensed value is the one of the latest run of the body, at most one step old.
"""
import math

N_FEET = 8


def floor_cop_body(st):
    """The centre of pressure of the floor in the body frame (x forward, y left, mm): the places of the feet that carry
    weight, weighted by their forces, as the body's own centre of pressure has them. None if nothing carries."""
    f = st.foot_force
    total = float(f.sum())
    if total <= 0.0:
        return None
    yaw = float(st.pose[3])
    c, s = math.cos(yaw), math.sin(yaw)
    rel = st.feet[:, :2] - st.pose[:2]
    bx, by = c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1]
    return float((f * bx).sum() / total), float((f * by).sum() / total)


class SenseLog:
    def __init__(self, world):
        self.world = world
        self.ticks = []     # (t_us, floor touch mask, sensed touch mask, trusted mask, roll, pitch, true roll, true pitch,
                            #  servo contact mask): a bit for each foot, in the order of the legs
        self.frames = []    # one dict for each frame of the trace, see record_frame

    def _status(self):
        w = self.world
        if w.senses is None:
            return None
        s = w.body.senses()
        return s if s.have & 1 else None

    def record_tick(self, t_us, st):
        s = self._status()
        # the attitude the floor gives against true vertical (on a ramp, not the pose of the plate), else the pose
        att = getattr(st, "att", None)
        roll_t, pitch_t = (float(att[0]), float(att[1])) if att is not None else (float(st.pose[5]), float(st.pose[4]))
        true_mask = sum(1 << i for i in range(N_FEET) if st.touch_feet[i])
        cs = self.world.body.status()
        contact = sum(1 << i for i in range(N_FEET) if cs.contact[i])
        if s is None:
            self.ticks.append((t_us, true_mask, 0, 0xFF, 0.0, 0.0, roll_t, pitch_t, contact))
            return
        touch = sum(1 << i for i in range(N_FEET) if s.touch[i])
        trusted = sum(1 << i for i in range(N_FEET) if s.trusted[i])
        self.ticks.append((t_us, true_mask, touch, trusted, s.roll_rad if s.have & 2 else 0.0,
                           s.pitch_rad if s.have & 2 else 0.0, roll_t, pitch_t, contact))

    def record_frame(self, t_us, st):
        s = self._status()
        row = dict(t_us=t_us, state=self.world.state(), weight=float(st.weight), force=float(st.foot_force.sum()),
                   floor_touch=[bool(x) for x in st.touch_feet], floor_cop=floor_cop_body(st))
        if s is None:
            row.update(pressure=[0.0] * N_FEET, full=[0] * N_FEET, touch=[0] * N_FEET, trusted=[1] * N_FEET, cop=None, roll=0.0, pitch=0.0)
        else:
            row.update(pressure=[float(x) for x in s.pressure_kpa], full=[int(x) for x in s.saturated], touch=[int(x) for x in s.touch],
                       trusted=[int(x) for x in s.trusted],
                       cop=(float(s.cop_x_mm), float(s.cop_y_mm)) if s.cop_valid else None,
                       roll=float(s.roll_rad) if s.have & 2 else 0.0, pitch=float(s.pitch_rad) if s.have & 2 else 0.0)
        self.frames.append(row)

    def trust_changes(self):
        """[(t_us, leg, trusted)]: each time the sensor of a foot stops being trusted or is trusted again."""
        out, prev = [], 0xFF
        for t, _tt, _s, trusted, *_ in self.ticks:
            if trusted != prev:
                for i in range(N_FEET):
                    if (trusted ^ prev) >> i & 1:
                        out.append((t, i, bool(trusted >> i & 1)))
                prev = trusted
        return out
