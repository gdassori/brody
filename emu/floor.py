"""The first floor: a quasi-static world for the body (docs/emulation.md, "The first floor").

From the 24 joint angles it says how the body rests on the floor, where it goes, which points carry
how much and what each joint feels. It never integrates a force over time: every call finds a pose
of rest, so there is no inertia, no impact and no friction here.

Frames. The room: x forward at the start, y left, z up, origin on the floor, millimetres. The body
("plate frame"): origin at the centre of the lower plate on its underside, axes as the room when the
body is level and unturned. The core's frame (brody/kin.h) has the same axes with the origin
AXIS_ABOVE_UNDERSIDE higher (the height of the femur axes); the kinematics here is written apart from
the core's on purpose, a test compares the two.

Rotations as in docs/campaign/run-json.md: yaw about z (counter-clockwise from above is positive),
pitch about y (positive lowers the nose), roll about x (positive raises the left side); the order is
yaw, then pitch, then roll: R = Rz(yaw) Ry(pitch) Rx(roll).

A ramp (`set_ramp`): the floor is a plane inclined by an angle about an axis in the horizontal plane. The frame of the run
stays the plane of the floor (x and y in the plane, z its normal), so that nothing that draws or checks a run changes;
what changes is where "up" is in that frame: gravity is tilted by the angle, the weight is carried in part by the feet
(the normal part) and in part pulled along the plane (it is taken by the feet without limit: there is no friction here,
so a foot never slides down a ramp, whatever its angle), the centre of mass is judged where it falls along gravity on the
plane, and the inertial sensor reads the attitude of the body against true vertical, not against the plane.
A hand (`hold_pose`): the pose of the body is forced, as if someone lifted and turned it: the feet carry nothing, the
joints feel nothing, and the body is not moved by the floor until `release`.

A ground of pieces (`set_ground`, emu/ground.py): the floor is not one plane but a sill, a step, a ramp that starts at a line, a
carpet that gives under load. Each of the points that may touch (the eight feet and the four belly corners) rests on the height
of the ground under it instead of zero, and the pose of the body, the sharing of the weight, the torques, the margin and the
scrub follow from that. The ground is judged under the points where the body is, so the height under a point is found by a short
iteration (the point moves a little when the body settles); a carpet sinks a point by its force over its stiffness, up to its
limit. What the floor cannot know is an event with a count: a foot that meets the ground before the gait puts it down, a foot
whose path crosses a vertical face (an impact: it is not simulated, the foot is not stopped), a foot put down where the ground is
lower and finds nothing, a body tilted beyond 5 degrees, a centre of mass that leaves the support. The ground and the global ramp
do not go together. The flat floor (no piece) runs the code it always had, byte for byte.

The five steps of one call to `QuasiStaticFloor.step`:
  1. where the feet are (forward kinematics from the model),
  2. how the body rests (height, roll, pitch),
  3. where the body goes (x, y, yaw, and the scrub of each foot),
  4. who carries what (vertical forces),
  5. what each joint feels (the torque the servos read as load).

The numbers marked `estimate` below are not in the parameter file and not in a source.
"""
import math
from types import SimpleNamespace
from dataclasses import dataclass, field
from itertools import combinations

import numpy as np

import model as model_mod

G = 9.80665                  # m/s^2
KGCM_IN_NMM = G * 10.0       # 1 kgf.cm = 9.80665 N x 10 mm

TOUCH_TOL = 1.0              # mm: a point this close to the floor (or closer) touches (docs/emulation.md, a choice)
SLIP_THRESHOLD = 3.0         # mm, estimate: the scrub of a foot above which it slips (one event, then it holds from there)
BELLY_STIFFNESS = 20.0       # estimate: a belly corner (a stiff plate) against a foot (a leg of plastic and gears = 1) when
                             # both touch; weights the "most even" sharing of step 4 so that a body lying on its belly
                             # with its feet on the floor puts the load on the belly
BODY_COM_Z = 23.0            # mm above the underside, estimate: the body mass at the middle of the gap between the plates
                             # (the battery, the heaviest part, sits there); in plan at the centre of the body
MAX_TILT = math.radians(60)  # estimate: a resting pose is looked for only within this angle of level
POSE_SCALE = 100.0           # mm per radian, estimate: roll and pitch against height when "nearest pose" is judged
TIP_MIN_JUMP = 2.0           # mm, estimate (same metric): a change of resting pose smaller than this is not called a tip
EARLY_MIN = 3.0              # mm: a foot that touches this much above the depth the gait puts it down at touched early
STANCE_TOL = 1.0             # mm: a foot is at the depth of its stance when it is this close to it
NO_TOUCH_GAP = 2.0           # mm: a foot at the depth of the stance, this far above the ground, found nothing
HIT_TOL = 0.5                # mm: a foot whose path crosses a face lower than the top of it by this much hits it
TILT_LIMIT = math.radians(5) # the body is "tilted" beyond this angle against true vertical (D14)
SINK_ITER = 8                # at most this many rounds to find the height of the ground under the points of a step
SINK_TOL = 1e-3              # mm: the rounds stop when no height changes by more than this
_EPS = 1e-6

CORNER_NAMES = ("front left", "front right", "rear right", "rear left")
LEG_POINTS = ("coxa", "femur", "tibia", "foot")


def _rot_pitch_roll(roll, pitch):
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    return np.array([[cp, sp * sr, sp * cr], [0.0, cr, -sr], [-sp, cp * sr, cp * cr]])


def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _hull(points):
    """Convex hull of 2-D points, counter-clockwise, collinear points dropped (monotone chain)."""
    pts = sorted(set((float(x), float(y)) for x, y in points))
    if len(pts) <= 2:
        return pts

    def half(seq):
        out = []
        for p in seq:
            while len(out) >= 2 and ((out[-1][0] - out[-2][0]) * (p[1] - out[-2][1])
                                     - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0])) <= 1e-9:
                out.pop()
            out.append(p)
        return out
    lower, upper = half(pts), half(reversed(pts))
    return lower[:-1] + upper[:-1]


def _margin(hull, c):
    """Signed distance from point c to the polygon: positive inside, negative outside. A polygon
    with fewer than 3 vertices has no inside: the margin is minus the distance to it."""
    cx, cy = c
    n = len(hull)
    if n == 0:
        return -1e3
    if n < 3:
        (ax, ay), (bx, by) = hull[0], hull[-1]
        ex, ey = bx - ax, by - ay
        L2 = ex * ex + ey * ey
        t = 0.0 if L2 == 0 else min(1.0, max(0.0, ((cx - ax) * ex + (cy - ay) * ey) / L2))
        return -math.hypot(cx - ax - t * ex, cy - ay - t * ey)
    m = 1e30
    for i in range(n):
        ax, ay = hull[i]
        bx, by = hull[(i + 1) % n]
        ex, ey = bx - ax, by - ay
        m = min(m, (ex * (cy - ay) - ey * (cx - ax)) / math.hypot(ex, ey))
    return m


@dataclass
class FloorState:
    """What the floor says after one step. Lengths in mm, angles in radians, forces in N."""
    pose: np.ndarray             # (6,) x, y, z, yaw, pitch, roll of the plate frame in the room; z = height of the
                                 # centre of the underside above the floor; yaw is continuous (not wrapped)
    corners: np.ndarray          # (4, 3) belly corners in the room: front left, front right, rear right, rear left
    head: np.ndarray             # (3,) centre of the head in the room
    legs: np.ndarray             # (8, 4, 3) coxa axis point, femur axis, tibia axis, foot, in the room
    touch_feet: np.ndarray       # (8,) bool
    touch_corners: np.ndarray    # (4,) bool
    foot_force: np.ndarray       # (8,) N, vertical, up on the foot; 0 for a foot that does not touch
    corner_force: np.ndarray     # (4,) N
    scrub: np.ndarray            # (8,) mm of each foot: how far the fitted body leaves it from where it is held; 0 if free
    joint_torque: np.ndarray     # (24,) kg.cm, index 3*leg+joint, the floor's torque on the joint, for set_external_torque
    com: np.ndarray              # (3,) centre of mass in the room
    support: np.ndarray          # (n, 2) polygon of the points that touch, on the floor, counter-clockwise
    margin: float                # mm, distance of the centre of mass (seen from above) from the edge of the polygon;
                                 # negative outside, and also for a polygon of fewer than 3 vertices
    tipped: bool                 # event: the body tipped onto another resting pose in this step
    slipped: tuple               # event: indices of the legs whose foot slipped in this step
    belly_touched: bool          # event: a belly corner started to touch in this step
    events: tuple = field(default_factory=tuple)   # the same, as words
    belly_touching: bool = False  # level, not event: some corner touches now
    weight: float = 0.0          # N, the whole robot
    att: tuple = None            # (roll, pitch) of the body against true vertical, what an inertial sensor reads; the
                                 # roll and pitch of `pose` (against the floor) when there is no ramp
    foot_ground: np.ndarray = None   # (8,) mm, height of the ground under each foot (with what a carpet gives); None on the flat floor
    tilt: float = 0.0            # rad, angle between the body's up and true vertical (on the ground of pieces)
    ground_events: tuple = field(default_factory=tuple)   # structured: (kind, leg, value, text), kind in early_touch, hit, no_touch,
                                 # tilt, com_out; `events` holds the text of each as well

    @property
    def feet(self):
        return self.legs[:, 3, :]


class Floor:
    """The border of the floor: the second floor (a physics engine) will sit behind the same call."""

    def reset(self):
        raise NotImplementedError

    def step(self, angles, dt=None):
        """Advance the world by one step. `angles`: 24 joint angles in radians, in the convention of the
        core, index 3*leg + joint (leg in the order of the model, joint 0 coxa, 1 femur, 2 tibia).
        `dt` (s) is accepted for the interface; a quasi-static floor does not use it. Returns a FloorState."""
        raise NotImplementedError


class QuasiStaticFloor(Floor):
    def __init__(self, model=None):
        m = model or model_mod.load()
        self.m = m
        legs = m["legs"]
        if [s["number"] for s in legs] != sorted(s["number"] for s in legs):
            raise ValueError("legs of the model are not in the order of their numbers")
        self.n_legs = len(legs)
        self.names = [s["name"] for s in legs]
        self.mount = np.array([s["mount"] for s in legs], dtype=float)           # (8, 2)
        self.mount_angle = np.radians([s["angle"] for s in legs])
        self.side = np.array([1.0 if s["name"][0] == "L" else -1.0 for s in legs])  # +1 left, -1 right
        self.servo_sign = np.array([s["servo_sign"] for s in legs], dtype=float)  # (8, 3)
        L = m["leg"]
        self.l_coxa, self.l_femur, self.l_tibia = L["coxa"], L["femur"], L["tibia"]
        b = m["body"]
        # The core's frame sits at the femur axes: they are this high above the underside of the lower plate.
        self.axis_above = L["femur_axis_height"] - b["underside_standing"]
        if abs((L["rest_femur_axis_height"] - b["underside_rest"]) - self.axis_above) > 1e-9:
            raise ValueError("femur axis height above the underside differs between standing and rest")
        hl, hw = b["length"] / 2.0, b["width"] / 2.0
        self.corners_body = np.array([[hl, hw, 0.0], [hl, -hw, 0.0], [-hl, -hw, 0.0], [-hl, hw, 0.0]])
        top = b["plate_thickness"] * 2 + b["plate_gap"]
        self.head_body = np.array([m["head"]["x"], 0.0, top + m["head"]["height"] / 2.0])  # sits on the upper plate
        self.body_com = np.array([0.0, 0.0, BODY_COM_Z])
        ms = m["mass"]
        self.m_body, self.m_head = ms["body"], m["head"]["mass"]
        self.m_parts = np.array([ms["coxa"], ms["femur"], ms["tibia"]])           # g, per leg
        self.mass = (self.m_body + self.m_head + self.n_legs * self.m_parts.sum()) / 1000.0   # kg
        self.weight = self.mass * G
        self.stance_z = -b["underside_standing"]       # plate frame: the depth of a foot of the gait that stands on flat ground
        self.ground = None
        self.k = np.concatenate([np.ones(self.n_legs), np.full(4, BELLY_STIFFNESS)])
        self.n_pts = self.n_legs + 4
        self._triples = np.array(list(combinations(range(self.n_pts), 3)))
        self.reset()

    def reset(self):
        self.x = self.y = self.yaw = 0.0
        self.h = 0.0
        self.roll = self.pitch = 0.0
        self.prev_touch = np.zeros(self.n_pts, dtype=bool)
        self.prev_force = np.zeros(self.n_pts)
        self.anchor = np.zeros((self.n_pts, 2))
        self.up_f = None             # true up in the frame of the floor; None: the floor is level
        self.hand = None             # (roll, pitch) while a hand holds the body, else None
        self.prev_feet = None        # (8, 3) feet in the room at the step before (ground of pieces only)
        self.armed = np.zeros(self.n_legs, dtype=bool)   # a foot that is on its way down to its stance: it may find nothing
        self.was_tilted = False
        self.was_out = False

    def set_ramp(self, angle, axis=0.0):
        """The floor is a ramp: the plane is turned by `angle` (rad) about the horizontal axis at the angle `axis` (rad,
        counter-clockwise from x, in the plane), right-hand rule. For axis 0 the +y side rises. An angle of zero makes it
        level again. Nothing moves: the body is now on a plane that is not level, as the next step finds."""
        if angle == 0.0:
            self.up_f = None
        else:
            self.up_f = np.array([-math.sin(angle) * math.sin(axis), math.sin(angle) * math.cos(axis), math.cos(angle)])

    def set_ground(self, ground):
        """The floor is this ground (emu/ground.py), or the flat one if None or with no piece. Not together with a ramp."""
        if ground is not None and not ground.flat and self.up_f is not None:
            raise ValueError("a ground of pieces and a ramp of the whole floor do not go together")
        self.ground = None if ground is None or ground.flat else ground

    def hold_pose(self, roll, pitch):
        """A hand holds the body at this roll and pitch (rad) against the floor, clear of it, until `release`."""
        self.hand = (float(roll), float(pitch))

    def release(self):
        self.hand = None

    # --- step 1: where the feet are -----------------------------------------------------------------
    def leg_points(self, angles):
        """Coxa axis point, femur axis, tibia axis and foot of every leg in the core's frame (origin at the
        height of the femur axes). `angles`: 24 values or (8, 3). Returns (8, 4, 3) in mm."""
        q = np.asarray(angles, dtype=float).reshape(self.n_legs, 3)
        th = self.mount_angle + q[:, 0]
        d = np.stack([np.sin(th), self.side * np.cos(th)], axis=1)                # horizontal direction of the leg
        f, ft = q[:, 1], q[:, 1] + q[:, 2]
        out = np.zeros((self.n_legs, 4, 3))
        out[:, 0, :2] = self.mount
        out[:, 1, :2] = self.mount + self.l_coxa * d
        out[:, 2, :2] = out[:, 1, :2] + (self.l_femur * np.cos(f))[:, None] * d
        out[:, 2, 2] = self.l_femur * np.sin(f)
        out[:, 3, :2] = out[:, 2, :2] + (self.l_tibia * np.cos(ft))[:, None] * d
        out[:, 3, 2] = out[:, 2, 2] + self.l_tibia * np.sin(ft)
        return out

    # --- step 2: how the body rests -----------------------------------------------------------------
    def _support_of(self, P, u, com, g=None):
        """Touching mask, polygon and margin for the resting pose whose world-up, in the body axes, is u. `g`: the
        height of the ground under each point, mm (None: zero everywhere)."""
        rel = P @ u
        if g is not None:
            rel = rel - g
        low = rel.min()
        rel = rel - low
        touch = rel <= TOUCH_TOL
        roll, pitch = math.atan2(u[1], u[2]), math.asin(max(-1.0, min(1.0, -u[0])))
        R = _rot_pitch_roll(roll, pitch)
        xy = P @ R[:2].T
        cxy = R[:2] @ com
        if self.up_f is not None:   # the centre of mass falls along gravity, which is not the normal of the floor
            up = _rot_z(-self.yaw) @ self.up_f
            cxy = cxy - (float(com @ u) - low) / up[2] * up[:2]
        hull = _hull(xy[touch])
        return touch, hull, _margin(hull, cxy), roll, pitch

    def _rest(self, P, com, g=None):
        """Find (height, roll, pitch) at which the rigid set of points P (feet and corners, plate frame) rests
        on the floor with the centre of mass `com` above the polygon of the points that touch.

        Every plane through three of the points that has no point below it is a resting plane of the convex
        hull; the plane is a pose of rest if the centre of mass projects into the polygon of the points within
        TOUCH_TOL of it. Among the poses of rest, the nearest to the pose of the step before. If the nearest
        supporting plane is not a pose of rest (the centre of mass has left its polygon), the body tips onto
        the nearest one that is, and the event is raised.

        `g` (n,) is the height of the ground under each point: the point rests on it instead of on zero. A resting pose
        is then a unit vector U (the world up in the body axes) with three points at the same height above their ground,
        U.(B - A) = g_B - g_A and U.(C - A) = g_C - g_A, and no point below its ground; those two equations leave the
        direction of A, B, C normal to the plane free to be chosen so that U has length 1 (two roots at most). With
        g = 0 these are the two normals of the plane through A, B, C, as without a ground."""
        T = self._triples
        A, B, C = P[T[:, 0]], P[T[:, 1]], P[T[:, 2]]
        N = np.cross(B - A, C - A)
        nn = np.linalg.norm(N, axis=1)
        good = nn > 1.0                                  # drops collinear triples (area below 0.5 mm^2)
        if g is None:
            U = np.concatenate([N[good] / nn[good, None], -N[good] / nn[good, None]])
            ref = np.concatenate([A[good], A[good]])
            dref = np.einsum("ij,ij->i", U, ref)
            D = P @ U.T                                  # (pts, candidates): height above the plane through the triple
        else:
            T = T[good]
            r1, r2 = (B - A)[good], (C - A)[good]
            nh = N[good] / nn[good, None]
            d1, d2 = g[T[:, 1]] - g[T[:, 0]], g[T[:, 2]] - g[T[:, 0]]
            a, b, c = np.einsum("ij,ij->i", r1, r1), np.einsum("ij,ij->i", r1, r2), np.einsum("ij,ij->i", r2, r2)
            det = a * c - b * b
            al, be = (c * d1 - b * d2) / det, (a * d2 - b * d1) / det
            U0 = al[:, None] * r1 + be[:, None] * r2     # the shortest U with the two differences
            s2 = 1.0 - np.einsum("ij,ij->i", U0, U0)
            real = s2 >= 0.0
            U0, nh, s2, Tr = U0[real], nh[real], s2[real], T[real]
            t = np.sqrt(s2)[:, None] * nh
            U = np.concatenate([U0 + t, U0 - t])
            Ta = np.concatenate([Tr[:, 0], Tr[:, 0]])
            dref = np.einsum("ij,ij->i", U, P[Ta]) - g[Ta]
            D = P @ U.T - g[:, None]
        ok = (D.min(axis=0) >= dref - _EPS) & (U[:, 2] >= math.cos(MAX_TILT))
        U, dref = U[ok], dref[ok]
        if len(U) == 0:                                  # cannot happen for finite input; stay level on the lowest point
            return -(P[:, 2].min()), 0.0, 0.0, False
        roll = np.arctan2(U[:, 1], U[:, 2])
        pitch = np.arcsin(np.clip(-U[:, 0], -1.0, 1.0))
        h = -dref
        dist = np.sqrt((h - self.h) ** 2 + (POSE_SCALE * (roll - self.roll)) ** 2 + (POSE_SCALE * (pitch - self.pitch)) ** 2)
        order = np.argsort(dist, kind="stable")
        first, best, seen = None, None, []
        fallback = (-1e30, None)
        for i in order:
            key = (round(h[i], 4), round(roll[i], 6), round(pitch[i], 6))
            if key in seen:
                continue
            seen.append(key)
            _, hull, margin, _, _ = self._support_of(P, U[i], com, g)
            if first is None:
                first = i
            if len(hull) >= 3 and margin >= -1e-9:
                best = i
                break
            if margin > fallback[0]:
                fallback = (margin, i)
        if best is None:
            best = fallback[1]
            return h[best], roll[best], pitch[best], True
        jump = math.sqrt((h[best] - h[first]) ** 2 + (POSE_SCALE * (roll[best] - roll[first])) ** 2
                         + (POSE_SCALE * (pitch[best] - pitch[first])) ** 2)
        tipped = best != first and jump >= TIP_MIN_JUMP
        return h[best], roll[best], pitch[best], tipped

    # --- step 4: who carries what -------------------------------------------------------------------
    def _share(self, xy, c, k, weight=None):
        """Vertical forces f >= 0 on points at `xy` (n, 2), summing to the weight and balanced about c, the
        smallest sum of f^2 / k (the most even one). Dual form: f_i = k_i max(0, a_i . lam), a_i = (1, dx, dy),
        lam found by Newton's method on the convex sum 1/2 k max(0, a.lam)^2 - b.lam. Returns None if the
        centre of mass is not inside the points (no solution)."""
        n = len(xy)
        a = np.column_stack([np.ones(n), xy - c])
        weight = self.weight if weight is None else weight
        b = np.array([weight, 0.0, 0.0])
        scale = np.trace((a * k[:, None]).T @ a) / 3.0

        def phi(lam):
            s = np.maximum(0.0, a @ lam)
            return 0.5 * np.sum(k * s * s) - b @ lam

        lam = np.linalg.solve((a * k[:, None]).T @ a + 1e-9 * scale * np.eye(3), b)
        for _ in range(60):
            s = a @ lam
            act = s > 0
            g = (a[act] * (k[act] * s[act])[:, None]).sum(axis=0) - b
            if np.max(np.abs(g)) < 1e-9 * self.weight:
                break
            H = (a[act] * k[act, None]).T @ a[act] + 1e-9 * scale * np.eye(3)
            step = -np.linalg.solve(H, g)
            t, p0 = 1.0, phi(lam)
            while t > 1e-6 and phi(lam + t * step) > p0 + 1e-4 * t * (g @ step):
                t *= 0.5
            lam = lam + t * step
        f = k * np.maximum(0.0, a @ lam)
        if np.max(np.abs(a.T @ f - b)) > 1e-6 * self.weight:
            return None
        return f

    # --- step 5: what each joint feels --------------------------------------------------------------
    def _torques(self, pts, up, foot_force, grav_up=None, foot_tan=None):
        """Torque of the floor on the 24 joints, kg.cm, in the direction of the servo position.

        `pts` (8, 4, 3): leg points in the core's frame (body axes); `up`: the world up in the body axes;
        `foot_force` (8,) N, vertical on the feet. A positive value pushes the servo towards larger positions
        (the convention of Servo.set_external_torque): it is the torque about the joint axis in the
        direction of the positive joint angle, times servo_sign, so that it is a push on the servo position.

        The weight of a leg part acts at the middle of its segment (estimate): the coxa part between the coxa axis
        and the femur axis, the femur part between the femur axis and the tibia axis, the tibia part between the
        tibia axis and the foot. It acts on the joints from its own to the first (a tibia part on all three)."""
        M, Fe, K, Ft = pts[:, 0], pts[:, 1], pts[:, 2], pts[:, 3]
        d = (Fe - M)[:, :2] / self.l_coxa                       # unit horizontal direction of the leg
        a_c = np.zeros((self.n_legs, 3))
        a_c[:, 2] = -self.side                                   # positive coxa angle turns the foot to the front
        a_f = np.stack([d[:, 1], -d[:, 0], np.zeros(self.n_legs)], axis=1)   # d x z: a positive angle raises the leg
        axes = (a_c, a_f, a_f)
        origins = (M, Fe, K)
        tau = np.zeros((self.n_legs, 3))                         # N.mm, about the axes, positive angle direction

        def push(point, force, joints):
            for j in joints:
                tau[:, j] += np.einsum("ij,ij->i", axes[j], np.cross(point - origins[j], force))

        if foot_tan is None:
            push(Ft, foot_force[:, None] * up[None, :], (0, 1, 2))
        else:                        # on a ramp: the normal force and the part along the plane, which gravity is not
            push(Ft, foot_force[:, None] * up[None, :] + foot_tan, (0, 1, 2))
        if grav_up is not None:
            up = grav_up
        wc, wf, wt = (-up[None, :] * (m / 1000.0 * G) for m in self.m_parts)
        push((M + Fe) / 2.0, np.broadcast_to(wc, (self.n_legs, 3)), (0,))
        push((Fe + K) / 2.0, np.broadcast_to(wf, (self.n_legs, 3)), (0, 1))
        push((K + Ft) / 2.0, np.broadcast_to(wt, (self.n_legs, 3)), (0, 1, 2))
        return (tau * self.servo_sign / KGCM_IN_NMM).reshape(-1)

    def _world_xy_prev(self, P):
        """Where the points would be in plan if the body kept the pose it had at the step before."""
        Rpr = _rot_pitch_roll(self.roll, self.pitch)
        return (P @ Rpr[:2].T) @ _rot_z(self.yaw)[:2, :2].T + np.array([self.x, self.y])

    def _ground_under(self, xy, force):
        """Height of the ground under each of the points at `xy` (n, 2) that carry `force` (n,) N: the rigid ground
        less what a carpet gives under that force."""
        gd = self.ground
        g = np.asarray(gd.height(xy[:, 0]), dtype=float)
        for c in gd.carpets:
            on = (xy[:, 0] >= c.x) & (xy[:, 0] < c.x + c.width)
            if on.any():
                g[on] -= np.minimum(c.limit, np.maximum(force[on], 0.0) / c.stiffness)
        return g

    def _settle(self, P, com, g):
        """Steps 2 to 4 of `step` for the ground heights `g` under the points (None: zero). Changes nothing of the floor."""
        nl = self.n_legs
        # 2. how the body rests
        if self.hand is None:
            h, roll, pitch, tipped = self._rest(P, com, g)
        else:                                                    # in the air: the lowest point 30 mm up
            roll, pitch, tipped = self.hand[0], self.hand[1], False
            h = 30.0 - float((P @ _rot_pitch_roll(roll, pitch)[2]).min())
        Rpr = _rot_pitch_roll(roll, pitch)
        up = Rpr[2]                                              # world up in the body axes
        hz = h + P @ up
        if g is not None:
            hz = hz - g                                          # height above the ground under each point
        touch = hz <= TOUCH_TOL
        q_xy = P @ Rpr[:2].T                                     # the points, tilted, in plan, before the yaw and the shift

        # 3. where the body goes
        held = touch & self.prev_touch
        yaw, x0, y0 = self.yaw, self.x, self.y
        if held.any():
            w = np.maximum(self.prev_force[held], 1e-6 * self.weight)
            w = w / w.sum()
            qc, ac = (w[:, None] * q_xy[held]).sum(0), (w[:, None] * self.anchor[held]).sum(0)
            qd, ad = q_xy[held] - qc, self.anchor[held] - ac
            s = (w * (qd[:, 0] * ad[:, 1] - qd[:, 1] * ad[:, 0])).sum()
            c = (w * (qd[:, 0] * ad[:, 0] + qd[:, 1] * ad[:, 1])).sum()
            if c * c + s * s > 1e-12:                            # with one point (or none apart) the turn is kept
                yaw = self.yaw + (math.atan2(s, c) - self.yaw + math.pi) % (2 * math.pi) - math.pi
            Rz = _rot_z(yaw)
            x0, y0 = ac - Rz[:2, :2] @ qc
        Rz = _rot_z(yaw)
        world_xy = q_xy @ Rz[:2, :2].T + np.array([x0, y0])
        scrub = np.zeros(self.n_pts)
        scrub[held] = np.linalg.norm(world_xy[held] - self.anchor[held], axis=1)
        slipped = tuple(int(i) for i in np.nonzero(scrub[:nl] > SLIP_THRESHOLD)[0])
        new_anchor = self.anchor.copy()
        new_anchor[~held] = world_xy[~held]                      # a point that lands is held from where it lands
        for i in slipped:
            new_anchor[i] = world_xy[i]                          # a foot that slipped holds where it is now

        # 4. who carries what
        R = Rz @ Rpr
        com_xy = R[:2] @ com + np.array([x0, y0])
        normal_weight = self.weight
        if self.up_f is not None:    # the weight falls along gravity: the part that is normal to the plane is carried, the centre of mass is where gravity puts it
            normal_weight = self.weight * self.up_f[2]
            com_xy = com_xy - (h + float(R[2] @ com)) / self.up_f[2] * self.up_f[:2]
        f = np.zeros(self.n_pts)
        idx = np.nonzero(touch)[0]
        if len(idx):
            share = self._share(world_xy[idx], com_xy, self.k[idx], normal_weight)
            if share is None:                                    # centre of mass outside the points: no balance exists
                share = np.full(len(idx), normal_weight / len(idx))
            f[idx] = share

        return SimpleNamespace(h=h, roll=roll, pitch=pitch, tipped=tipped, Rpr=Rpr, up=up, touch=touch, yaw=yaw, x0=x0, y0=y0,
                               world_xy=world_xy, scrub=scrub, slipped=slipped, new_anchor=new_anchor, R=R, f=f, com_xy=com_xy)

    # --- the step -----------------------------------------------------------------------------------
    def step(self, angles, dt=None):
        q = np.nan_to_num(np.asarray(angles, dtype=float).reshape(-1), nan=0.0, posinf=0.0, neginf=0.0)
        if q.size != 3 * self.n_legs:
            raise ValueError("expected %d joint angles, got %d" % (3 * self.n_legs, q.size))
        nl = self.n_legs

        # 1. where the feet are
        core = self.leg_points(q)
        legs_b = core + np.array([0.0, 0.0, self.axis_above])    # plate frame
        P = np.concatenate([legs_b[:, 3, :], self.corners_body])  # the rigid set: 8 feet, 4 corners
        # centre of mass in the plate frame: body, head, three leg parts at the middle of their segments (estimate)
        mid = np.stack([(legs_b[:, 0] + legs_b[:, 1]) / 2, (legs_b[:, 1] + legs_b[:, 2]) / 2, (legs_b[:, 2] + legs_b[:, 3]) / 2], axis=1)
        mass_g = self.m_body + self.m_head + nl * self.m_parts.sum()
        com = (self.m_body * self.body_com + self.m_head * self.head_body
               + np.einsum("j,ijk->k", self.m_parts, mid)) / mass_g

        # 2 to 4. how the body rests, where it goes, who carries what; on a ground of pieces, with the height of the
        # ground under each point, found by rounds (the points move a little when the body settles)
        if self.ground is None or self.hand is not None:
            r = self._settle(P, com, None)
            gnd = None
        else:
            gnd = self._ground_under(self._world_xy_prev(P), self.prev_force)
            for it in range(SINK_ITER):
                r = self._settle(P, com, gnd)
                new = self._ground_under(r.world_xy, r.f)
                done = float(np.abs(new - gnd).max()) <= SINK_TOL
                gnd = new
                if done:
                    break
        h, roll, pitch, tipped, Rpr, up, touch = r.h, r.roll, r.pitch, r.tipped, r.Rpr, r.up, r.touch
        yaw, x0, y0, world_xy, scrub, slipped, new_anchor = r.yaw, r.x0, r.y0, r.world_xy, r.scrub, r.slipped, r.new_anchor
        R, f, com_xy = r.R, r.f, r.com_xy

        # 5. what each joint feels
        if self.hand is not None:
            torque = np.zeros(3 * nl)
        elif self.up_f is None:
            torque = self._torques(core, up, f[:nl])
        else:
            up_b = R.T @ self.up_f                               # true up in the body axes
            pull = R.T @ np.array([self.up_f[0], self.up_f[1], 0.0]) * self.weight   # what the feet give along the plane
            share_t = f[:nl] / max(float(f.sum()), 1e-9)
            torque = self._torques(core, up, f[:nl], grav_up=up_b, foot_tan=share_t[:, None] * pull[None, :])

        # the state, in the room
        origin = np.array([x0, y0, h])

        def room(pts_b):
            return pts_b @ R.T + origin
        hull = _hull(world_xy[touch])
        margin = _margin(hull, com_xy)
        belly_touching = bool(touch[nl:].any())
        belly_touched = belly_touching and not bool(self.prev_touch[nl:].any())
        events = []
        if tipped:
            events.append("the body tips")
        events.extend("a foot slips: %s" % self.names[i] for i in slipped)
        if belly_touched:
            events.append("the belly touches")
        foot_ground, tilt, gev = None, 0.0, ()
        if gnd is not None:
            foot_ground = gnd[:nl].copy()
            tilt = math.acos(max(-1.0, min(1.0, float(Rpr[2, 2]))))
            gev = self._ground_events(room(legs_b[:, 3, :]), legs_b[:, 3, 2], touch, belly_touching, gnd, tilt, float(margin))
            events.extend(e[3] for e in gev)
        state = FloorState(
            pose=np.array([x0, y0, h, yaw, pitch, roll]),
            corners=room(self.corners_body),
            head=room(self.head_body[None, :])[0],
            legs=room(legs_b.reshape(-1, 3)).reshape(nl, 4, 3),
            touch_feet=touch[:nl].copy(), touch_corners=touch[nl:].copy(),
            foot_force=f[:nl].copy(), corner_force=f[nl:].copy(), scrub=scrub[:nl].copy(),
            joint_torque=torque, com=room(com[None, :])[0],
            support=np.array(hull).reshape(-1, 2), margin=float(margin),
            tipped=bool(tipped), slipped=slipped, belly_touched=belly_touched,
            events=tuple(events), belly_touching=belly_touching, weight=self.weight,
            foot_ground=foot_ground, tilt=tilt, ground_events=tuple(gev))

        if self.up_f is None:
            att = (float(roll), float(pitch))
        else:
            up_b = R.T @ self.up_f
            att = (math.atan2(up_b[1], up_b[2]), math.asin(max(-1.0, min(1.0, -up_b[0]))))
        state.att = att
        if self.hand is None:        # a hand leaves the memory of the floor as it was: the body goes back to it
            self.x, self.y, self.yaw, self.h, self.roll, self.pitch = x0, y0, yaw, h, roll, pitch
            self.prev_touch, self.prev_force, self.anchor = touch, f, new_anchor
            self.prev_feet = room(legs_b[:, 3, :]) if gnd is not None else None
        return state

    # --- the events of the ground -------------------------------------------------------------------
    def _ground_events(self, feet, foot_zb, touch, belly_touching, gnd, tilt, margin):
        """What the ground does to the body that the body cannot be told: [(kind, leg or -1, value, text)]. `feet` (8, 3):
        the feet in the room; `foot_zb` (8,): their height in the plate frame (the gait works there); `gnd`: the height of
        the ground under the points. Changes the memory of the events (the feet on their way down, the tilt, the tip)."""
        nl = self.n_legs
        out = []
        on_feet = not belly_touching and not bool(self.prev_touch[nl:].any())   # not while the body lies on its belly
        stance = self.stance_z
        for i in range(nl):
            above = float(foot_zb[i]) - stance
            if touch[i]:
                if on_feet and not self.prev_touch[i] and above > EARLY_MIN:
                    out.append(("early_touch", i, float(gnd[i]), "a foot touches early: %s, on ground %.1f mm high, %.1f mm above the depth of its stance"
                                % (self.names[i], gnd[i], above)))
                self.armed[i] = False
            elif above > STANCE_TOL:
                self.armed[i] = True
            elif self.armed[i] and on_feet:
                gap = float(feet[i, 2] - gnd[i])
                if gap > NO_TOUCH_GAP:
                    out.append(("no_touch", i, gap, "a foot finds nothing: %s is at the depth of its stance and %.1f mm above the ground" % (self.names[i], gap)))
                    self.armed[i] = False
        if self.prev_feet is not None:        # a foot that was in the air and now has crossed a vertical face below its top
            for i in range(nl):
                if self.prev_touch[i]:
                    continue
                p0, p1 = self.prev_feet[i], feet[i]
                for xf in self.ground.faces():
                    if (p0[0] - xf) * (p1[0] - xf) < 0.0:
                        z = p0[2] + (xf - p0[0]) / (p1[0] - p0[0]) * (p1[2] - p0[2])
                        top = max(float(self.ground.height(xf - 1e-6)), float(self.ground.height(xf + 1e-6)))
                        if z < top - HIT_TOL:
                            out.append(("hit", i, top - z, "a foot hits a side face: %s crosses it %.1f mm below its top, and is not stopped" % (self.names[i], top - z)))
        tilted = tilt > TILT_LIMIT
        if tilted and not self.was_tilted:
            out.append(("tilt", -1, math.degrees(tilt), "the body tilts beyond %g degrees: %.1f" % (math.degrees(TILT_LIMIT), math.degrees(tilt))))
        out_of = margin < 0.0
        if out_of and not self.was_out:
            out.append(("com_out", -1, -margin, "the centre of mass leaves the support: %.1f mm outside" % -margin))
        if self.hand is None:
            self.was_tilted, self.was_out = tilted, out_of
        return out
