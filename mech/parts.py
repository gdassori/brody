"""The printed parts of one leg and the bought parts they hold, as CadQuery solids.

Everything is built in the leg frame of dims.py at the zero pose (femur 0, tibia 0), so that the distance between the
axes is the length of the link in params/robot.toml. place() moves a part to a pose; BED says how each part lies on
the printer's bed.
"""
import math

import cadquery as cq

from dims import Dims, poses  # noqa: F401  (poses re-exported)

V = cq.Vector
EPS = 1e-4


# ------------------------------------------------------------------ small helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def cyl_y(x, z, y0, y1, r):
    return cq.Solid.makeCylinder(r, y1 - y0, V(x, y0, z), V(0, 1, 0))


def cyl_z(x, y, z0, z1, r):
    return cq.Solid.makeCylinder(r, z1 - z0, V(x, y, z0), V(0, 0, 1))


def cyl_x(y, z, x0, x1, r):
    return cq.Solid.makeCylinder(r, x1 - x0, V(x0, y, z), V(1, 0, 0))


def U(*s):
    s = [a for a in s if a is not None]
    return s[0].fuse(*s[1:]).clean() if len(s) > 1 else s[0]


def C(a, *bs):
    return a.cut(*[b for b in bs if b is not None]).clean()


def poly_y(pts, y0, y1):
    """Prism of the polygon pts = [(x, z), ...] between y0 and y1."""
    w = cq.Workplane("XZ", origin=(0, y1, 0)).polyline(pts).close().extrude(y1 - y0)
    return w.val()


def sweep_bore(path_edges, r, start, tangent):
    """A round bar of radius r along a path of edges that starts at `start` going in `tangent`."""
    wire = cq.Wire.assembleEdges(path_edges)
    pl = cq.Plane(origin=start, xDir=V(0, 1, 0) if abs(tangent.y) < 0.9 else V(1, 0, 0), normal=tangent)
    return cq.Workplane(pl).circle(r).sweep(cq.Workplane(obj=wire)).val()


class Leg:
    """The geometry of one leg for one set of dims. Attributes with the y positions are filled in __init__."""

    def __init__(self, d=None):
        self.d = d = d or Dims()
        g = d
        self.fx = d.coxa                   # femur axis, x
        self.tx = d.coxa + d.femur         # tibia axis, x
        self.c = c = g("print.servo_clearance")
        self.wall = g("print.wall")
        self.plate = g("print.plate")
        self.cov = g("print.cover_t")
        sl, sw, sh = g("servo.length"), g("servo.width"), g("servo.height")
        self.sl, self.sw, self.sh = sl, sw, sh
        self.sto = g("servo.shaft_to_end")
        self.hb, self.ib = g("servo.horn_boss"), g("servo.idler_boss")
        self.hd = g("servo.horn_t")
        so = g("servo.socket_depth")
        self.so = so
        # ---- y positions, from the plane of the foot (y = 0) outward
        tp = self.plate
        self.y_tp0, self.y_tp1 = -tp / 2, tp / 2                        # tibia plate
        self.y_th0, self.y_th1 = self.y_tp0 - self.hd, self.y_tp0       # tibia horn
        self.y_t1 = self.y_th0 - self.hb                                # tibia servo, +y face (horn side)
        self.y_t0 = self.y_t1 - sh                                      # tibia servo, -y face (back)
        self.so_t = so + g("print.tibia_extra_standoff")                # room behind the tibia servo
        self.y_w1 = self.y_t0 - c - self.so_t                           # femur link web, +y face
        self.y_w0 = self.y_w1 - self.plate                              # web, -y face
        self.y_fh0, self.y_fh1 = self.y_w1, self.y_w1 + self.hd         # femur horn
        self.y_f0 = self.y_fh1 + self.hb                                # femur servo, -y face (horn side)
        self.y_f1 = self.y_f0 + sh                                      # femur servo, +y face (back)
        self.y_bb0 = self.y_f1 + c + so                                 # bracket, back wall, inner face
        self.y_bb1 = self.y_bb0 + 8.0                                   # and outer face
        self.y_bf1 = self.y_f0 - c                                      # bracket, front wall, inner face
        self.y_bf0 = self.y_bf1 - self.cov                              # and outer face
        # ---- z of the coxa horn and bracket plate
        fah = float(d.params["leg"]["femur_axis_height"])
        und = float(d.params["body"]["underside_standing"])
        self.z_ch1 = -(fah - und) - g("coxa.horn_gap")                  # top of the coxa horn
        self.z_ch0 = self.z_ch1 - self.hd
        self.z_p1 = self.z_ch0                                          # bracket plate
        self.z_p0 = self.z_p1 - g("coxa.plate_t")
        self.z_body = -(fah - und)                                      # underside of the body plate
        # pocket boxes (x, z) round a servo whose shaft is at x = ax
        self.zc = sw / 2 + c

    # ---------------------------------------------------------- the bought parts
    def servo(self, ax, y0, y1, horn_side):
        """Housing and bosses of a servo, shaft at x = ax, housing between y0 and y1; horn_side is -1 (the horn on the
        -y side) or +1."""
        g = self.d
        body = box(ax - self.sto, ax - self.sto + self.sl, y0, y1, -self.sw / 2, self.sw / 2)
        ra, rb = g("servo.horn_boss_d") / 2, g("servo.idler_boss_d") / 2
        if horn_side < 0:
            horn = cyl_y(ax, 0, y0 - self.hb, y0, ra)
            idler = cyl_y(ax, 0, y1, y1 + self.ib, rb)
        else:
            horn = cyl_y(ax, 0, y1, y1 + self.hb, ra)
            idler = cyl_y(ax, 0, y0 - self.ib, y0, rb)
        return U(body, horn, idler)

    def horn_disc(self, ax, az, y0, y1):
        return cyl_y(ax, az, y0, y1, self.d("servo.horn_d") / 2)

    def femur_servo(self):
        return self.servo(self.fx, self.y_f0, self.y_f1, -1)

    def tibia_servo(self):
        # horn on the +y side: the stub is on the +y face (y_t1), the back (idler) on the -y face
        return self.servo(self.tx, self.y_t0, self.y_t1, +1)

    def femur_horn(self):
        return self.horn_disc(self.fx, 0, self.y_fh0, self.y_fh1)

    def tibia_horn(self):
        return self.horn_disc(self.tx, 0, self.y_th0, self.y_th1)

    def coxa_servo_and_body(self):
        """Keep-out of the body at the coxa: the housing of the coxa servo (vertical, long side along the leg, inward
        of the axis) and the plate it is fixed to. Task 3.2 decides the real ones."""
        d = self.d
        t = d("coxa.body_plate_t")
        z1 = self.z_body + t
        servo = box(-(self.sl - self.sto), self.sto, -self.sw / 2, self.sw / 2, z1, z1 + self.sh)
        plate = box(-120.0, self.sto + 2.0, -80.0, 80.0, self.z_body, z1)
        return U(servo, plate)

    # ---------------------------------------------------------- shared pieces
    def _horn_holes(self, ax, az_sign_y, y_from, y_to, vertical=False):
        """Clearance holes for the shaft screw and the two horn screws, with a counterbore for the heads on the y_from
        side. Returns a list of solids to cut."""
        d = self.d
        r = (d("servo.horn_screw") + d("print.hole_clearance")) / 2
        rh = 3.2
        out = []
        hr = d("servo.horn_hole_r")
        for dx in (-hr, 0.0, hr):
            out.append(cyl_y(ax + dx, 0, min(y_from, y_to), max(y_from, y_to), r))
            cb = 3.0
            if y_from < y_to:
                out.append(cyl_y(ax + dx, 0, y_from, y_from + cb, rh))
            else:
                out.append(cyl_y(ax + dx, 0, y_from - cb, y_from, rh))
        return out

    def _beam_outline(self, ax, x_end, y0, y1):
        """Round end round the horn plus the beam to x_end, as a prism between y0 and y1."""
        d = self.d
        z0, z1 = d("print.beam_z0"), d("print.beam_z1")
        return U(cyl_y(ax, 0, y0, y1, d("print.hub_r")), box(ax, x_end, y0, y1, z0, z1))

    # ---------------------------------------------------------- coxa bracket
    def coxa_bracket(self):
        d, c = self.d, self.c
        fx, w = self.fx, self.wall
        x0 = fx - self.sto - c - w                       # outer x of the pocket
        x1 = fx - self.sto + self.sl + c + w
        zt = self.zc                                     # top of the walls
        zp0, zp1 = self.z_p0, self.z_p1
        yb0, yb1 = self.y_bf0, self.y_bb1
        hub_r = 11.0
        # base plate under the coxa horn, out to the pocket
        plate = U(cyl_z(0, 0, zp0, zp1, hub_r), box(-hub_r, x1, yb0, yb1, zp0, zp1))
        outer = box(x0, x1, yb0, yb1, zp0, zt)
        cavity = box(x0 + w, x1 - w, self.y_bf1, self.y_bb0, zp1, zt + 1.0)
        shell = C(U(plate, outer), cavity)
        # rests under the servo (it floats c above them)
        rx0, rx1 = x0 + w, x1 - w
        zr = -self.sw / 2 - c
        ribs = [box(rx0, rx1, a, a + 6.0, zp1, zr) for a in (self.y_f0 + 4.0, self.y_f1 - 10.0)]
        # idler pillar on the back wall, with the blind hole for the stub
        pill = cyl_y(fx, 0, self.y_f1 + c, self.y_bb0 + 0.5, 7.0)
        body = U(shell, *ribs, pill)
        cuts = []
        cuts.append(cyl_y(fx, 0, self.y_f1 + c - EPS, self.y_f1 + self.ib + c, d("servo.idler_boss_d") / 2 + c))
        # U slot for the horn collar in the front wall
        rs = d("servo.horn_boss_d") / 2 + c
        cuts.append(cyl_y(fx, 0, yb0 - 1, self.y_bf1 + EPS, rs))
        cuts.append(box(fx - rs, fx + rs, yb0 - 1, self.y_bf1 + EPS, 0, zt + 2))
        # cable slot through the back wall, at the sockets
        sx = fx + 12.5
        cuts.append(box(sx, sx + d("servo.cable_slot_w"), self.y_bb0 - 1, yb1 + 1, -5.0, 2.0))
        # hose port through the plate
        px, py = d("coxa.port_x"), d("coxa.port_y")
        cuts.append(cyl_z(px, py, zp0 - 1, zp1 + 1, d("hose.bore") / 2))
        # screws of the coxa horn (heads under the plate)
        r = (d("servo.horn_screw") + d("print.hole_clearance")) / 2
        hr = d("servo.horn_hole_r")
        for dx in (-hr, 0.0, hr):
            cuts.append(cyl_z(dx, 0, zp0 - 1, zp1 + 1, r))
            cuts.append(cyl_z(dx, 0, zp0 - EPS, zp0 + 3.0, 3.2))
        # pilot holes for the two lid screws in the back wall
        pd = d("print.pilot_d") / 2
        for lx in (x0 + 6.0, x1 - 6.0):
            cuts.append(cyl_z(lx, (self.y_bb0 + yb1) / 2, zt - 8.0, zt + 1, pd))
        # slots for the lid's lip
        return C(body, *cuts)

    def cover_femur(self):
        """The lid of the femur servo's pocket: a plate on the walls, a lip over the front wall, two screws."""
        d, c = self.d, self.c
        fx, w = self.fx, self.wall
        x0 = fx - self.sto - c - w
        x1 = fx - self.sto + self.sl + c + w
        zt = self.zc
        t = self.cov
        yb0, yb1 = self.y_bf0, self.y_bb1
        lip = 2.0
        plate = box(x0, x1, yb0 - lip, yb1, zt, zt + t)
        lipb = U(box(x1 - 14.0, x1, yb0 - lip, yb0, zt - 6.0, zt), box(x0, x0 + 3.5, yb0 - lip, yb0, zt - 6.0, zt))
        cuts = []
        r = (3.0 + d("print.hole_clearance")) / 2
        for lx in (x0 + 6.0, x1 - 6.0):
            cuts.append(cyl_z(lx, (self.y_bb0 + yb1) / 2, zt - 1, zt + t + 1, r))
        return C(U(plate, lipb), *cuts)

    # ---------------------------------------------------------- femur link
    def _plate_region(self):
        """x and z extents of the pocket of the tibia servo, and of the web plate with the ears for the cover screws."""
        d, c, w = self.d, self.c, self.wall
        px0 = self.tx - self.sto - c - w
        px1 = self.tx - self.sto + self.sl + c + w
        pz = self.zc + w
        ear = 7.0
        return px0, px1, pz, ear

    def hose_bore_femur(self):
        """Centre line of the hose in the femur link, in the plane y = yw, as (list of edges, start, exit point)."""
        d = self.d
        zb = d("hose.offset")
        R = d("hose.min_bend_rigid")
        px0, px1, pz, ear = self._plate_region()
        return zb, R

    def femur_link(self):
        d, c, w = self.d, self.c, self.wall
        fx, tx = self.fx, self.tx
        y0, y1 = self.y_w0, self.y_w1
        px0, px1, pz, ear = self._plate_region()
        z0, z1 = d("print.beam_z0"), d("print.beam_z1")
        zb, R = d("hose.offset"), d("hose.min_bend_rigid")
        rb = d("hose.bore") / 2
        # web: round end, beam, plate under the pocket with its ears
        web = U(cyl_y(fx, 0, y0, y1, d("print.hub_r")),
                box(fx, px0, y0, y1, z0, z1),
                box(px0 - ear, px1 + ear, y0, y1, -pz - ear, pz + ear))
        # tube round the servo, from the web to the cover
        y_end = self.y_t1 + c
        outer = box(px0, px1, y1 - EPS, y_end, -pz, pz)
        cavity = box(px0 + w, px1 - w, y1 - 2 * EPS, y_end + 1, -self.zc, self.zc)
        tube = C(outer, cavity)
        # pillar that carries the back stub of the servo
        pill = cyl_y(tx, 0, y1 - EPS, self.y_t0 - c, 7.0)
        body = U(web, tube, pill)
        cuts = []
        cuts.append(cyl_y(tx, 0, self.y_t0 - self.ib - c, self.y_t0 - c + EPS, d("servo.idler_boss_d") / 2 + c))
        # horn screws, heads on the outer face (y0)
        cuts += self._horn_holes(fx, 0, y0, y1)
        # hose bore: straight from the round end to the arc, then up through the top of the plate
        yh = (y0 + y1) / 2
        z_edge = pz + ear
        # the arc leaves the top edge of the plate: choose where it starts so that it is at the top at x_exit
        theta = math.acos(1 - (z_edge - zb + 3.0) / R)
        x_exit = tx + 4.0
        xa = x_exit - R * math.sin(theta)
        xs = fx - d("print.hub_r") - 1.0
        line = cq.Edge.makeLine(V(xs, yh, zb), V(xa, yh, zb))
        mid_t = theta / 2
        arc = cq.Edge.makeThreePointArc(
            V(xa, yh, zb),
            V(xa + R * math.sin(mid_t), yh, zb + R * (1 - math.cos(mid_t))),
            V(xa + R * math.sin(theta), yh, zb + R * (1 - math.cos(theta))))
        cuts.append(sweep_bore([line, arc], rb, V(xs, yh, zb), V(1, 0, 0)))
        self._femur_bore_exit = (V(xa + R * math.sin(math.acos(1 - (z_edge - zb) / R)), yh, z_edge),
                                 V(math.sin(math.acos(1 - (z_edge - zb) / R)), 0,
                                   math.cos(math.acos(1 - (z_edge - zb) / R))))
        self._femur_arc = (xa, yh, zb, R, math.acos(1 - (z_edge - zb) / R))
        self._femur_bore_start = (V(fx - math.sqrt(d("print.hub_r") ** 2 - zb ** 2), yh, zb), V(-1, 0, 0))
        # groove for the servo cable on the outer face, and the slot into the pocket
        gw, gd = d("hose.groove_w"), d("hose.groove_d")
        gz0 = -5.0
        cuts.append(box(fx + 16.0, tx + 22.5, y0 - 1, y0 + gd, gz0, gz0 + gw))
        sx = tx + 12.5
        cuts.append(box(sx, sx + d("servo.cable_slot_w"), y0 - 1, y1 + 1, gz0, gz0 + gw))
        # screws of the cover, in the ears
        pd = d("print.pilot_d") / 2
        for cx in (px0 - ear / 2, px1 + ear / 2):
            for cz in (-(pz + ear / 2), pz + ear / 2):
                cuts.append(cyl_y(cx, cz, y1 - 6.0, y1 + 1, pd))
        return C(body, *cuts)

    def cover_tibia(self):
        d, c = self.d, self.c
        px0, px1, pz, ear = self._plate_region()
        y0 = self.y_t1 + c
        y1 = y0 + self.cov
        plate = box(px0 - ear, px1 + ear, y0, y1, -pz - ear, pz + ear)
        cuts = [cyl_y(self.tx, 0, y0 - 1, y1 + 1, d("servo.horn_boss_d") / 2 + c)]
        r = (3.0 + d("print.hole_clearance")) / 2
        for cx in (px0 - ear / 2, px1 + ear / 2):
            for cz in (-(pz + ear / 2), pz + ear / 2):
                cuts.append(cyl_y(cx, cz, y0 - 1, y1 + 1, r))
        # opening for the plugs and wires at the end of the pocket
        sx = self.tx + 12.5
        cuts.append(box(sx, sx + d("servo.cable_slot_w"), y0 - 1, y1 + 1, -5.0, 2.0))
        return C(plate, *cuts)

    # ---------------------------------------------------------- tibia
    def lap_x0(self):
        return self.tx + self.d("foot.lap_start")

    def tibia(self):
        d = self.d
        tx = self.tx
        y0, y1 = self.y_tp0, self.y_tp1
        zb = d("hose.offset")
        rb = d("hose.bore") / 2
        xl0 = self.lap_x0()
        xl1 = xl0 + d("foot.lap_len")
        z0, z1 = d("print.beam_z0"), d("print.beam_z1")
        body = U(cyl_y(tx, 0, y0, y1, d("print.hub_r")), box(tx, xl1, y0, y1, z0, z1))
        body = C(body, box(xl0, xl1 + 1, 0.0, y1 + 1, z0 - 1, z1 + 1))        # the +y half of the lap is the foot's
        cuts = self._horn_holes(tx, 0, y1, y0)
        cuts.append(cyl_x(0.0, zb, tx - d("print.hub_r") - 1, xl1 + 1, rb))
        pd = d("print.pilot_d") / 2
        for k in (5.0, 13.0):
            cuts.append(cyl_y(xl0 + k, 0, -3.2, 0.0 + EPS, pd))
        return C(body, *cuts)

    # ---------------------------------------------------------- bulbs and the foot
    def bulb(self, size, seat_x):
        """The rubber bulb hanging from the seat at x = seat_x: neck up, round part below. A hollow solid."""
        b = self.d.bulb(size)
        ro, ri, nl, D, wl = b["neck_out"] / 2, b["neck_in"] / 2, b["neck_len"], b["d"], b["wall"]
        neck = C(cyl_x(0, 0, seat_x, seat_x + nl, ro), cyl_x(0, 0, seat_x - 1, seat_x + nl + 1, ri))
        sph = cq.Solid.makeSphere(D / 2, V(seat_x + nl + D / 2 - 1.0, 0, 0), V(1, 0, 0), -90, 90, 360)
        inner = cq.Solid.makeSphere(D / 2 - wl, V(seat_x + nl + D / 2 - 1.0, 0, 0), V(1, 0, 0), -90, 90, 360)
        shell = C(sph, inner)
        # the channel from the neck into the round part
        return C(U(neck, shell), cyl_x(0, 0, seat_x - 1, seat_x + nl + 2, ri))

    def bulb_tip(self, size, seat_x):
        b = self.d.bulb(size)
        return seat_x + b["neck_len"] - 1.0 + b["d"]

    def seat_x(self, size):
        """x of the cup floor for a bulb size: the tip of the bulb squashed by the nominal squash is at the tibia length
        from the tibia axis, unless the bend of the hose needs the floor further down (then the tip is lower)."""
        d = self.d
        b = d.bulb(size)
        nominal = self.tx + d.tibia + d("foot.squash") - (b["neck_len"] - 1.0 + b["d"])
        R = d("foot.jog_radius")
        zb = d("hose.offset")
        th = math.acos(1 - (zb / 2) / R)
        xj1 = self.lap_x0() + d("foot.lap_len") + 2 * R * math.sin(th)
        return max(nominal, xj1 + 6.0)

    def foot_centerline(self, size):
        """Centre line of the hose in the foot as points (x, z), from the lap to the cup floor."""
        d = self.d
        R, zb = d("foot.jog_radius"), d("hose.offset")
        th = math.acos(1 - (zb / 2) / R)
        xj0 = self.lap_x0() + d("foot.lap_len")
        xs = self.lap_x0()
        pts = [(xs, zb), (xj0, zb)]
        n = 12
        for i in range(1, n + 1):  # first arc: turning down
            a = th * i / n
            pts.append((xj0 + R * math.sin(a), zb - R * (1 - math.cos(a))))
        x1, z1 = pts[-1]
        for i in range(1, n + 1):  # second arc: back to straight
            a = th * (1 - i / n)
            pts.append((x1 + R * (math.sin(th) - math.sin(a)), z1 - R * (math.cos(a) - math.cos(th))))
        pts.append((self.seat_x(size), 0.0))
        return pts, th

    def foot(self, size=None):
        d = self.d
        size = size or d("foot.default_bulb")
        b = d.bulb(size)
        rb = d("hose.bore") / 2
        y0, y1 = self.y_tp0, self.y_tp1
        zb = d("hose.offset")
        R = d("foot.jog_radius")
        xl0 = self.lap_x0()
        xj0 = xl0 + d("foot.lap_len")
        xf = self.seat_x(size)
        pts, th = self.foot_centerline(size)
        # the strip along the S-bend: same outline as the tibia beam in the lap, symmetric about the axis at the cup
        z0, z1 = d("print.beam_z0"), d("print.beam_z1")
        hu0, hl0 = z1 - zb, zb - z0
        up, dn = [], []
        nS = len(pts) - 3                                  # points of the two arcs
        for i, (x, z) in enumerate(pts):
            t = min(max((i - 1) / nS, 0.0), 1.0)
            up.append((x, z + hu0 + (7.0 - hu0) * t))
            dn.append((x, z - hl0 + (hl0 - 7.0) * t))
        strip = poly_y(up + dn[::-1], y0, y1)
        strip = C(strip, box(xl0 - 1, xj0 + 0.001, y0 - 1, 0.0, -50, 50))  # the foot has the +y half of the lap
        # the cup: a cone that grows from the strip into the cylinder round the neck, open at the bottom end
        r_cup = (b["neck_out"] + d("foot.cup_clearance")) / 2
        Rc = r_cup + d("foot.cup_wall")
        r0 = 4.0
        cone = cq.Solid.makeCone(r0, Rc, Rc - r0, V(xf - (Rc - r0), 0, 0), V(1, 0, 0))
        rim = xf + b["neck_len"]
        cup = U(cone, cyl_x(0, 0, xf, rim, Rc))
        body = U(strip, cup)
        cuts = []
        # seat for the neck
        cuts.append(cyl_x(0, 0, xf, rim + 1, r_cup))
        # barb: two rings and a core, from the floor
        r_b = (b["neck_in"] + d("foot.barb_over")) / 2
        r_core = r_b - 0.5
        bl = b["neck_len"] - 1.0
        barb = [cyl_x(0, 0, xf - EPS, xf + bl, r_core)]
        half = bl / 2
        for k in range(2):
            barb.append(cq.Solid.makeCone(r_b, r_core, half, V(xf + k * half, 0, 0), V(1, 0, 0)))
        # the bore with its arcs, then the socket for the end of the hose and the air channel
        rs = d("hose.socket") / 2
        path = [cq.Edge.makeLine(V(xl0 - 1, 0, zb), V(xj0, 0, zb))]
        a1_end = V(xj0 + R * math.sin(th), 0, zb - R * (1 - math.cos(th)))
        path.append(cq.Edge.makeThreePointArc(
            V(xj0, 0, zb),
            V(xj0 + R * math.sin(th / 2), 0, zb - R * (1 - math.cos(th / 2))),
            a1_end))
        a2_end = V(a1_end.x + R * math.sin(th), 0, 0.0)
        path.append(cq.Edge.makeThreePointArc(
            a1_end,
            V(a1_end.x + R * (math.sin(th) - math.sin(th / 2)), 0, a1_end.z - R * (math.cos(th / 2) - math.cos(th))),
            a2_end))
        path.append(cq.Edge.makeLine(a2_end, V(xf - 3.0, 0, 0)))
        cuts.append(sweep_bore(path, rb, V(xl0 - 1, 0, zb), V(1, 0, 0)))
        cuts.append(cyl_x(0, 0, xf - 3.0 - EPS, xf - 0.5, rs))
        # air channel through the barb
        ch = 0.8
        # the lap screws, heads on the +y face
        r = (3.0 + d("print.hole_clearance")) / 2
        for k in (5.0, 13.0):
            cuts.append(cyl_y(xl0 + k, 0, -EPS, y1 + 1, r))
            cuts.append(cyl_y(xl0 + k, 0, y1 - 2.6, y1 + 1, 3.2))
        solid = C(body, *cuts)
        solid = U(solid, *barb)
        solid = C(solid, cyl_x(0, 0, xf - 1.0, xf + bl + 1, ch))
        return solid

    # ---------------------------------------------------------- the hose outside the parts
    def hose_runs(self, size=None):
        """Straight and curved runs of the polyamide hose inside the parts are bores; this returns the free
        (silicone) pieces at the joints as lists of control data, built by leg.py from the exits."""
        raise NotImplementedError


# ------------------------------------------------------------------ poses
def rot_y(shape, axis_point, angle_deg_up):
    """Rotate about a line through axis_point along y by angle_deg_up, positive = x towards +z."""
    return shape.rotate(V(axis_point[0], axis_point[1], axis_point[2]),
                        V(axis_point[0], axis_point[1] + 1, axis_point[2]), -angle_deg_up)


def rot_z(shape, angle_deg):
    return shape.rotate(V(0, 0, 0), V(0, 0, 1), angle_deg)


def place(leg, name, shape, femur, tibia, coxa=0.0):
    """Move a part (built in the leg frame at the zero pose) to a pose of the leg."""
    fa, ta = (leg.fx, 0, 0), (leg.tx, 0, 0)
    if name in ("tibia", "foot", "tibia_horn"):
        shape = rot_y(shape, ta, tibia)
    if name in ("femur_link", "cover_tibia", "tibia_servo", "tibia_horn", "tibia", "foot"):
        shape = rot_y(shape, fa, femur)
    if coxa:
        shape = rot_z(shape, coxa)
    return shape


# how each part lies on the bed: (axis, angle) rotations applied in order, then moved to z >= 0 and x, y >= 0
BED = {
    "coxa_bracket": [],
    "cover_femur": [],
    "femur_link": [((1, 0, 0), 90)],      # outer face of the web down, the pocket tube rises
    "cover_tibia": [((1, 0, 0), 90)],
    "tibia": [((1, 0, 0), 90)],
    "foot": [((0, 1, 0), -90)],          # tibia end down, the cup open at the top
}


def on_bed(name, shape):
    s = shape
    for axis, ang in BED["foot" if name.startswith("foot") else name]:
        s = s.rotate(V(0, 0, 0), V(*axis), ang)
    bb = s.BoundingBox()
    return s.translate(V(-bb.xmin, -bb.ymin, -bb.zmin))
