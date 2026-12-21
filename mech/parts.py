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
        # ---- y positions (task 3.5, v2): a symmetric stack about the leg's plane (y = 0), the SAME recipe at both
        # joints (hip: femur servo; knee: tibia servo). Both servos have the horn on the -y side, the idler stub on
        # +y. Only the x position of the stack (the joint axis) differs between the hip and the knee.
        tp = self.plate
        self.y_tp0, self.y_tp1 = -tp / 2, tp / 2                        # the merged strut at the foot plane (unchanged)
        SH = sh / 2.0
        self.y_h0, self.y_h1 = -SH, SH                                  # servo housing, either joint
        self.y_wall_in = -(SH + c)                                      # inner holder: front wall, inner face (-17.8)
        self.y_wall_out = self.y_wall_in - self.wall                    # front wall, outer face (-20.8)
        self.y_horn0, self.y_horn1 = self.y_wall_out - self.hd, self.y_wall_out  # horn disc (bought)
        self.arm_a_t = g("print.arm_a_t")
        self.y_armA0, self.y_armA1 = self.y_horn0 - self.arm_a_t, self.y_horn0   # outer arm A (horn side)
        self.y_stub0, self.y_stub1 = SH, SH + self.ib                    # idler stub (bought)
        self.y_room0 = SH + c                                           # plug room / stub_cap puck, inner face (17.8)
        self.y_room1 = self.y_room0 + so                                # outer face of the plug room (26.8)
        self.arm_b_t = g("print.arm_b_t")
        self.y_armB0, self.y_armB1 = self.y_room1, self.y_room1 + self.arm_b_t   # outer arm B (stub side)
        self.arm_r = g("print.hub_r")                                   # radius of the round end of an outer arm
        self.flange_r = self.arm_r - 1.0                                # radius of the stub_cap's flange
        self.y_bore = (self.y_armA0 + self.y_armA1) / 2.0               # femur hose bore, y (design I: -27.4); z is hose.offset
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
        # task 3.5: both servos have the horn on the -y side, the idler stub on +y (design I)
        return self.servo(self.fx, self.y_h0, self.y_h1, -1)

    def tibia_servo(self):
        """Design I: the tibia servo is turned on its side, long axis (housing length) along +z, shaft sto from its
        lower end, so its housing clears the strut that swings below the knee (it would otherwise, lying along x as
        the femur servo does, reach the tibia fork's arms as they rotate)."""
        ax, g = self.tx, self.d
        body = box(ax - self.sw / 2, ax + self.sw / 2, self.y_h0, self.y_h1, -self.sto, -self.sto + self.sl)
        ra, rb = g("servo.horn_boss_d") / 2, g("servo.idler_boss_d") / 2
        horn = cyl_y(ax, 0, self.y_h0 - self.hb, self.y_h0, ra)
        idler = cyl_y(ax, 0, self.y_h1, self.y_h1 + self.ib, rb)
        return U(body, horn, idler)

    def femur_horn(self):
        return self.horn_disc(self.fx, 0, self.y_horn0, self.y_horn1)

    def tibia_horn(self):
        return self.horn_disc(self.tx, 0, self.y_horn0, self.y_horn1)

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

    # ---------------------------------------------------------- task 3.5: the symmetric stack at a joint
    def _holder_shell(self, ax, x0, x1, y_open, z0=None, z1=None):
        """The inner holder of a servo at x = ax, shaft along y (design I, both joints): side walls in x and z
        (open top, for dropping the servo in and closing it with a lid) from the front wall (horn side, y_wall_out)
        out to y_open (open back: no wall there, the idler stub and its outer arm are beyond it). z0, z1 are the
        bottom and top of the walls (-zc, zc by default; the coxa bracket's base plate goes lower, the tibia
        servo, turned on its side at the knee, is taller)."""
        d, c = self.d, self.c
        z0 = -self.zc if z0 is None else z0
        z1 = self.zc if z1 is None else z1
        outer = box(x0, x1, self.y_wall_out, y_open, z0, z1)
        cavity = box(x0 + self.wall, x1 - self.wall, self.y_wall_in, y_open + 1.0, z0 - 1.0, z1 + 1.0)
        shell = C(outer, cavity)
        # U slot for the horn collar through the front wall
        rs = d("servo.horn_boss_d") / 2 + c
        cut1 = cyl_y(ax, 0, self.y_wall_out - 1, self.y_wall_in + EPS, rs)
        cut2 = box(ax - rs, ax + rs, self.y_wall_out - 1, self.y_wall_in + EPS, 0, z1 + 2)
        return C(shell, cut1, cut2)

    def _arm_a(self, ax):
        """The outer arm on the horn side of a joint: a round plate (uncut; the body it is unioned into is cut with
        _arm_a_cuts, so a beam unioned over the same footprint does not block the holes)."""
        return cyl_y(ax, 0, self.y_armA0, self.y_armA1, self.arm_r)

    def _arm_a_cuts(self, ax):
        """Horn screws through arm A."""
        return self._horn_holes(ax, 0, self.y_armA1, self.y_armA0)

    def _arm_b(self, ax):
        """The outer arm on the idler-stub side of a joint: a round plate (uncut; see _arm_a)."""
        return cyl_y(ax, 0, self.y_armB0, self.y_armB1, self.arm_r)

    def _arm_b_cuts(self, ax):
        """The through hole for the stub_cap puck, its counterbore on the outer face, and its two pilot holes."""
        d, c = self.d, self.c
        ft = d("print.stub_cap_flange_t")
        hole = cyl_y(ax, 0, self.y_armB0 - 1, self.y_armB1 - ft + EPS, d("print.stub_cap_r") + c)
        cb = cyl_y(ax, 0, self.y_armB1 - ft - EPS, self.y_armB1 + 1, self.flange_r + c)
        pd = d("print.pilot_d") / 2
        scr = [cyl_y(ax + dx, 0, self.y_armB0, self.y_armB1 - ft + EPS, pd) for dx in (-9.0, 9.0)]
        return [hole, cb] + scr

    def stub_cap(self):
        """The small printed part that carries the idler stub of a servo through the hole of its arm B: a round
        puck from the servo's back (clearance c behind the housing) to a flange sunk flush in arm B's counterbore,
        held by two M3 screws into arm B; a blind hole in the puck for the stub. The same part is used at both
        joints (built here at the femur axis; purely round about y, so moving it does not change its shape)."""
        d, c, ax = self.d, self.c, self.fx
        r, rh = d("print.stub_cap_r"), d("print.stub_cap_hole_r")
        ft = d("print.stub_cap_flange_t")
        puck = cyl_y(ax, 0, self.y_room0, self.y_armB1 - ft, r)
        flange = cyl_y(ax, 0, self.y_armB1 - ft, self.y_armB1, self.flange_r)
        body = U(puck, flange)
        cuts = [cyl_y(ax, 0, self.y_room0 - EPS, self.y_room0 + self.ib + c, rh)]      # blind hole for the stub
        rsc = (d("servo.horn_screw") + d("print.hole_clearance")) / 2
        for dx in (-9.0, 9.0):
            cuts.append(cyl_y(ax + dx, 0, self.y_armB1 - ft - EPS, self.y_armB1 + 1, rsc))
            cuts.append(cyl_y(ax + dx, 0, self.y_armB1 - 3.0, self.y_armB1 + 1, 3.2))   # counterbore, outer face
        return C(body, *cuts)

    # ---------------------------------------------------------- coxa bracket (the inner holder at the hip)
    def coxa_bracket(self):
        d, c = self.d, self.c
        fx, w = self.fx, self.wall
        x0 = fx - self.sto - c - w                       # outer x of the pocket
        x1 = fx - self.sto + self.sl + c + w
        zt = self.zc                                     # top of the walls
        zp0, zp1 = self.z_p0, self.z_p1
        y_open = self.y_h1 + c                            # open back of the holder (the idler stub is beyond it)
        hub_r = 11.0
        # base plate under the coxa horn, out to the pocket
        plate = U(cyl_z(0, 0, zp0, zp1, hub_r), box(-hub_r, x1, self.y_wall_out, y_open, zp0, zp1))
        shell = self._holder_shell(fx, x0, x1, y_open, z0=zp0)
        # rests under the servo (it floats c above them)
        rx0, rx1 = x0 + w, x1 - w
        zr = -self.sw / 2 - c
        ribs = [box(rx0, rx1, a, a + 6.0, zp1, zr) for a in (self.y_wall_in + 1.0, y_open - 7.0)]
        body = U(plate, shell, *ribs)
        cuts = []
        # opening above the socket, for the plug and its wires (the holder has no back wall there)
        sx = fx + 12.5
        cuts.append(box(sx, sx + d("servo.cable_slot_w"), y_open - 1.0, y_open + 6.0, -5.0, 2.0))
        # hose port through the plate
        px, py = d("coxa.port_x"), d("coxa.port_y")
        cuts.append(cyl_z(px, py, zp0 - 1, zp1 + 1, d("hose.bore") / 2))
        # screws of the coxa horn (heads under the plate)
        r = (d("servo.horn_screw") + d("print.hole_clearance")) / 2
        hr = d("servo.horn_hole_r")
        for dx in (-hr, 0.0, hr):
            cuts.append(cyl_z(dx, 0, zp0 - 1, zp1 + 1, r))
            cuts.append(cyl_z(dx, 0, zp0 - EPS, zp0 + 3.0, 3.2))
        # pilot holes for the lid's two screws, in the top of the front wall
        pd = d("print.pilot_d") / 2
        for lx in (x0 + 6.0, x1 - 6.0):
            cuts.append(cyl_z(lx, (self.y_wall_out + self.y_wall_in) / 2, zt - 8.0, zt + 1, pd))
        return C(body, *cuts)

    def cover_femur(self):
        """The lid of the femur servo's holder: a plate on the walls, a lip over the front wall, two screws."""
        d, c = self.d, self.c
        fx, w = self.fx, self.wall
        x0 = fx - self.sto - c - w
        x1 = fx - self.sto + self.sl + c + w
        zt = self.zc
        t = self.cov
        y_open = self.y_h1 + c
        lip = 2.0
        plate = box(x0, x1, self.y_wall_out - lip, y_open, zt, zt + t)
        lipb = U(box(x1 - 14.0, x1, self.y_wall_out - lip, self.y_wall_out, zt - 6.0, zt),
                 box(x0, x0 + 3.5, self.y_wall_out - lip, self.y_wall_out, zt - 6.0, zt))
        cuts = []
        r = (3.0 + d("print.hole_clearance")) / 2
        for lx in (x0 + 6.0, x1 - 6.0):
            cuts.append(cyl_z(lx, (self.y_wall_out + self.y_wall_in) / 2, zt - 1, zt + t + 1, r))
        return C(U(plate, lipb), *cuts)

    # ---------------------------------------------------------- femur link: one fork (task 3.5)
    # outer arms at the hip (on the femur servo's horn and stub) + a bridge + the ring (inner holder of the tibia
    # servo) at the knee. Slid onto the bracket and the femur servo from +x, with the arms outside it (the bracket
    # is |y| < y_h1 + c); the horn screws are done through arm A, then stub_cap is screwed in through arm B.
    def _plate_region(self):
        """x and z extent of the ring (the pocket of the tibia servo, turned on its side, around x = tx)."""
        d, c, w = self.d, self.c, self.wall
        px0 = self.tx - self.sw / 2 - c - w
        px1 = self.tx + self.sw / 2 + c + w
        pz0 = -self.sto - c - w
        pz1 = -self.sto + self.sl + c + w
        return px0, px1, pz0, pz1

    def femur_link(self):
        d, c, w = self.d, self.c, self.wall
        fx, tx = self.fx, self.tx
        px0, px1, pz0, pz1 = self._plate_region()
        z0, z1 = d("print.beam_z0"), d("print.beam_z1")
        y_open = self.y_h1 + c                            # open back of the ring, at the knee
        # The tibia's own arms turn about the knee in the same y slabs as this link's outer arms, and its bridge (full
        # width, bridge_u from the knee axis) swings below the ring (second attempt at task 3.5). So the bottom edge of
        # the outer arms, and of the web that joins them across the full width, climbs from beam_z0 to z_end on the
        # way to the ring, above the top edge of what the tibia's arms and bridge sweep between -150 and -20 degrees
        # (the bridge's corner at -150 is the highest point there), and the arms end 1.2 mm short of the circle of the
        # tibia's round ends. The web starts hip_clear from the femur axis, beyond the reach of the coxa bracket's
        # plate about it, so that the femur can go down to its limit.
        x_e = tx - self.arm_r - 1.2                        # end of the arms and the web (inside the ring's wall)
        x_r0 = fx + d("print.ramp_x0")
        z_end = d("print.ramp_z_end")
        x_t0 = fx + d("print.hip_clear")                   # start of the web
        prof = [(fx, z0), (x_r0, z0), (x_e, z_end), (x_e, z1), (fx, z1)]
        arm_a = self._arm_a(fx)
        arm_b = self._arm_b(fx)
        beam_a = poly_y(prof, self.y_armA0, self.y_armA1)
        beam_b = poly_y(prof, self.y_armB0, self.y_armB1)
        ring = self._holder_shell(tx, px0, px1, y_open, z0=pz0, z1=pz1)
        web = C(poly_y(prof, self.y_armA0, self.y_armB1), box(fx - 1.0, x_t0, -100, 100, -100, 100))
        body = U(arm_a, arm_b, beam_a, beam_b, web, ring)
        cuts = self._arm_a_cuts(fx) + self._arm_b_cuts(fx)
        # hose bore: straight in arm A at (y = y_bore, z = hose.offset), then an arc up through the top of the beam
        zb, R = d("hose.offset"), d("hose.min_bend_rigid")
        yh = self.y_bore
        z_edge = z1 + 3.0
        theta = math.acos(1 - (z_edge - zb + 3.0) / R)
        x_exit = tx - 10.0
        xa = x_exit - R * math.sin(theta)
        xs = fx - self.arm_r - 1.0
        line = cq.Edge.makeLine(V(xs, yh, zb), V(xa, yh, zb))
        mid_t = theta / 2
        arc = cq.Edge.makeThreePointArc(
            V(xa, yh, zb),
            V(xa + R * math.sin(mid_t), yh, zb + R * (1 - math.cos(mid_t))),
            V(xa + R * math.sin(theta), yh, zb + R * (1 - math.cos(theta))))
        rb = d("hose.bore") / 2
        cuts.append(sweep_bore([line, arc], rb, V(xs, yh, zb), V(1, 0, 0)))
        self._femur_bore_exit = (V(xa + R * math.sin(theta), yh, z_edge), V(math.sin(theta), 0, math.cos(theta)))
        self._femur_arc = (xa, yh, zb, R, theta)
        self._femur_bore_start = (V(fx - math.sqrt(max(self.arm_r ** 2 - zb ** 2, 1.0)), yh, zb), V(-1, 0, 0))
        # window for the servo cable through the web, over the width of the plug room (between the ring and arm B)
        gw = d("hose.groove_w")
        gz0 = -4.0
        cuts.append(box(x_t0 - 1.0, x_e + 1.0, self.y_room0, self.y_armB0, gz0, gz0 + gw))
        # screws of the cover, into the top of the ring's front and side walls
        pd = d("print.pilot_d") / 2
        for cx in (px0 + 6.0, px1 - 6.0):
            cuts.append(cyl_z(cx, (self.y_wall_out + self.y_wall_in) / 2, pz1 - 8.0, pz1 + 1, pd))
        return C(body, *cuts)

    def cover_tibia(self):
        """The lid of the ring (the knee's inner holder): same mechanism as cover_femur, at the top of the ring
        (the tibia servo, turned on its side, is tall: the ring's top is well above self.zc)."""
        d, c = self.d, self.c
        px0, px1, pz0, pz1 = self._plate_region()
        t = self.cov
        y_open = self.y_h1 + c
        lip = 2.0
        plate = box(px0, px1, self.y_wall_out - lip, y_open, pz1, pz1 + t)
        lipb = U(box(px1 - 14.0, px1, self.y_wall_out - lip, self.y_wall_out, pz1 - 6.0, pz1),
                 box(px0, px0 + 3.5, self.y_wall_out - lip, self.y_wall_out, pz1 - 6.0, pz1))
        cuts = []
        r = (3.0 + d("print.hole_clearance")) / 2
        for cx in (px0 + 6.0, px1 - 6.0):
            cuts.append(cyl_z(cx, (self.y_wall_out + self.y_wall_in) / 2, pz1 - 1, pz1 + t + 1, r))
        return C(U(plate, lipb), *cuts)

    # ---------------------------------------------------------- tibia: one fork (task 3.5)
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
        arm_a = self._arm_a(tx)
        arm_b = self._arm_b(tx)
        bu = d("print.bridge_u")
        beam_a = box(tx, tx + bu + 2.0, self.y_armA0, self.y_armA1, z0, z1)
        beam_b = box(tx, tx + bu + 2.0, self.y_armB0, self.y_armB1, z0, z1)
        # the two arms lean inward and merge, in two steps (a stepped taper, not a smooth lean: simpler booleans,
        # still one closed solid), into the single strut that carries the hose, the lap and the foot (as v1). The
        # first step, a bridge across the full width, starts bridge_u from the knee axis: beyond the circle that the
        # femur link's ring fills (about 21 mm), so that it passes the ring over the whole travel of the tibia.
        taper1 = box(tx + bu, tx + bu + 8.0, self.y_armA0, self.y_armB1, z0, z1)
        taper2 = box(tx + bu + 5.0, tx + bu + 12.5, -14.0, 14.0, z0, z1)
        strut = box(tx + bu + 10.0, xl1, y0, y1, z0, z1)
        body = U(arm_a, arm_b, beam_a, beam_b, taper1, taper2, strut)
        body = C(body, box(xl0, xl1 + 1, 0.0, y1 + 1, z0 - 1, z1 + 1))        # the +y half of the lap is the foot's
        cuts = [cyl_x(0.0, zb, tx + bu - 1.0, xl1 + 1, rb)]
        cuts += self._arm_a_cuts(tx) + self._arm_b_cuts(tx)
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
    "femur_link": [],                     # the ring's open top and the arms' flat faces are already down
    "cover_tibia": [],
    "tibia": [((0, 1, 0), -90)],          # standing on the end of the hubs (the knee side), the strut upwards
    "stub_cap": [((0, 1, 0), 90)],        # flange down
    "foot": [((0, 1, 0), -90)],          # tibia end down, the cup open at the top
}


def on_bed(name, shape):
    s = shape
    for axis, ang in BED["foot" if name.startswith("foot") else name]:
        s = s.rotate(V(0, 0, 0), V(*axis), ang)
    bb = s.BoundingBox()
    return s.translate(V(-bb.xmin, -bb.ymin, -bb.zmin))
