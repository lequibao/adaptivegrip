"""AdaptiveGrip single-finger mechanism for the 2804 gimbal motor: parametric model.

Run with FreeCAD's command-line interpreter (FreeCAD 1.x):

    "C:\\Program Files\\FreeCAD 1.1\\bin\\freecadcmd.exe" mechanism/finger/build.py

Writes to mechanism/finger/out/: one STL per printed part, assembly.step, top drawings and an isometric drawing
of the assembly (SVG).

Concept: the motor stands on the base on its own spacer stack (encoder board underneath), a 12-tooth pinion is
screwed to the rotor, and two spur-gear stages (12:60 and 12:72, module 1) turn a finger about a pivot: 30:1. The
finger closes against a fixed wall above a small table. Only rotating joints, all back-drivable, so nothing can
lock the way a screw does. Gears run on printed 6 mm axles that are part of the base and are held on by a printed
washer and one M3 screw each.

All dimensions in millimetres. Coordinates: z = 0 is the mounting surface (top of the base plate), the motor axis
is x = y = 0, the gear centres lie along +x.
"""
import math
import os

import FreeCAD as App
import MeshPart
import Part

V = App.Vector
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")

# ----------------------------------------------------------------------------------------------- parameters
# Motor and its spacer stack (measure these on your motor before printing the base).
STATOR_SQUARE = 13.4        # stator face: 4 x M2.5 on a square of this side (19 mm circle)
ROTOR_PCD = 16.0            # rotor face: 4 x M2.5 on this pitch circle
ROTOR_BOSS_D = 12.0         # raised hub on the rotor face
ROTOR_BOSS_H = 2.5
ROTOR_FACE_Z = 30.0         # rotor face above the mounting surface (motor + 6 mm spacer + board + 6 mm spacer)
MOTOR_D = 34.5
M25_CLEAR = 2.9             # clearance hole for M2.5
M25_HEAD_D = 6.2            # counterbore for an M2.5 screw head, or a nut on a standoff's stud
M25_HEAD_H = 2.4

# Gears
MODULE = 1.0
Z_PINION = 12               # on the rotor, and again on the compound gear
Z_WHEEL = 60                # compound gear, stage 1
Z_SECTOR = 72               # full tooth count of the finger's sector gear, stage 2
SHIFT = 0.2                 # profile shift: + on the pinions (less undercut), - on the wheels
BACKLASH = 0.15             # tooth thinning per gear, for printed teeth
MESH_PLAY = 0.10            # added to each centre distance
FACE_WHEEL = 7.0
FACE_FINGER = 7.0
BORE = 6.35                 # running bore on a 6.0 mm printed axle
AXLE_D = 6.0
PILLAR_D = 16.0
PILOT_M3 = 2.6              # hole a M3 screw cuts its own thread into

# Finger
FINGER_LEN = 48.0           # pivot to the middle of the pad
ARM_W = 12.0
PAD_LEN = 28.0
PAD_T = 4.0
PAD_H = 30.0
PHI_OPEN = 40.0             # arm angle (deg, from +x) at the open stop
PHI_CLOSED = -29.0          # arm angle with the pad against the fixed wall: 69 deg = 1.2 rad of travel

BASE_T = 5.0
PRINT_PLAY = 0.5            # axial play of gears on their axles

ISO_AZIMUTH = -135.0        # drawing only: the assembly is turned by this about z before it is tilted (deg)
ISO_ELEVATION = 35.264      # drawing only: viewpoint above the horizon (deg); 35.264 is the true isometric

# ----------------------------------------------------------------------------------------------- derived
A1 = MODULE * (Z_PINION + Z_WHEEL) / 2.0 + MESH_PLAY       # motor axis to compound axle
A2 = MODULE * (Z_PINION + Z_SECTOR) / 2.0 + MESH_PLAY      # compound axle to finger pivot
CX = A1                                                     # compound axle at (CX, 0)
PX = A1 + A2                                                # finger pivot at (PX, 0)

PINION_FLANGE_T = 5.2       # with M2.5 x 8 screws the thread goes 2.8 mm into the rotor (3 mm allowed)
PINION_NECK_T = 2.8
PINION_TEETH_L = 10.0
Z_TEETH0 = ROTOR_FACE_Z + PINION_FLANGE_T + PINION_NECK_T   # motor pinion teeth start
Z_WHEEL0 = Z_TEETH0 + (PINION_TEETH_L - FACE_WHEEL) / 2.0   # wheel centred on the pinion teeth
Z_WHEEL1 = Z_WHEEL0 + FACE_WHEEL
PINION2_L = 12.0
Z_FINGER0 = Z_WHEEL1 + (PINION2_L - FACE_FINGER) / 2.0      # finger centred on the second pinion
Z_FINGER1 = Z_FINGER0 + FACE_FINGER
Z_TABLE = Z_FINGER0 - 2.5                                    # table under the gripping zone


# ----------------------------------------------------------------------------------------------- helpers
def gear_outline(z, x=0.0, flank_points=10):
    """Points of an involute spur gear outline (tooth 0 centred on +x). Returns (points, tip_r, root_r)."""
    m = MODULE
    alpha = math.radians(20.0)
    r = m * z / 2.0
    rb = r * math.cos(alpha)
    topping = 0.15 if x > 0 else 0.0                        # keep a printable land on the shifted pinions
    ra = r + m * (1.0 + x) - topping
    rf = r - m * (1.25 - x)
    s = m * (math.pi / 2.0 + 2.0 * x * math.tan(alpha)) - BACKLASH

    def inv(t):
        return math.tan(t) - t

    def half(rr):                                           # half tooth angle at radius rr
        return s / (2.0 * r) + inv(alpha) - inv(math.acos(min(1.0, rb / rr)))

    r0 = max(rb, rf)
    radii = [r0 + (ra - r0) * i / (flank_points - 1) for i in range(flank_points)]
    polar = []
    for k in range(z):
        c = 2.0 * math.pi * k / z
        if rf < rb:
            polar.append((rf, c - half(rb)))
        polar += [(rr, c - half(rr)) for rr in radii]
        polar += [(rr, c + half(rr)) for rr in reversed(radii)]
        if rf < rb:
            polar.append((rf, c + half(rb)))
    assert half(ra) > 0.0, "pointed tooth"
    return [(rr * math.cos(t), rr * math.sin(t)) for rr, t in polar], ra, rf


def prism(points, height, z0=0.0):
    wire = Part.makePolygon([V(px, py, z0) for px, py in points] + [V(points[0][0], points[0][1], z0)])
    return Part.Face(wire).extrude(V(0, 0, height))


def gear(z, x, height, z0=0.0):
    pts, ra, rf = gear_outline(z, x)
    return prism(pts, height, z0), ra, rf


def cyl(d, h, x=0.0, y=0.0, z0=0.0):
    return Part.makeCylinder(d / 2.0, h, V(x, y, z0), V(0, 0, 1))


def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def rot(shape, angle_deg, cx=0.0, cy=0.0):
    s = shape.copy()
    s.rotate(V(cx, cy, 0), V(0, 0, 1), angle_deg)
    return s


def moved(shape, dx=0.0, dy=0.0, dz=0.0):
    s = shape.copy()
    s.translate(V(dx, dy, dz))
    return s


def rounded_plate(x0, x1, y0, y1, z0, z1, r):
    core = box(x0 + r, x1 - r, y0, y1, z0, z1).fuse(box(x0, x1, y0 + r, y1 - r, z0, z1))
    for cx, cy in ((x0 + r, y0 + r), (x1 - r, y0 + r), (x0 + r, y1 - r), (x1 - r, y1 - r)):
        core = core.fuse(cyl(2 * r, z1 - z0, cx, cy, z0))
    return core.removeSplitter()


# ----------------------------------------------------------------------------------------------- parts
def make_motor_pinion():
    """Local frame: z = 0 on the rotor face. Tooth gaps sit over the four screws so a driver reaches them."""
    body = cyl(ROTOR_PCD + 10.0, PINION_FLANGE_T)
    pts, ra, rf = gear_outline(Z_PINION, SHIFT)
    body = body.fuse(cyl(2.0 * rf, PINION_NECK_T, z0=PINION_FLANGE_T))
    teeth = prism(pts, PINION_TEETH_L, PINION_FLANGE_T + PINION_NECK_T)
    body = body.fuse(rot(teeth, 0.0))
    body = body.cut(cyl(ROTOR_BOSS_D + 0.6, ROTOR_BOSS_H + 0.3))            # seat over the rotor's raised hub
    for k in range(4):
        a = math.radians(45.0 + 90.0 * k)                                  # 12 teeth: gaps at 15, 45, 75 ... deg
        body = body.cut(cyl(M25_CLEAR, PINION_FLANGE_T + 0.1, ROTOR_PCD / 2 * math.cos(a), ROTOR_PCD / 2 * math.sin(a)))
    return body.removeSplitter()


def make_compound():
    """Local frame: z = 0 at the bottom of the wheel, axis at the origin."""
    wheel, ra, rf = gear(Z_WHEEL, -SHIFT, FACE_WHEEL)
    pinion, _, _ = gear(Z_PINION, SHIFT, PINION2_L, FACE_WHEEL)
    body = wheel.fuse(pinion)
    for k in range(6):                                                      # lightening holes
        a = math.radians(60.0 * k)
        body = body.cut(cyl(13.0, FACE_WHEEL, 18.5 * math.cos(a), 18.5 * math.sin(a)))
    body = body.cut(cyl(BORE, FACE_WHEEL + PINION2_L))
    return body.removeSplitter()


def make_finger():
    """Local frame: pivot at the origin, arm along +x, z = 0 at the bottom. Closing turns it clockwise."""
    pts, ra, rf = gear_outline(Z_SECTOR, -SHIFT)
    full = prism(pts, FACE_FINGER)
    # The mesh point is at 180 deg from the pivot in the world; the sector covers it over the whole swing.
    a0 = 180.0 - PHI_OPEN - 13.0
    a1 = 180.0 - PHI_CLOSED + 13.0
    wedge_pts = [(0.0, 0.0)]
    steps = 24
    for i in range(steps + 1):
        a = math.radians(a0 + (a1 - a0) * i / steps)
        wedge_pts.append((60.0 * math.cos(a), 60.0 * math.sin(a)))
    sector = full.common(prism(wedge_pts, FACE_FINGER))
    body = sector.fuse(cyl(18.0, FACE_FINGER))
    body = body.fuse(box(0.0, FINGER_LEN + PAD_LEN / 2.0, -ARM_W / 2.0, ARM_W / 2.0, 0.0, FACE_FINGER))
    pad = box(FINGER_LEN - PAD_LEN / 2.0, FINGER_LEN + PAD_LEN / 2.0, -ARM_W / 2.0 - PAD_T, -ARM_W / 2.0 + 0.5,
              0.0, PAD_H)
    body = body.fuse(pad)
    body = body.cut(cyl(BORE, PAD_H))
    return body.removeSplitter()


def pad_frame_box(x0, x1, y0, y1, z0, z1):
    """A box given in the finger's own frame at the closed angle, placed in the world."""
    return moved(rot(box(x0, x1, y0, y1, z0, z1), PHI_CLOSED), PX, 0.0)


def make_base():
    face_y = -ARM_W / 2.0 - PAD_T                                           # the finger pad's gripping face
    wall = pad_frame_box(FINGER_LEN - PAD_LEN / 2.0 - 2.0, FINGER_LEN + PAD_LEN / 2.0 + 2.0,
                         face_y - 5.0, face_y, 0.0, Z_FINGER0 + PAD_H)
    table = pad_frame_box(FINGER_LEN - PAD_LEN / 2.0 - 6.0, FINGER_LEN + PAD_LEN / 2.0 + 6.0,
                          face_y - 5.0, face_y + 26.0, 0.0, Z_TABLE)
    # open stop: a post the arm's back edge meets at PHI_OPEN
    sx, sy = 30.0, ARM_W / 2.0 + 5.0
    a = math.radians(PHI_OPEN)
    stop_x = PX + sx * math.cos(a) - sy * math.sin(a)
    stop_y = sx * math.sin(a) + sy * math.cos(a)
    stop = cyl(10.0, Z_FINGER1, stop_x, stop_y)

    uprights = wall.fuse(table).fuse(stop)
    uprights = uprights.fuse(cyl(PILLAR_D, Z_WHEEL0 - PRINT_PLAY, CX, 0.0))
    uprights = uprights.fuse(cyl(AXLE_D + 4.0, PRINT_PLAY, CX, 0.0, Z_WHEEL0 - PRINT_PLAY))      # thrust ring
    uprights = uprights.fuse(cyl(AXLE_D, FACE_WHEEL + PINION2_L + PRINT_PLAY, CX, 0.0, Z_WHEEL0))
    uprights = uprights.fuse(cyl(PILLAR_D, Z_FINGER0 - PRINT_PLAY, PX, 0.0))
    uprights = uprights.fuse(cyl(AXLE_D + 4.0, PRINT_PLAY, PX, 0.0, Z_FINGER0 - PRINT_PLAY))
    uprights = uprights.fuse(cyl(AXLE_D, FACE_FINGER + PRINT_PLAY, PX, 0.0, Z_FINGER0))

    box_all = uprights.BoundBox
    x0 = min(-MOTOR_D / 2.0 - 3.0, box_all.XMin - 3.0)
    x1 = box_all.XMax + 3.0
    y0 = min(-MOTOR_D / 2.0 - 5.0, box_all.YMin - 4.0)
    y1 = max(MOTOR_D / 2.0 + 5.0, box_all.YMax + 4.0)
    plate = rounded_plate(x0, x1, y0, y1, -BASE_T, 0.0, 6.0)
    body = plate.fuse(uprights)

    half = STATOR_SQUARE / 2.0
    for hx, hy in ((half, half), (-half, half), (half, -half), (-half, -half)):
        body = body.cut(cyl(M25_CLEAR, BASE_T, hx, hy, -BASE_T))
        body = body.cut(cyl(M25_HEAD_D, M25_HEAD_H, hx, hy, -BASE_T))       # screw heads flush underneath
    # pilot holes for the two retaining screws
    body = body.cut(cyl(PILOT_M3, 14.0, CX, 0.0, Z_WHEEL0 + FACE_WHEEL + PINION2_L + PRINT_PLAY - 14.0))
    body = body.cut(cyl(PILOT_M3, 14.0, PX, 0.0, Z_FINGER1 + PRINT_PLAY - 14.0))
    return body.removeSplitter(), (stop_x, stop_y)


def make_retainer():
    return cyl(14.0, 2.0).cut(cyl(3.4, 2.0))


def make_fit_test():
    """Ten-minute print to check the motor patterns, the axle fit and the tooth mesh before the big parts."""
    plate = rounded_plate(-14.0, 62.0, -14.0, 14.0, 0.0, 2.4, 4.0)
    half = STATOR_SQUARE / 2.0
    for hx, hy in ((half, half), (-half, half), (half, -half), (-half, -half)):
        plate = plate.cut(cyl(M25_CLEAR, 2.4, hx, hy))
    for k in range(4):
        a = math.radians(45.0 + 90.0 * k)
        plate = plate.cut(cyl(1.2, 2.4, ROTOR_PCD / 2 * math.cos(a), ROTOR_PCD / 2 * math.sin(a)))   # marks only
    plate = plate.cut(cyl(ROTOR_BOSS_D + 0.6, 2.4))
    plate = plate.fuse(cyl(AXLE_D, 8.0, 30.0, 0.0, 2.4))                    # axle stub
    ring = cyl(14.0, 5.0, 50.0, 0.0, 2.4).cut(cyl(BORE, 5.0, 50.0, 0.0, 2.4))
    return plate.fuse(ring).removeSplitter()


# ----------------------------------------------------------------------------------------------- assembly
def place_finger(finger, phi):
    return moved(rot(finger, phi), PX, 0.0, Z_FINGER0)


def meshed_positions(pinion, compound, finger, phi):
    """Place the three rotating parts with their teeth in mesh for the finger at angle phi (deg)."""
    # Finger: local sector tooth k centred at 2 pi k / Z_SECTOR; rotated by phi.
    # Stage 2: the compound's second pinion must have a tooth where the sector has a gap, on the line of centres.
    pitch_s = 360.0 / Z_SECTOR
    pitch_p = 360.0 / Z_PINION
    # angle of the sector (in its own frame) that faces the compound axle (world 180 deg)
    facing = (180.0 - phi) % pitch_s                                         # offset from a tooth centre
    # the pinion needs a GAP facing 0 deg (towards the pivot) when the sector presents a tooth centre, and it
    # turns Z_SECTOR / Z_PINION times as far in the opposite sense
    comp_angle = pitch_p / 2.0 + facing * Z_SECTOR / Z_PINION
    comp = moved(rot(compound, comp_angle), CX, 0.0, Z_WHEEL0)
    # Stage 1: wheel tooth k of the compound at comp_angle + 360 k / Z_WHEEL; the motor pinion sits at world
    # 180 deg from the compound axle.
    pitch_w = 360.0 / Z_WHEEL
    facing_w = (180.0 - comp_angle) % pitch_w
    pin_angle = pitch_p / 2.0 + facing_w * Z_WHEEL / Z_PINION
    pin = moved(rot(pinion, pin_angle), 0.0, 0.0, ROTOR_FACE_Z)
    return pin, comp, place_finger(finger, phi)


def export_stl(shape, name):
    mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=0.03, AngularDeflection=0.25, Relative=False)
    path = os.path.join(OUT, name + ".stl")
    mesh.write(path)
    return path


def svg_view(shapes, direction, path, top=True):
    import TechDraw
    comp = Part.makeCompound(shapes)
    body = TechDraw.projectToSVG(comp, direction)
    bb = comp.BoundBox
    if top:                      # looking down: x to the right, y up (SVG y is down, the projection flips it)
        x0, y0, w, h = bb.XMin - 6.0, -bb.YMax - 6.0, bb.XLength + 12.0, bb.YLength + 12.0
    else:                        # looking along +y: x to the right, z up
        x0, y0, w, h = bb.XMin - 6.0, -bb.ZMax - 6.0, bb.XLength + 12.0, bb.ZLength + 12.0
    with open(path, "w", encoding="utf-8") as handle:
        handle.write('<svg xmlns="http://www.w3.org/2000/svg" viewBox="%g %g %g %g" width="%d" height="%d">\n'
                     % (x0, y0, w, h, int(4.0 * w), int(4.0 * h)))
        handle.write('<rect x="%g" y="%g" width="%g" height="%g" fill="white"/>\n' % (x0, y0, w, h))
        handle.write('<g stroke="black" stroke-width="0.25" fill="none">\n' + body + "\n</g>\n</svg>\n")


def svg_iso(shapes, path, azimuth, elevation):
    """Hidden-line view from the front, from above and from one side.

    The assembly is turned and then projected from above, so the result has x to the right and the model's z up
    the page whatever the angles are. Edges become plain polylines: outlines and sharp edges heavy, the lines
    where two faces meet smoothly light.
    """
    import TechDraw
    comp = Part.makeCompound(shapes).copy()
    comp.rotate(V(0, 0, 0), V(0, 0, 1), azimuth)
    comp.rotate(V(0, 0, 0), V(1, 0, 0), -(90.0 - elevation))
    groups = TechDraw.projectEx(comp, V(0, 0, 1))          # V, V1, VN, VO, VI, then the same five hidden
    heavy = [groups[0], groups[3]]                         # sharp edges and outlines
    light = [groups[1], groups[2]]                         # smooth and sewn edges

    def polylines(parts):
        lines = []
        for part in parts:
            for edge in part.Edges:
                if edge.Length < 1e-4:
                    continue
                lines.append([(p.x, -p.y) for p in edge.discretize(Deflection=0.02)])
        return lines

    def paths(lines):
        return "\n".join('<path d="M' + " L".join("%.2f %.2f" % xy for xy in line) + '"/>' for line in lines)

    heavy_lines, light_lines = polylines(heavy), polylines(light)
    xs = [x for line in heavy_lines + light_lines for x, _ in line]
    ys = [y for line in heavy_lines + light_lines for _, y in line]
    x0, y0, w, h = min(xs) - 6.0, min(ys) - 6.0, max(xs) - min(xs) + 12.0, max(ys) - min(ys) + 12.0
    with open(path, "w", encoding="utf-8") as handle:
        handle.write('<svg xmlns="http://www.w3.org/2000/svg" viewBox="%.2f %.2f %.2f %.2f" width="%d" height="%d">\n'
                     % (x0, y0, w, h, int(4.0 * w), int(4.0 * h)))
        handle.write('<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" fill="white"/>\n' % (x0, y0, w, h))
        handle.write('<g stroke="#8a8a8a" stroke-width="0.12" fill="none" stroke-linecap="round">\n'
                     + paths(light_lines) + "\n</g>\n")
        handle.write('<g stroke="black" stroke-width="0.2" fill="none" stroke-linecap="round" stroke-linejoin="round">\n'
                     + paths(heavy_lines) + "\n</g>\n</svg>\n")


def main():
    os.makedirs(OUT, exist_ok=True)
    pinion = make_motor_pinion()
    compound = make_compound()
    finger = make_finger()
    base, stop_xy = make_base()
    retainer = make_retainer()
    fit = make_fit_test()

    print("centre distances: motor-compound %.2f, compound-pivot %.2f; ratio %.1f : 1" % (
        A1, A2, (Z_WHEEL / Z_PINION) * (Z_SECTOR / Z_PINION)))
    print("heights: rotor face %.1f, motor pinion teeth %.1f..%.1f, wheel %.1f..%.1f, second pinion ..%.1f, "
          "finger %.1f..%.1f, table %.1f" % (ROTOR_FACE_Z, Z_TEETH0, Z_TEETH0 + PINION_TEETH_L, Z_WHEEL0, Z_WHEEL1,
                                             Z_WHEEL1 + PINION2_L, Z_FINGER0, Z_FINGER1, Z_TABLE))
    for name, shape in (("base", base), ("motor_pinion", pinion), ("compound_gear", compound), ("finger", finger),
                        ("retainer", retainer), ("fit_test", fit)):
        bb = shape.BoundBox
        print("%-14s valid=%s  volume %.1f cm3  size %.1f x %.1f x %.1f mm" % (
            name, shape.isValid(), shape.Volume / 1000.0, bb.XLength, bb.YLength, bb.ZLength))

    # ---- checks: nothing may overlap, at several finger angles and tooth phases
    motor = cyl(MOTOR_D, ROTOR_FACE_Z - 13.6, z0=13.6).fuse(cyl(ROTOR_BOSS_D, ROTOR_BOSS_H, z0=ROTOR_FACE_Z))
    board = cyl(32.0, 1.6, z0=6.0)
    worst = 0.0
    for phi in (PHI_OPEN, 25.0, 10.0, 3.7, 0.0, -11.3, -20.0, PHI_CLOSED):
        pin, comp, fin = meshed_positions(pinion, compound, finger, phi)
        pairs = (("pinion/compound", pin, comp), ("compound/finger", comp, fin), ("finger/base", fin, base),
                 ("compound/base", comp, base), ("pinion/base", pin, base), ("finger/pinion", fin, pin),
                 ("motor/base", motor, base), ("motor/compound", motor, comp), ("board/base", board, base),
                 ("finger/motor", fin, motor))
        report = []
        for label, a, b in pairs:
            vol = a.common(b).Volume
            if vol > 0.05:
                report.append("%s %.2f mm3" % (label, vol))
            worst = max(worst, vol)
        print("finger at %+6.1f deg: %s" % (phi, "; ".join(report) if report else "no overlap"))
    print("largest overlap anywhere: %.3f mm3" % worst)
    # The check must be able to fail: half a tooth out of step, the gears do collide.
    pin, comp, fin = meshed_positions(pinion, compound, finger, 0.0)
    wrong = moved(rot(compound, 360.0 / Z_PINION / 2.0 + 360.0 / Z_SECTOR / 2.0 * Z_SECTOR / Z_PINION), CX, 0.0, Z_WHEEL0)
    print("control, compound gear half a tooth out of step: overlap with the finger %.1f mm3, with the motor pinion %.1f mm3" % (
        wrong.common(fin).Volume, moved(rot(compound, 0.0), CX, 0.0, Z_WHEEL0).common(moved(rot(pinion, 0.0), 0, 0, ROTOR_FACE_Z)).Volume))

    # ---- files
    export_stl(base, "base")
    export_stl(pinion, "motor_pinion")
    export_stl(compound, "compound_gear")
    export_stl(finger, "finger")
    export_stl(retainer, "retainer")
    export_stl(fit, "fit_test")
    pin, comp, fin = meshed_positions(pinion, compound, finger, 10.0)
    ret1 = moved(retainer, CX, 0.0, Z_WHEEL0 + FACE_WHEEL + PINION2_L + PRINT_PLAY)
    ret2 = moved(retainer, PX, 0.0, Z_FINGER1 + PRINT_PLAY)
    assembly = [base, motor, board, pin, comp, fin, ret1, ret2]
    Part.makeCompound(assembly).exportStep(os.path.join(OUT, "assembly.step"))
    svg_view(assembly, V(0, 0, 1), os.path.join(OUT, "view_top.svg"))
    fin_open = place_finger(finger, PHI_OPEN)
    fin_closed = place_finger(finger, PHI_CLOSED)
    svg_view([base, motor, pin, comp, fin_open, fin_closed], V(0, 0, 1), os.path.join(OUT, "view_top_swing.svg"))
    svg_iso(assembly, os.path.join(OUT, "view_iso.svg"), ISO_AZIMUTH, ISO_ELEVATION)
    print("written to " + OUT)


main()
