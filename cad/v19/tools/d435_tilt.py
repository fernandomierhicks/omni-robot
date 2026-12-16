"""cad/v19 (Dec 15, round 2): the D435 tilts between 20 and 30 deg down on an STS3215 that drives it directly, beside the camera; the stereo
pair's holders are part of the tower; the tower is two printed parts (Fernando, Dec 15: "I dont like the crank based design I thought you would
have put the servo next to the camera and attach it direcly. Stereo cameras can go a litle higher if needed. Stereo cameras moutns need to be
extra sturdy, ideally same part as the arm riser. We can use the same ball bearings as we do on the wheel rollers for the realsense."; he chose
the two-part tower: the boards stand above the SO-101's seat, so one part printed seat-down cannot carry them).
Why the tilt: simulation/v14 stereo (20 deg while driving: no hits on lidar-invisible hazards; 30 deg for picking, the floor at x 0.363).
The first round's crank, pin and lock (Dec 15, round 1) are superseded: README, "The D435 tilt".

The layout, robot frame (x forward, z up, mm), the camera drawn at 30 deg and turned about the axis for 20:
  * the axis Q runs along y 14.5 mm behind the camera's back face, 7 mm under its middle (camera frame (-27, y, -7): robot (163.9, y, 200.4)):
    the D435's USB-C plug leaves its -y end at the back (camera x -12.5..-6), so the -y bearing's housing (r 9) has to sit clear of it
    (12.5 mm), and the servo's case (24.8 tall, centred on its shaft) has to clear floor 2 (z 188.0 > 186.5);
  * the STS3215 lies on +y, its shaft on Q, its horn toward the camera: the cradle's +y hub bolts to the horn (4 x M3 x 10). The case
    (y 58..93.3) sits outside the SO-101 plate's edge (|y| 56) in a cage with an open top: it drops in from above (the stereo board's
    plate stands 2.2 mm ahead of its front end), a lip behind the horn and four M2 x 6 through the cage's outer wall into its back's holes;
  * on -y, a 687 (7 x 14 x 5, the wheel rollers' bearing) in the tower's -y wall (pressed from outside onto a lip), a printed sleeve
    through it from outside and an M3 x 12 into the cradle: the inner race is clamped between the sleeve's flange and a land on the cradle;
  * the stops: a nub on an arm of the hub, 36.9 mm behind Q, in a window of the +y wall (as round 1: 0.1 mm of print error is 0.16 deg);
  * no servo: a printed blank in the cage, the servo's size, bolted to the hub's horn holes (2 x M3 x 16: one diagonal pair for 30 deg,
    the other for 20 deg; its pilots for the two are 80 deg apart) and to the cage like the servo (4 x M2 x 6): the camera stands rigid.
Parts:
  riser_arm           the tower's body, printed bottom-down: side and rear walls, the servo's cage, the 687's seat, the stop window, both
                      stereo boards' plates (posts, webs, feet), the -y rib and beam to the right board, columns for the SO-101's rear screws
  riser_arm_top       the SO-101's seat (v18's plate: slots, pilots, fin access holes), printed seat-down, on the body: the two rear floor
                      screws and the SO-101's rear pair (M3 x 35) clamp it
  bracket_d435_tilt   the cradle: back plate (the camera's two M3 x 8), the +y hub on the horn (and its arm with the nub), the -y arm (the
                      687's land and the pivot screw's pilot)
  sleeve_d435_tilt    the -y pivot's sleeve (Ø7 through the 687, a Ø9 flange on its inner race)
  blank_d435_tilt     no-servo build only: the servo's stand-in in the cage
Bought: the STS3215 (7th ID on the arm's bus, VERIFY the ID), its plug and lead to the bus adapter, a 687 (2RS or ZZ), the D435, its USB-C
plug and lead; the stereo boards (stereo_mount.py), their plugs, leads and trigger wire.
Run: python d435_tilt.py [build | check | export | export_quick | all]
"""
import json
import math
import os
import sys
from pathlib import Path

import numpy as np
import build123d as b
from shapely import affinity, union_all
from shapely.geometry import LineString, Point, Polygon, box as sbox

sys.path.insert(0, str(Path(__file__).resolve().parent))
import arm_tower as AT                                                 # noqa: E402
import base as B                                                       # noqa: E402
import d435_riser as D                                                 # noqa: E402
import hardware as H                                                   # noqa: E402
import pod as P                                                        # noqa: E402
import stereo_mount as SM                                              # noqa: E402
import wheel_motor as W                                                # noqa: E402
from dims import M3_CLR, M3_PILOT                                      # noqa: E402

box, cyl = P.box, W.cyl
OUT = W.ROOT / 'step_export' / 'tilt'
VAL = W.ROOT / 'validation' / 'tilt'
STEREO = os.environ.get('TILT_STEREO', 'one')                          # Dec 16 exploration (Fernando: "explore having the camera mounts as
SEP = STEREO == 'separate'                                             # separate parts, still very sturdy and with several attachment points to
if SEP:                                                                # arm mount and deck ... a tiltable realsense before the cameras arrive"):
    OUT = W.ROOT / 'step_export' / 'tilt_sep'                          # TILT_STEREO=separate draws each board's mount as its own part
    VAL = W.ROOT / 'validation' / 'tilt_sep'
REF_PARTS = W.ROOT / 'reference' / 'parts'
Z_FLOOR, BASE_Z, PLATE_TOP = AT.Z_FLOOR, AT.BASE_Z, AT.PLATE_TOP
UNDER = AT.TOWER['under']                                              # the seat's underside, the body's top (205)
Y_TOP = 56.2                                                           # above z 205 the body stays outside |y| 56.2 (the seat is |y| 56)

# ---- the motion ------------------------------------------------------------------------------------------------------------------------------
T_REF = D.POSE[1]                                                      # 30: every moving part is drawn at this tilt
TILTS = (20.0, 30.0)                                                   # the stops
SWEEP = (20.0, 22.5, 25.0, 27.5, 30.0)
_q = D.to_r((-27.0, 0.0, -7.0))                                        # the axis: (-27, -7) in d435_riser's camera frame (the
QX, QZ = float(_q[0]), float(_q[2])                                    # servo can go no lower: its case is 1.5 over floor 2)
CAM_DZ = 7.0                                                           # Dec 15 r3 (Fernando: "cant we just lower the camera a bit"): the
                                                                       # camera 7 mm under d435_riser's pose, the axis kept; its top at 20 deg
                                                                       # is 205.8 (was 212.7, deep in the seat); the limit is the frozen front
                                                                       # fin at 30 deg (1.17 mm at 7, 0.11 at 9)
CAM_C = (float(D.POSE[0][0]), 0.0, float(D.POSE[0][2]) - CAM_DZ)       # the camera's centre at 30 deg (robot frame)
Q_CAM = tuple(float(v) for v in D.cam_R(T_REF, 0.0).T @ (np.array([QX, 0.0, QZ]) - np.array(CAM_C)))   # the axis in the camera frame


def to_r(p):
    """camera frame (at 30 deg, this file's lowered pose) -> robot"""
    return D.to_r(p, CAM_C, T_REF)


def cam_loc():
    return D.cam_loc(CAM_C, T_REF)


def cam_box(x0, x1, y0, y1, z0, z1):
    (x0, x1), (y0, y1), (z0, z1) = sorted((x0, x1)), sorted((y0, y1)), sorted((z0, z1))
    return box(x0, x1, y0, y1, z0, z1).moved(cam_loc())


R_STOP, NUB_UP = 18.0, 20.0                                            # Dec 15 r2 (Fernando: "move stops to the hub"): the nub on a short lug of
                                                                       # the hub, 18 mm from the axis, 20 deg above the rearward level at 25 deg:
                                                                       # 0.1 mm of print error is 0.32 deg (the servo's encoder gives the angle
                                                                       # the TF uses); its 30 deg face lies 6 mm up in the seat


def ry(v, deg):
    """Ry(deg) on (x, z) pairs (d435_riser.cam_R's sense: + tilts the view down)"""
    t = math.radians(deg)
    v = np.asarray(v, float)
    return np.stack([v[..., 0] * math.cos(t) + v[..., 1] * math.sin(t), -v[..., 0] * math.sin(t) + v[..., 1] * math.cos(t)], -1)


def turn_pt(p, dt, about=None):
    """an (x, z) point turned by dt deg about Q"""
    a = np.asarray((QX, QZ) if about is None else about, float)
    return a + ry(np.asarray(p, float) - a, dt)


def turn_poly(g, dt):
    return affinity.rotate(g, -dt, origin=(QX, QZ))                    # shapely's (x, z) plane: + is ccw, Ry(+) is cw


def turn(s, t):
    """a solid drawn at 30 deg, turned to tilt t about the axis"""
    if abs(t - T_REF) < 1e-9 or s is None:
        return s
    return s.moved(b.Location((QX, 0, QZ)) * b.Location((0, 0, 0), (0, 1, 0), t - T_REF) * b.Location((-QX, 0, -QZ)))


def at25(p25, t):
    """a point given in the 25 deg pose (x, z), at tilt t"""
    return turn_pt(p25, t - 25.0)


def cpt(xc, zc):
    p = to_r((xc, 0.0, zc))
    return (float(p[0]), float(p[2]))


def cpoly(x0, x1, z0, z1):
    """a rectangle in the camera frame (x along the view, z up), as an (x, z) polygon in the robot frame at 30 deg"""
    return Polygon([cpt(x0, z0), cpt(x1, z0), cpt(x1, z1), cpt(x0, z1)])


SEG_MAX, TURN_MAX = 2.0, 20.0                                          # a polygon's arcs: segments under 2 mm turning under 20 deg a vertex


def ring_edges(coords, P, Vd):
    """a closed (u, v) ring as build123d edges: straight runs as lines, each run of short, gently turning segments (a buffer's round, a
    sweep's arc) as one spline, tangent to the lines beside it where they meet it gently (Fernando, Dec 15: the polygons' rounds showed as
    hatched strips of facets). P maps (u, v) to a 3D point, Vd a (u, v) direction to a 3D vector"""
    p = [np.asarray(c, float) for c in coords]
    q = [p[0]]
    for c in p[1:]:
        if np.linalg.norm(c - q[-1]) > 1e-4:
            q.append(c)
    while len(q) > 1 and np.linalg.norm(q[0] - q[-1]) < 1e-4:
        q.pop()
    p = np.array(q)
    n = len(p)
    d = np.roll(p, -1, 0) - p
    L = np.linalg.norm(d, axis=1)
    u = d / L[:, None]
    gentle = np.einsum('ij,ij->i', np.roll(u, 1, 0), u) > math.cos(math.radians(TURN_MAX))   # at vertex i: segments i-1 and i
    short = L < SEG_MAX
    smooth_v = gentle & short & np.roll(short, 1)
    V = lambda a: b.Vector(*P(a))                                       # noqa: E731
    if smooth_v.all():
        return [b.Edge.make_spline([V(a) for a in p], periodic=True)]
    s0 = int(np.flatnonzero(~smooth_v)[0])
    edges, run = [], [s0]
    for k in range(1, n + 1):
        i = (s0 + k) % n
        run.append(i)
        if k == n or not smooth_v[i]:
            if len(run) == 2:
                edges.append(b.Edge.make_line(V(p[run[0]]), V(p[run[1]])))
            else:
                a, z = run[0], run[-1]
                t0 = u[(a - 1) % n] if gentle[a] else u[a]
                t1 = u[z] if gentle[z] else u[(z - 1) % n]
                edges.append(b.Edge.make_spline([V(p[j]) for j in run], tangents=[b.Vector(*Vd(t0)), b.Vector(*Vd(t1))]))
            run = [i]
    return edges


def curved_solid(poly, P, Vd, direction, amount, fallback):
    """a polygon (or several, with holes) as faces of lines and splines, extruded; the plain polygon if OCC refuses"""
    out = None
    for g in (poly.geoms if hasattr(poly, 'geoms') else [poly]):
        if g.is_empty or g.area < 1e-6:
            continue
        try:
            outer = b.Wire(ring_edges(list(g.exterior.coords), P, Vd))
            inner = [b.Wire(ring_edges(list(r.coords), P, Vd)) for r in g.interiors]
            sol = b.extrude(b.Face(outer, inner), amount=amount, dir=direction)
            if not sol.is_valid or sol.volume < 1e-6:
                raise ValueError('invalid')
        except Exception:                                              # noqa: BLE001
            sol = fallback(g)
        out = sol if out is None else out + sol
    return out


def cprism(poly, z0, z1):
    """a plan outline extruded z0..z1, its rounds as true curves"""
    return curved_solid(poly, lambda a: (a[0], a[1], z0), lambda t: (t[0], t[1], 0.0), (0, 0, 1), z1 - z0, lambda g: B.prism(g, z0, z1))


def xz(poly, y0, y1):
    """an (x, z) polygon (or several) extruded over y0..y1, its holes cut, its rounds as true curves"""
    y0, y1 = sorted((y0, y1))

    def plain(g):
        sol = AT.xz_solid(Polygon(g.exterior), y0, y1)
        for r in g.interiors:
            sol = sol - AT.xz_solid(Polygon(r), y0 - 0.1, y1 + 0.1)
        return sol
    return curved_solid(poly, lambda a: (a[0], y0, a[1]), lambda t: (t[0], 0.0, t[1]), (0, 1, 0), y1 - y0, plain)


def ycyl(r, x, z, y0, y1):
    y0, y1 = sorted((y0, y1))
    return b.Solid.make_cylinder(r, y1 - y0, b.Plane(origin=(x, y0, z), z_dir=(0, 1, 0)))


def seg_chain(pts, r):
    out = None
    for p0, p1 in zip(pts[:-1], pts[1:]):
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        L = float(np.linalg.norm(p1 - p0))
        if L < 1e-6:
            continue
        seg = b.Solid.make_cylinder(r, L, b.Plane(origin=tuple(p0), z_dir=tuple((p1 - p0) / L))) + b.Solid.make_sphere(r).moved(b.Location(tuple(p1)))
        out = seg if out is None else out + seg
    return out


# ---- the servo (the STS3215 model: its X along robot x, Y up, Z (the horn side) toward -y) -----------------------------------------------------
SERVO_R = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])           # rows: robot x, y, z of the model's (X, Y, Z)
SHAFT_X = 11.25                                                        # the output's X in the model (its Y 0)
CASE_FACE_Y = 58.0                                                     # the case's horn face (model Z 17): 2 mm outside the seat's edge
_T = np.array([QX - SHAFT_X, CASE_FACE_Y + 17.0, QZ])


def servo_T():
    T = np.zeros((3, 4))
    T[:, :3] = SERVO_R
    T[:, 3] = _T
    return T


def servo_pt(X, Y, Z):
    return SERVO_R @ np.array([X, Y, Z], float) + _T


HORN_Y = float(servo_pt(0, 0, 18.7)[1])                                # 56.3: the horn's face (the hub bolts to it)
BACK_Z = -15.9                                                         # the case's back (model Z) with the wheel off (below)
CASE = dict(x=(QX - SHAFT_X - 22.7, QX - SHAFT_X + 22.7), y=(CASE_FACE_Y, float(servo_pt(0, 0, BACK_Z)[1])), z=(QZ - 12.4, QZ + 12.4))
BACK_WHEEL = dict(X=12.5, Y=0.0, r=10.0, z=(-15.6, -18.3))             # Dec 15 r3 (Fernando: "remove the second shaft wheel thing from the servo,
                                                                       # not needed"): the model's back disc (Ø20, four Ø2.5 holes) and its Ø6 hub
BACK_PAD = dict(X=(-17.4, -4.2), Y=(-9.2, 9.2), z=-17.7)               # the back's tapered pad (kept: a pocket in the cage's outer wall)
HORN_HOLES = [(4.95, 4.9), (-4.95, -4.9), (-4.95, 4.9), (4.95, -4.9)]  # (dX, dY) round the output (the model's Ø2.5 holes, VERIFY the thread)
BACK_HOLES = [(4.2, 10.25), (4.2, -10.25), (-20.3, 10.25), (-20.3, -10.25)]   # the back's four (the model's Ø1.5 holes' centres, Dec 15;
                                                                       # were 0.8 off, read from their bounding boxes' edges; VERIFY depth):
                                                                       # the cage's M2 x 6
SERVO_LEAD = dict(w=2.6)                                               # the 3-wire lead as a Ø2.6 round (a flat ribbon, VERIFY)


def horn_pts(t=T_REF):
    """the horn holes' (x, z) at tilt t (the horn turns with the cradle; drawn at 30 deg)"""
    return [tuple(turn_pt((QX + dx, QZ + dz), t - T_REF)) for dx, dz in HORN_HOLES]


def servo_items():
    sv = b.import_step(str(REF_PARTS / 'SO-101_STS3215_03a.step'))
    W_ = BACK_WHEEL                                                    # the back wheel off (model frame, before placing)
    sv = sv - b.Solid.make_cylinder(W_['r'] + 0.1, 5.0, b.Plane(origin=(W_['X'], W_['Y'], W_['z'][0] - 0.02), z_dir=(0, 0, -1)))
    sv = (sv.solids()[0] if len(sv.solids()) == 1 else sv).moved(W.loc(servo_T()))
    # the plug in the lower socket (model X -3..1.8, Y -8.6..-1.8, out of the back to Z -26.5): a Molex 5264-type housing, VERIFY
    c = np.array([servo_pt(X, Y, Z) for X in (-3.0, 1.8) for Y in (-8.6, -1.8) for Z in (-19.4, -26.5)])
    plug = box(c[:, 0].min(), c[:, 0].max(), c[:, 1].min(), c[:, 1].max(), c[:, 2].min(), c[:, 2].max())
    p0 = servo_pt(-0.6, -5.2, -26.5)
    r = SERVO_LEAD['w'] / 2
    # out of the cage's back, back along it inboard of the feet's screws, down to floor 2 behind the cage, along it to the tower's rear, up the rear to the
    # bus adapter's servo port (its place VERIFY)
    route = [p0, (p0[0], 102.5, p0[2]), (118.0, 102.5, p0[2]), (118.0, 98.0, Z_FLOOR + r + 0.3), (99.0, 84.0, Z_FLOOR + r + 0.3),
             (99.0, 40.0, Z_FLOOR + r + 0.3), (99.0, 39.5, 192.0), (99.0, 39.5, 246.0), (99.0, 20.0, 252.0), (100.5, 12.0, 253.6)]
    return dict(servo_tilt=sv, plug_servo_tilt=plug, lead_servo_tilt=seg_chain(route, r)), route


# ---- the cradle ------------------------------------------------------------------------------------------------------------------------------
C = dict(plate=(-16.5, -12.5), plate_z=(-12.5, 8.5), half_w=45.4,     # back plate (camera x, z), half width (the camera: 45)
         hub_y=(44.0, 55.0), hub_r=12.0, boss_r=11.0,                  # +y hub: overlapping the back plate's end (behind the camera) to 1.2 off the
         hub_hole=4.3,                                                 # cage's lip; its boss on the horn, over the output's hub (r 3.95, 1.5 proud)
         arm_y=(44.0, 50.4), arm_h=8.0, nub=(7.0, 6.0), nub_y=(50.4, 55.0),   # the hub's arm to the nub, in the +y wall's window
         larm_y=(-48.8, -40.0), larm_r=8.0,                            # -y arm (behind the camera: y to -40)
         land_r=4.3, land_y=(-51.2, -48.8),                            # the 687's inner race lands here (its outer face at y -51.2)
         plug_clr=0.6, horn_cb=(6.8, 48.6), horn_l=10.0, blank_l=16.0)  # counterbores (Ø, the heads' bearing face y)
WALL_IN, WALL_OUT = 51.4, 56.0                                         # the +y wall at the stop window (|y|)
BRG = dict(od=14.0, id=7.0, w=5.0, pocket_r=7.025, y=(-56.2, -51.2), lip_y=(-51.2, -50.0), lip_r=5.35,   # 687 (Ø14.05 seat: coupon_687
          house_r=9.6)                                                 # cell 2, wheel rollers); the lip holds the outer race (r 6..7) inward: a
                                                                       # U open upward (the cradle's land drops through it); the housing (r 9.6)
                                                                       # rises 4.6 above the seat's underside into a pocket in the seat
SLEEVE = dict(flange_r=4.5, flange_t=1.5, barrel_r=3.475, barrel_l=4.8, bore_r=1.6, screw_l=12.0)


def nub_centre25():
    """the nub's centre in the 25 deg pose: R_STOP from the axis, NUB_UP deg above the rearward level (its 30 deg face inside the seat)"""
    a = math.radians(NUB_UP)
    return QX - R_STOP * math.cos(a), QZ + R_STOP * math.sin(a)


def nub_poly(t):
    x, z = nub_centre25()
    w, h = C['nub']
    return turn_poly(sbox(x - w / 2, z - h / 2, x + w / 2, z + h / 2), t - 25.0)


def stop_lines():
    """the window's two faces: the nub's top at 30 and its bottom at 20 (each 5 deg off level), as (point, direction) in (x, z)"""
    top = np.array(nub_poly(30.0).exterior.coords)[:4]
    bot = np.array(nub_poly(20.0).exterior.coords)[:4]
    t = sorted(top, key=lambda p: -p[1])[:2]
    u = sorted(bot, key=lambda p: p[1])[:2]
    return (np.array(t[0]), np.array(t[1]) - np.array(t[0])), (np.array(u[0]), np.array(u[1]) - np.array(u[0]))


def line_at_x(line, x):
    p, d = line
    return float(p[1] + (x - p[0]) * d[1] / d[0])


def window_x():
    xs = [c for t in np.linspace(20, 30, 21) for c in nub_poly(t).bounds[0::2]]
    return min(xs) - 1.0, max(xs) + 1.0


def window_poly():
    """the body's slot for the nub: its floor is the 20 deg stop; open upward (the cradle drops in from above)"""
    x0, x1 = window_x()
    _, bot = stop_lines()
    return Polygon([(x0, line_at_x(bot, x0)), (x1, line_at_x(bot, x1)), (x1, UNDER + 1.0), (x0, UNDER + 1.0)])


def seat_stop():
    """(pocket, tab) in the seat over the slot: the seat's 30 deg stop face (pocket above z 205 where the face is higher, a tab hanging into
    the slot where it is lower; the tab 0.15 narrower than the slot a side)"""
    x0, x1 = window_x()
    top, _ = stop_lines()
    above = Polygon([(x0 - 5, line_at_x(top, x0 - 5)), (x1 + 5, line_at_x(top, x1 + 5)), (x1 + 5, 400.0), (x0 - 5, 400.0)])
    pocket = sbox(x0, UNDER - 5.0, x1, 400.0).difference(above)
    tab = above.intersection(sbox(x0 + 0.15, 150.0, x1 - 0.15, UNDER + 0.5))
    return pocket, (tab if tab.area > 0.01 else None)


def hub_poly():
    (x0, x1), (z0, z1) = C['plate'], C['plate_z']
    return union_all([cpoly(x0, x1 - 1.0, z0, z1), Point(QX, QZ).buffer(C['hub_r'], 64)]).convex_hull


def arm_poly():
    """the lug from the hub to the nub (drawn at 30 deg), the nub's outline included"""
    cx, cz = at25(nub_centre25(), T_REF)
    return union_all([LineString([(QX, QZ), (cx, cz)]).buffer(C['arm_h'] / 2, 32), nub_poly(T_REF)]).convex_hull


def larm_poly():
    (x0, x1), (z0, z1) = C['plate'], C['plate_z']
    return union_all([cpoly(x0, x1 - 1.0, z0, z1), Point(QX, QZ).buffer(C['larm_r'], 64)]).convex_hull


def cradle():
    """(solid at 30 deg, hw at 30 deg): back plate, +y hub (+ boss, + arm with the nub), -y arm with the 687's land; holes"""
    (x0, x1), (z0, z1) = C['plate'], C['plate_z']
    hw_ = C['half_w']
    cr = xz(cpoly(x0, x1, z0, z1), -hw_, hw_)
    cr = cr + xz(hub_poly(), *C['hub_y'])
    cr = cr + ycyl(C['boss_r'], QX, QZ, C['hub_y'][1] - 0.01, HORN_Y)
    cr = cr + xz(arm_poly(), *C['arm_y'])
    cr = cr + xz(nub_poly(T_REF), *C['nub_y'])
    cr = cr + xz(larm_poly(), *C['larm_y'])
    cr = cr + ycyl(C['land_r'], QX, QZ, C['land_y'][0], C['land_y'][1] + 0.01)
    cr = cr.clean()
    # the output's hub (1.5 proud of the horn); the horn's four M3 (clearance + counterbores from the hub's inner face). The cradle goes on
    # the servo outside the tower: the two drop into it together (servo into its cage, the nub into its slot, the land through the 687's lip)
    cr = cr - ycyl(C['hub_hole'], QX, QZ, HORN_Y - 1.9, HORN_Y + 0.1)
    for hx, hz in horn_pts():
        cr = cr - ycyl(3.2 / 2, hx, hz, C['hub_y'][0] - 0.1, HORN_Y + 0.1)   # snug Ø3.2: 1.1 mm to the output's recess
        cr = cr - ycyl(C['horn_cb'][0] / 2, hx, hz, C['hub_y'][0] - 0.1, C['horn_cb'][1])
    # the pivot screw's pilot (Ø2.9) from the land in; the camera's two M3 (clearance through the plate, along the view)
    cr = cr - ycyl(M3_PILOT / 2, QX, QZ, C['land_y'][0] - 0.1, C['land_y'][0] + 10.3)
    view = D.cam_R(T_REF, 0)[:, 0]
    hw = []
    for yc in (-22.5, 22.5):
        p = to_r((-12.5, yc, 0.0))
        cr = cr - b.Solid.make_cylinder(M3_CLR / 2, 6.0, b.Plane(origin=tuple(p - view * 5.0), z_dir=tuple(view)))
        hw.append(H.pan(tuple(p - view * 4.0), tuple(view), 8.0, 'bolt_d435_camera'))
    # the plug's clearance: the plate's -y end stands 0.6 back from the camera's back face over the plug's height
    Q_ = D.PLUG
    cr = cr - xz(cpoly(-12.5 - C['plug_clr'], -12.4, z0 - 1.0, z1 + 1.0), -hw_ - 1.0, -44.0)
    return cr.clean(), hw


def horn_screws(t):
    """the horn's four M3 x 10 at tilt t (heads in the hub's counterbores)"""
    return [H.pan((hx, C['horn_cb'][1], hz), (0, 1, 0), C['horn_l'], 'bolt_tilt_horn') for hx, hz in horn_pts(t)]


def pivot(t):
    """the -y pivot at tilt t: the 687 (static), the sleeve and its M3 x 12 (turning with the cradle: round, so only their place matters)"""
    y0, y1 = BRG['y']
    brg = ycyl(BRG['od'] / 2, QX, QZ, y0, y1) - ycyl(BRG['id'] / 2, QX, QZ, y0 - 0.1, y1 + 0.1)
    S = SLEEVE
    yf = y0 - S['flange_t']
    sl = ycyl(S['flange_r'], QX, QZ, yf, y0) + ycyl(S['barrel_r'], QX, QZ, y0 - 0.01, y0 + S['barrel_l'])   # (fused inside the flange)
    sl = sl - ycyl(S['bore_r'], QX, QZ, yf - 0.1, y0 + S['barrel_l'] + 0.1)
    hw = [H.pan((QX, yf, QZ), (0, 1, 0), S['screw_l'], 'bolt_tilt_pivot')]
    return brg, sl.clean(), hw


# ---- the camera, its plug and lead -----------------------------------------------------------------------------------------------------------
LEAD_Y = 78.0                                                          # the D435's lead leaves the plug's leg at y -78, then runs back at v18's
D435_RUN = [(152.0, -78.0), (148.0, -72.5), (AT.LEAD_END_X, -72.5)]    # -72.5 (the tray carrier's board stands at y < -80.7 there)
D435_RUN_Z = float(to_r((-12.5 + D.PLUG['from_back'], -45.0 - D.PLUG['l'], 0.0))[2])


def d435_items(t):
    """camera, plug (+ the lead's first leg, turning with it) and the rest of the lead (fixed), at tilt t"""
    cam = turn(D.d435_real(cam_loc()), t)
    Q_ = D.PLUG
    xc = -12.5 + Q_['from_back']
    plug = cam_box(xc - Q_['deep'] / 2, xc + Q_['deep'] / 2, -45.0 - Q_['l'], -45.0, -Q_['across'] / 2, Q_['across'] / 2)
    a30 = to_r((xc, -45.0 - Q_['l'], 0.0))
    rl = Q_['lead_d'] / 2
    a1_30 = a30 + (0, -(LEAD_Y - rl - 1.0 + a30[1]), 0)                  # the leg along -y to 3.25 short of the run's line
    leg = seg_chain([a30, a1_30], rl)
    moving = turn(plug + leg, t)
    a1 = np.array([*turn_pt((a1_30[0], a1_30[2]), t - T_REF)])
    a1 = np.array([a1[0], a1_30[1], a1[1]])
    z = D435_RUN_Z
    fixed = [a1, (a30[0] - rl - 1.0, -LEAD_Y, z)] + [(x, y, z) for x, y in D435_RUN]
    return dict(d435=cam, plug_d435=moving, lead_d435=seg_chain(fixed, rl))


# ---- the tower: the seat (riser_arm_top) and the body (riser_arm) ----------------------------------------------------------------------------
ENV_CLR = 1.15                                                         # the pockets over what moves: 1 mm + the facets' and the steps' error
PLUG_CLR = 3.5                                                         # round the D435's USB-C plug and its lead's first leg (Fernando: "need a
                                                                       # lot of clearance")
ROUND = dict(concave=3.0, convex=0.8, profile=2.0)                    # Dec 15 r2 (Fernando: "more organic ... generous fillets"): plans and
                                                                       # profiles closed (concave fillets at every join) and opened (convex edges;
                                                                       # under half the cage's 2.5 walls: an opening erases what it is twice of)
ROUND_R = 1.5                                                          # Dec 15 r3: real fillets on each group's edges (before its cuts)


def smooth(g, concave=ROUND['concave'], convex=ROUND['convex']):
    """a plan or profile with its inside corners filleted (closing) and its outside corners rounded (opening)"""
    if concave:
        g = g.buffer(concave, 32).buffer(-concave, 32)
    if convex:
        g = g.buffer(-convex, 32).buffer(convex, 32)
    return g


def bands():
    """(polygon at 30 deg, y0, y1, clearance) of everything that turns with the cradle, for the tower's pockets"""
    (x0, x1), (z0, z1) = C['plate'], C['plate_z']
    Q_ = D.PLUG
    xc = -12.5 + Q_['from_back']
    out = [(cpoly(-12.5, 12.5, -12.5, 12.5), -46.0, 46.0, ENV_CLR),       # the camera's 25 x 90 x 25 box
           (cpoly(x0, x1, z0, z1), -46.4, 46.4, ENV_CLR),                 # the back plate
           (cpoly(xc - Q_['deep'] / 2, xc + Q_['deep'] / 2, -Q_['across'] / 2, Q_['across'] / 2).union(
               Point(*cpt(xc, 0.0)).buffer(Q_["lead_d"] / 2)), -82.0, -44.0, PLUG_CLR)]   # the plug and the lead's first leg
    for sgn in (1, -1):                                                # the camera's two M3 heads on the back plate
        out.append((cpoly(-19.2, x0, -3.5, 3.5), sgn * 18.0, sgn * 27.0, ENV_CLR))
    out.append((hub_poly(), C['hub_y'][0] - 1.0, Y_TOP + 0.01, ENV_CLR))          # the hub and its boss: through the wall and the seat's edge
    out.append((arm_poly(), C['arm_y'][0] - 1.0, WALL_IN, ENV_CLR))              # the lug: out to the wall's inner face at the slot
    out.append((larm_poly(), BRG['lip_y'][1], C['larm_y'][1] + 1.0, ENV_CLR))     # the -y arm: to the 687's lip (y -50.0: 1.2 off)
    return out


def band_env(poly, clr):
    """the smooth pocket over a band: the convex hull of its sweep from 20 to 30 deg, grown by the clearance (round edges); where it comes
    within 3 mm of floor 2 it goes down through (no skin left over the floor)"""
    env = union_all([turn_poly(poly, t - T_REF) for t in np.linspace(20, 30, 11)]).convex_hull.buffer(clr, 32)
    low = env.intersection(sbox(-1e3, -1e3, 1e3, Z_FLOOR + 3.0))
    if not low.is_empty:
        x0, _, x1, _ = low.bounds
        env = union_all([env, sbox(x0, Z_FLOOR - 1.0, x1, Z_FLOOR + 3.0)]).convex_hull
    return env


def moving_cuts():
    if 'cuts' not in _CACHE:
        _CACHE['cuts'] = [xz(band_env(poly, clr), y0, y1) for poly, y0, y1, clr in bands()]
    return _CACHE['cuts']


# the cage round the servo (inner faces 0.2 off the case; walls 2.5); its lip stands behind the horn (x < QX - 12.5): the horn passes down the
# open front of it when the servo drops in
SERVO_BACK_Y = float(servo_pt(0, 0, BACK_Z)[1])                       # 90.9: the case's back, the wheel off
CAGE = dict(clr=0.2, wall=2.5, lip_y=(Y_TOP, CASE_FACE_Y), outer_y=(SERVO_BACK_Y + 0.2, 94.6), lip_x1=QX - 12.5,
            plug_win=dict(x=(QX - SHAFT_X - 3.0 - 0.75, QX - SHAFT_X + 1.8 + 0.75), z=(QZ - 9.4, QZ + 9.4)), m2_clr=2.4, m2_l=6.0)
                                                                       # Dec 15 r3 (Fernando: "bring that wall in to hug the servo"): the outer wall
                                                                       # 0.2 off the case's back (was 0.2 off the wheel), 3.5 thick (its outer face,
                                                                       # the feet and the screws' ways kept); a pocket for the back's pad runs into
                                                                       # the plug's window; M2 x 6 (2.3 mm into the case; its holes' depth VERIFY:
                                                                       # the model has none)
FOOT = dict(t=5.0, r=5.5, screw_l=12.0)                                # feet on floor 2: 5 thick, M3 x 12 (7 mm into the floor's Ø2.9 grid pilots)
FEET = dict(cage=((140.0, 110.0),), post=((170.0, 110.0), (170.0, -110.0), (170.0, -100.0)), rib=((150.0, -60.0),))
                                                                       # (130, 110) dropped Dec 15 r3: its pad stood over the cage's lower rear
                                                                       # M2 (the head and the driver's way)
                                                                       # floor 2's existing grid pilots (validation/upper/floor_grid.json), each a
                                                                       # driver reaches straight down (behind the boards' plates, outside the
                                                                       # cage, the beam and the leads), every pad inside floor 2's edge (r 218)
WALL_X1 = 175.0                                                        # the side walls' front ends
R_EDGE = 216.0                                                         # Fernando: the mounts stay inside floor 2's edge (r 218; 2 mm margin)
COLS = dict(base=((125.8, 31.8), (125.8, -31.8)), base_r=4.5,          # under the SO-101's rear screws (through the seat, 7.9 mm into these)
            rear=((110.0, 60.0), (110.0, -60.0)), rear_r=5.5)          # v18's rear columns (floor screws from their tops)
REAR_SCREWS = ((110.5, 30.0), (110.5, -30.0))                          # through the seat and the rear wall into floor 2 (M3 x 35, as v18)
BASE_SCREW_L = {125.8: 35.0, 195.5: 25.0}                             # rear pair through the seat into the body's columns; front pair into the seat
                                                                       # (M3 x 25, 8.9 mm of thread: the camera lowered 7 mm, its pocket in the
                                                                       # seat is under 2 mm deep)
# the stereo boards' plates (stereo_mount's pose, Dec 15 round 2: 2 mm forward, 3 mm up): the plate 6.5 behind each board, from the board's
# inner edge (|y| 58) to the post's outer face (|y| 105), 4 mm lower than the board (the nuts' recesses closed); posts at |y| 97..105; webs
# under the plates down to floor 2 (+y: |y| 58..97 on the cage's front wall; -y: |y| 85..97, outside the D435's plug and lead)
ST = dict(post_y=(96.0, 103.0), post_x=(176.0, 186.0), plate_z0=-23.0, web_y={1: (58.0, 96.0), -1: (85.0, 96.0)},
          plate_y0=-20.5, plate_z1=22.0,                               # the plate 1 mm round the nut recesses (inner edge |y| 56.5, top +22)
          m2_pilot=1.7)                                               # Fernando: undersized M2 holes (thread-forming), the nut recesses kept
RIB = dict(x=(QX - 10.0, QX + 11.0), y=(55.9, 60.0), hole_r=7.6,      # -y (|y|): the rib outside the 687 (its hole: the bearing in, the driver)
           beam_x=(QX - 6.0, 190.0), beam_yz=((Y_TOP, 209.0), (61.0, 209.0), (70.0, 216.0), (70.0, PLATE_TOP), (Y_TOP, PLATE_TOP)))
                                                                       # (its underside 1 mm over the rib's access hole)
                                                                       # the beam over the D435's plug to the right board: (|y|, z) profile, its
                                                                       # underside 45 deg (prints without support off the rib)


# Dec 16 (TILT_STEREO=separate): each board's mount its own part, on floor 2 and tied to the body. +y: the D435's plug and lead keep the
# -y side's space under the board, so the two sides differ. +y: a block on the cage's front wall (the body's; its top 45 deg down toward the
# front), the mount's flange in front of it, three M3 x 14 from the front (under the board) into the block, the cage's front wall ending at
# z 205.3 under the plate. -y: the mount's tongue on the beam (the beam's front end a 45 deg ramp under it, so the tongue prints without
# support), two M3 x 12 from above. Each: a 5 mm foot, three M3 x 12 into floor 2's grid pilots
MOUNT = dict(gap=0.5, wall_z=205.3,
             block=dict(x1=184.0, y=(58.0, 86.0), z1=199.5), flange_x1=190.5, outer_web_y=(86.3, 96.0), web_x0=178.4,
             front=((61.5, 196.0), (82.5, 196.0)), front_l=14.0, front_pilot=7.7,   # Dec 16 r2 (Fernando: "several fasteners spread around not 3
             feet={1: ((200.0, 70.0), (180.0, 110.0), (170.0, 100.0), (170.0, 120.0)),  # of them clustered together. Maybe 2-4 to join to the
                   -1: ((160.0, -90.0), (160.0, -120.0), (180.0, -110.0))},             # deck, then 2 to join to the arm mount"): the deck's
             tongue=dict(y=(57.0, 64.5), x0=156.5, top=223.0, ramp_x=171.0, x_in=181.0),   # screws at the foot's corners (+y's front one under
             tongue_screws=((160.5, 60.25), (169.5, 60.25)), tongue_l=12.0, tongue_pilot=7.5)   # the lens: in before the board), two to the body
                                                                       # each side (+y's 21 mm apart over the front tab; -y's at the tongue's
                                                                       # ends); the pilots 1.3 over the beam's sloped underside


def block_plane(x):
    """the +y block's top at x: 45 deg, down toward the front (the mount's shelf 0.5 over it prints without support)"""
    return MOUNT['block']['z1'] + (MOUNT['block']['x1'] - x)


def ramp_z(x):
    """the -y beam's top under the tongue: flat to ramp_x, then 45 deg down toward the plate"""
    return PLATE_TOP - max(0.0, x - MOUNT['tongue']['ramp_x'])


def xcyl(r, x0, x1, y, z):
    return b.Solid.make_cylinder(r, x1 - x0, b.Plane(origin=(x0, y, z), z_dir=(1, 0, 0)))


def left_block():
    """the body's block on the cage's front wall (+y), the left mount's flange bears on its front face"""
    m = MOUNT['block']
    x0 = CAGE_X1 + CAGE['wall'] - 0.5
    return xz(Polygon([(x0, Z_FLOOR), (m['x1'], Z_FLOOR), (m['x1'], m['z1']), (x0, block_plane(x0))]), *m['y'])


def mount_part(side):
    """one board's mount (TILT_STEREO=separate): plate, post, web(s), foot, and its tie to the body (see MOUNT); its screws"""
    s, M = side, MOUNT
    pl, cut, hw = board_plate(side)
    bb, bt, fb, ft = plate_profile()
    x0p, x1p = ST['post_x']
    y0, y1 = ST['post_y']
    parts = [pl, xz(Polygon([(x0p - 1.5, Z_FLOOR), (x1p, Z_FLOOR), fb, ft, bt, bb]).convex_hull, s * y0, s * y1)]
    up = np.subtract(bt, bb) / np.linalg.norm(np.subtract(bt, bb))     # the webs run 1.5 up into the plate, 0.4 in from its faces (on its
    bb_in = tuple(np.add(bb, 1.5 * up) + (0.4, 0.0))                   # edge exactly, OCC's fillet crashed)
    fb_in = tuple(np.add(fb, 1.5 * up) - (0.4, 0.0))
    if s > 0:
        wy0, wy1 = M['outer_web_y']
        parts.append(xz(Polygon([(M['web_x0'], Z_FLOOR), (x1p, Z_FLOOR), fb_in, bb_in, (M['web_x0'], M['wall_z'] + M['gap'])]), wy0, wy1 + 0.5))
        bx1 = M['block']['x1']
        xs = bb_in[0]
        parts.append(xz(Polygon([(bx1, Z_FLOOR), (M['flange_x1'], Z_FLOOR), (M['flange_x1'], 204.0), fb_in, bb_in,
                                 (xs, block_plane(xs) + M['gap']), (bx1, block_plane(bx1) + M['gap'])]), M['block']['y'][0], wy0 + 0.5))
    else:
        w0, w1 = ST['web_y'][-1]
        parts.append(xz(Polygon([(x0p - 4.0, Z_FLOOR), (x1p, Z_FLOOR), fb_in, bb_in]).convex_hull, -w0, -(w1 + 0.5)))
        T_ = M['tongue']
        parts.append(xz(Polygon([(T_['x0'], PLATE_TOP), (T_['ramp_x'], PLATE_TOP), (T_['x_in'], ramp_z(T_['x_in'])), (T_['x_in'], T_['top']),
                                 (T_['x0'], T_['top'])]), -T_['y'][1], -T_['y'][0]))
    post_fp = sbox(x0p - 1.5, min(s * y0, s * y1), x1p, max(s * y0, s * y1))
    anchors = [((x0p - 1.5 + x1p) / 2, s * (y0 + y1) / 2)]            # each pad an arm (a buffered line) to the post or, +y, the flange
    fp = [post_fp]                                                     # (a convex hull of the pads left a spur where its edge met an arc)
    if s > 0:
        anchors.append(((M['block']['x1'] + M['flange_x1']) / 2, sum(M['block']['y']) / 2))
        fp.append(sbox(M['block']['x1'], M['block']['y'][0], M['flange_x1'], M['outer_web_y'][0] + 0.5))
    arms = [LineString([p, min(anchors, key=lambda a: math.dist(a, p))]).buffer(FOOT['r'], 32) for p in M['feet'][s]]
    foot = smooth(union_all(arms + fp), ROUND['concave'], 0.0)
    if s > 0:                                                          # off the cage (0.3), behind the block's front face
        foot = foot.difference(sbox(CAGE_X0 - CAGE['wall'] - 1.0, 0.0, M['web_x0'], CAGE['outer_y'][1] + 0.3))
        foot = foot.difference(sbox(CAGE_X1, M['block']['y'][0] - 0.3, M['block']['x1'], M['outer_web_y'][0]))
    foot = round_outer(cprism(foot, Z_FLOOR, Z_FLOOR + FOOT['t']), 1.0, skip_z=(Z_FLOOR,))   # rounded on its own (rounded with the rest,
    rim = b.Solid.make_cylinder(R_EDGE, 300.0 - Z_FLOOR + 1.0, b.Plane(origin=(0, 0, Z_FLOOR - 1.0)))   # OCC's fillet crashed)
    m = parts[0]
    for q in parts[1:]:
        m = m + q
    m = m & rim
    q = next(v for k, v in SM.cameras().items() if k.endswith('_pcb') and k[-5] == ('L' if s > 0 else 'R')).bounding_box()
    keep = [(q.min.X - 2.0, q.max.X + 2.0, q.min.Y - 2.0, q.max.Y + 2.0, q.min.Z - 2.0, q.max.Z + 2.0)]
    if s > 0:                                                          # no fillets where it meets the body: the concave ones at the block
        keep.append((M['web_x0'] - 1.5, M['block']['x1'] + 0.3, M['block']['y'][0] - 1.0, M['block']['y'][1] + 1.0, Z_FLOOR - 1.0, 208.5))
    else:                                                              # ran 3 mm^3 into it; nor on the tongue's seat on the beam
        keep.append((M['tongue']['x0'] - 1.0, M['tongue']['x_in'], -M['tongue']['y'][1] - 1.0, -M['tongue']['y'][0] + 1.0, 205.0, PLATE_TOP + 0.5))
    m = round_outer(m, ROUND_R, skip_z=(Z_FLOOR,), keep_out=keep) + (foot & rim)
    m = safe_cut(m, cut, f'the {"left" if s > 0 else "right"} mount')
    for x, y in M['feet'][s]:
        m = m - cyl(M3_CLR / 2, FOOT['t'] + 1.0, (x, y, Z_FLOOR + FOOT['t'] / 2))
        hw.append(H.pan((x, y, Z_FLOOR + FOOT['t']), (0, 0, -1), FOOT['screw_l'], 'bolt_mount_floor'))
    if s > 0:
        for y, z in M['front']:
            m = m - xcyl(M3_CLR / 2, M['block']['x1'] - 0.1, M['flange_x1'] + 0.1, y, z)
            hw.append(H.pan((M['flange_x1'], y, z), (-1, 0, 0), M['front_l'], 'bolt_mount_stereo'))
    else:
        for x, ay in M['tongue_screws']:
            m = m - cyl(M3_CLR / 2, M['tongue']['top'] - PLATE_TOP + 1.0, (x, -ay, (M['tongue']['top'] + PLATE_TOP) / 2))
            hw.append(H.pan((x, -ay, M['tongue']['top']), (0, 0, -1), M['tongue_l'], 'bolt_mount_stereo'))
    for e in moving_cuts():
        m = m - e
    return m.solids()[0] if len(m.solids()) == 1 else m, hw


def mounts():
    """{'mount_stereo_L': solid, 'mount_stereo_R': solid}, their screws (cached)"""
    if 'mounts' not in _CACHE:
        out, hw = {}, []
        for s, tag in ((1, 'L'), (-1, 'R')):
            m, h = mount_part(s)
            out[f'mount_stereo_{tag}'] = m
            hw += h
        _CACHE['mounts'] = (out, hw)
    return _CACHE['mounts']


NUT_BACK = 8.0                                                       # (4-6 left a 0.5 mm sliver face at the cage top OCC cannot mesh)


def board_plate(side):
    """one stereo board's plate (robot frame), its cutters apart (cut after the edges are rounded): the board's pocket, the plug's window,
    four M2 pilots (Ø1.7, thread-forming) and the nut recesses behind them (a nut for more torque if a screw strips); its M2 x 8"""
    CAM, HB = SM.CAM, SM.HB
    xb, t = CAM['back'], HB['plate_t']
    y_out = ST['post_y'][1] - SM.PUPIL[1]
    pl = SM.cbox(xb - t, xb, ST['plate_y0'], y_out, ST['plate_z0'], ST['plate_z1'])
    pk, pd = HB['pocket']
    cut = SM.cbox(xb - pd, xb + 0.1, -pk / 2, pk / 2, -pk / 2, pk / 2)
    w = HB['window']
    cut = cut + SM.cbox(xb - t - 0.1, xb + 0.1, *w['y'], *w['z'])
    r_nut = HB['nut_af'] / math.sqrt(3)
    hw = []
    for sy in (-1, 1):                                                 # the left board's lower pair sits on the cage's front top corner
        for sz in (-1, 1):                                             # (x 178, z 214): their recess and pilot run 8 mm on behind the
            y, z = sy * CAM['holes'], sz * CAM['holes']                # plate, through it (a nut still goes in, the screw's tip has room);
            back = NUT_BACK if side > 0 and sz < 0 and not SEP else 0.1  # the rest stop at the plate's back (8 there grazed the right post;
                                                                       # separate mounts stand 0.5 off the cage)
            cut = cut + b.Solid.make_cylinder(ST['m2_pilot'] / 2, t + back + 0.1, b.Plane(origin=(xb - t - back, y, z), z_dir=(1, 0, 0)))
            cut = cut + b.extrude(b.Plane(origin=(xb - t - back, y, z), z_dir=(1, 0, 0)) * b.RegularPolygon(r_nut, 6), amount=HB['nut_depth'] + back)
            hw.append(H.pan(tuple(SM.to_robot((xb + CAM['pcb'], y, z), 1)), tuple(SM.R_cam() @ np.array([-1.0, 0, 0])), HB['m2_l'],
                            'bolt_stereo_board', size=2.0))
    pl, cut = pl.moved(SM.loc(1)), cut.moved(SM.loc(1))
    if side < 0:
        pl, cut = pl.mirror(b.Plane.XZ), cut.mirror(b.Plane.XZ)
        hw = [dict(r, p=(r['p'][0], -r['p'][1], r['p'][2]), d=(r['d'][0], -r['d'][1], r['d'][2])) for r in hw]
    return pl, cut, hw


def safe_cut(s, cutters, what):
    """s minus each of cutters' solids, checked: OCC can return an invalid or empty shape where a cutter meets a fillet almost tangentially
    (Dec 15: the left board's nut recess at the cage's top corner dropped the whole left group, cage top, plate, post and web, unseen by
    the clash checks); such a cutter is retried nudged 0.05 mm, and a cut that still fails stops the build"""
    s = s.solids()[0] if len(s.solids()) == 1 else s
    n = len(s.solids())
    for c in cutters.solids():
        for d in ((0, 0, 0), (0.05, 0, 0), (0, 0.05, 0), (0, 0, 0.05), (-0.05, 0, 0), (0, -0.05, 0), (0, 0, -0.05)):
            r = s - c.moved(b.Location(d))
            if r.solids() and r.is_valid and len(r.solids()) == n and r.volume < s.volume + 1e-6:
                s = r.solids()[0] if n == 1 else r
                break
        else:
            raise RuntimeError(f'{what}: a cutter at {c.bounding_box().center()} fails to cut')
    return s


def behind_plate(side, into=1.0):
    """the half-space behind a board's plate (its back face, `into` mm into it), robot frame"""
    CAM, HB = SM.CAM, SM.HB
    x1 = CAM['back'] - HB['plate_t'] + into
    hs = SM.cbox(x1 - 400.0, x1, -400.0, 400.0, -400.0, 400.0).moved(SM.loc(1))
    return hs.mirror(b.Plane.XZ) if side < 0 else hs


def plate_profile():
    """the plate's (x, z) outline at its post (the left camera's frame: y does not change it)"""
    CAM, HB = SM.CAM, SM.HB
    xb, t, h = CAM['back'], HB['plate_t'], CAM['board'] / 2
    pts = [SM.to_robot((x, 0, z), 1)[[0, 2]] for x in (xb - t, xb) for z in (ST['plate_z0'], ST['plate_z1'])]
    return [tuple(map(float, p)) for p in pts]                         # back-bottom, back-top, front-bottom, front-top


CAGE_X0, CAGE_X1 = CASE['x'][0] - CAGE['clr'], CASE['x'][1] + CAGE['clr']
CAGE_Z1 = CASE['z'][1] + 2.0                                           # 2 mm over the case (and the M2 holes' rims)


def stereo_supports(side):
    """the post (floor to the plate's top, |y| post_y) and the web (floor to the plate's bottom) of one board, robot frame: hull profiles
    flush with the plate's faces (rounded together with it afterwards, not before: Fernando, Dec 15, the profiles' own rounds stepped in
    under the plate's corners), the web flaring to a wide foot on floor 2"""
    bb, bt, fb, ft = plate_profile()
    x0p, x1p = ST['post_x']
    post = Polygon([(x0p - 1.5, Z_FLOOR), (x1p, Z_FLOOR), fb, ft, bt, bb]).convex_hull   # (its foot 1.25 off the (170, -100) screw's head)
    xw0 = CAGE_X1 + 0.5 if side > 0 else x0p - 4.0                      # +y: on the cage's front wall
    web = Polygon([(xw0, Z_FLOOR), (x1p, Z_FLOOR), fb, bb]).convex_hull
    y0, y1 = ST['post_y']
    w0, w1 = ST['web_y'][side]
    return xz(post, side * y0, side * y1) + xz(web, side * w0, side * (w1 + 0.5))


def cage_plan():
    """the cage's walls in plan: rear, front, outer and the lip behind the horn"""
    w = CAGE['wall']
    y_in, y_out = CAGE['lip_y'][0] - 0.5, CAGE['outer_y'][1]           # 0.5 into the side wall: one solid
    return union_all([sbox(CAGE_X0 - w, y_in, CAGE_X0, y_out), sbox(CAGE_X1, y_in, CAGE_X1 + w, y_out),
                      sbox(CAGE_X0 - w, CAGE['outer_y'][0], CAGE_X1 + w, y_out), sbox(CAGE_X0 - 0.01, CAGE['lip_y'][0], CAGE['lip_x1'],
                                                                                      CAGE['lip_y'][1])])


SERVO_SPACE = (CAGE_X0, CAGE['lip_y'][1], CAGE_X1, CAGE['outer_y'][0])  # the servo's own space in plan (0.2 off the case; stays square)


def cage_cuts():
    """the cage's plug window and the four M2 holes in its outer wall (no floor: the servo stands 1.5 over floor 2, held by the lip and the
    M2s)"""
    y_out = CAGE['outer_y'][1]
    pw = CAGE['plug_win']
    c = box(*pw['x'], CAGE['outer_y'][0] - 0.1, y_out + 0.1, *pw['z'])
    P_ = BACK_PAD                                                      # the back pad's pocket (0.2 round it), open into the window
    c = c + box(QX - SHAFT_X + P_['X'][0] - 0.2, pw['x'][0] + 0.5, CAGE['outer_y'][0] - 0.1, float(servo_pt(0, 0, P_['z'])[1]) + 0.2,
                QZ + P_['Y'][0] - 0.2, QZ + P_['Y'][1] + 0.2)
    for X, Y in BACK_HOLES:
        p = servo_pt(X, Y, 0.0)
        c = c + ycyl(CAGE['m2_clr'] / 2, p[0], p[2], CAGE['outer_y'][0] - 0.1, y_out + 0.1)
    return c


def cage_screws():
    y = CAGE['outer_y'][1]
    return [H.pan((servo_pt(X, Y, 0)[0], y, servo_pt(X, Y, 0)[2]), (0, -1, 0), CAGE['m2_l'], 'bolt_servo_cage', size=2.0) for X, Y in BACK_HOLES]


def feet_plan():
    """the feet's pads on floor 2: a round pad at each screw, joined to the wall it belongs to"""
    pads = []
    for x, y in FEET['cage']:                                          # (its arm leans forward, off the lower rear M2's head)
        pads.append(LineString([(x, y), (x + 3.0, CAGE['outer_y'][1] - 1.0)]).buffer(FOOT['r'], 32))
    for x, y in ([] if SEP else FEET['post']):                         # (separate mounts: their own feet)
        s = math.copysign(1.0, y)
        pads.append(LineString([(x, y), (ST['post_x'][0], s * (ST['post_y'][0] + 2.0))]).buffer(FOOT['r'], 32))
    x, y = FEET['rib'][0]
    pads.append(LineString([(x, y), (RIB['x'][0] + 3.0, -RIB['y'][0] - 2.0)]).buffer(FOOT['r'], 32))
    return union_all(pads)


def wall_plan():
    """the walls under the seat in plan: side walls (to |y| 56.2, the cage's lip), rear wall, the SO-101's rear columns tied to the rear
    wall, v18's rear columns, the cage's walls (the joins filleted)"""
    T = AT.TOWER
    x0 = T['x'][0]
    g = [sbox(x0, T['wall'][0], CAGE_X1 + CAGE['wall'], Y_TOP), sbox(x0, -Y_TOP, WALL_X1, -T['wall'][0]), sbox(x0, -T['half_w'], T['rear'][1], T['half_w'])]
    for x, y in COLS['base']:
        g += [Point(x, y).buffer(COLS['base_r'], 32), sbox(T['rear'][1] - 0.5, y - COLS['base_r'], x, y + COLS['base_r'])]
    for x, y in COLS['rear']:
        g += [Point(x, y).buffer(COLS['rear_r'], 32), sbox(x - COLS['rear_r'], min(y, math.copysign(T['wall'][1] - 0.5, y)),
                                                           x + COLS['rear_r'], max(y, math.copysign(T['wall'][1] - 0.5, y)))]
    g.append(cage_plan())
    out = smooth(union_all(g)).difference(sbox(*SERVO_SPACE))          # one plan for the walls and the cage (no seam between two rounds)
    return out.difference(sbox(CAGE['lip_x1'], Y_TOP, CAGE_X1, CAGE['lip_y'][1]))   # the horn's side stays open (the closing filled it)


def build_body():
    """the tower's body (printed bottom-down) and its fasteners"""
    T = AT.TOWER
    zt = UNDER
    hw = []
    # Dec 15 r3 (Fernando: the rounds as hatched strips, "placed on lines that dont need them"; "corners and sharp edges could be rounded a
    # bit"): every outline extruded with true curves; each group below rounded by real fillets (OCC's) before its holes and pockets are cut,
    # except on the print bed (z 186.5) and the seat's joint (z 205)
    plan = wall_plan()
    rim = b.Solid.make_cylinder(R_EDGE, 300.0 - Z_FLOOR + 1.0, b.Plane(origin=(0, 0, Z_FLOOR - 1.0)))   # inside floor 2's edge (r 218)
    keep = [(SERVO_SPACE[0] - 0.01, SERVO_SPACE[2] + 0.01, SERVO_SPACE[1] - 0.01, SERVO_SPACE[3] + 0.01, Z_FLOOR - 1.0, 300.0)]
    phw = []
    # +y: the cage above the walls' top, the left board's plate, post and web
    cage_up = cprism(plan.intersection(sbox(CAGE_X0 - CAGE['wall'] - 0.01, Y_TOP, CAGE_X1 + CAGE['wall'] + 0.01, 300.0)), zt, CAGE_Z1)
    pcb = {k[-5]: s.bounding_box() for k, s in SM.cameras().items() if k.endswith('_pcb')}   # the boards' seats stay square (a fillet in the
    seat = {t: (q.min.X - 2.0, q.max.X + 2.0, q.min.Y - 2.0, q.max.Y + 2.0, q.min.Z - 2.0, q.max.Z + 2.0) for t, q in pcb.items()}   # corner by the post
    if SEP:                                                            # ran into the board)
        g_l = round_outer(cage_up, ROUND_R, skip_z=(Z_FLOOR, zt), keep_out=keep)
    else:
        pl, cut_l, h = board_plate(1)
        phw += h
        g_l = round_outer(cage_up + ((pl + stereo_supports(1)) & rim), ROUND_R, skip_z=(Z_FLOOR, zt), keep_out=keep + [seat['L']])
        g_l = safe_cut(g_l, cut_l, 'the left board')
    # -y: the rib outside the 687 (its hole: the bearing in, the driver to the pivot screw), the beam over the plug into the right board's plate
    # (ending 1 mm into its back: it ran into the board, Fernando Dec 15), the plate, post and web
    rib = smooth(union_all([sbox(RIB['x'][0], -RIB['y'][1], RIB['x'][1], -RIB['y'][0]), sbox(RIB['x'][0], -Y_TOP - 0.5, RIB['x'][1], -T['wall'][0])]),
                 ROUND['concave'], 0.0)
    bx0, bx1 = RIB['beam_x']
    beam = b.extrude(b.Plane.YZ * b.Polygon(*[(-y, z) for y, z in RIB['beam_yz']], align=None), amount=bx1 + 20.0 - bx0)
    beam = beam.moved(b.Location((bx0 - beam.bounding_box().min.X, 0, 0)))   # (the face's normal decides the extrusion's sense: placed by its box)
    if SEP:                                                            # the beam 0.5 off the mount's plate, its front end a 45 deg ramp under
        beam = beam & behind_plate(-1, into=-MOUNT['gap'])             # the mount's tongue
        xr = MOUNT['tongue']['ramp_x']
        g_r = cprism(rib, Z_FLOOR, PLATE_TOP) + beam
        g_r = g_r - xz(Polygon([(xr, PLATE_TOP), (xr + 60.0, PLATE_TOP - 60.0), (xr + 60.0, 300.0), (xr, 300.0)]), -80.0, -50.0)
        g_r = round_outer(g_r, ROUND_R, skip_z=(Z_FLOOR,))
    else:
        pr, cut_r, h = board_plate(-1)
        phw += h
        beam = beam & behind_plate(-1)
        g_r = round_outer(cprism(rib, Z_FLOOR, PLATE_TOP) + beam + ((pr + stereo_supports(-1)) & rim), ROUND_R, skip_z=(Z_FLOOR,), keep_out=[seat['R']])
        g_r = safe_cut(g_r, cut_r, 'the right board')
    feet = smooth(feet_plan(), 4.0, 0.0).difference(sbox(*SERVO_SPACE))   # not under the servo, nor in a cage M2's driver way
    for X, Y in BACK_HOLES:
        p = servo_pt(X, Y, 0.0)
        if p[2] - 2.6 < Z_FLOOR + FOOT['t']:
            feet = feet.difference(sbox(p[0] - 2.6, CAGE['outer_y'][1], p[0] + 2.6, CAGE['outer_y'][1] + 40.0))
    feet = round_outer(cprism(feet, Z_FLOOR, Z_FLOOR + FOOT['t']), 1.0, skip_z=(Z_FLOOR,))
    body = cprism(plan, Z_FLOOR, zt) + g_l + g_r + feet
    if SEP:                                                            # the left mount's block; the cage's front wall ends under the plate
        body = body + left_block()
        body = body - box(CAGE_X1, CAGE_X1 + CAGE['wall'] + 3.0, Y_TOP - 0.01, CAGE['outer_y'][1] + 2.0, MOUNT['wall_z'], 300.0)
    body = body - cage_cuts()                                          # the plug's window and the M2 holes: the whole cage (its walls are in the
                                                                       # plan under z 205 and in cage_up over it)
    for X, Y in BACK_HOLES:                                            # a straight way out from each M2's head: Ø7.5 over the head (3.8, a
        p = servo_pt(X, Y, 0.0)                                        # socket), Ø5 for the driver past it (the feet's plan keeps clear of both)
        y1 = CAGE['outer_y'][1]
        body = body - ycyl(3.75, p[0], p[2], y1 - 0.01, y1 + 3.5) - ycyl(2.5, p[0], p[2], y1 + 3.4, y1 + 40.0)
    body = body - box(80.0, 230.0, -Y_TOP + 0.02, Y_TOP - 0.02, zt, 300.0)   # the seat's place (0.02 off the cage top's inner face: one
                                                                       # plane shared with it gave OCC a null shape)
    # the 687's housing (r 9.6 round the axis, from the floor; above z 205 into a pocket in the seat)
    y0, y1 = BRG['y']
    yi = BRG['lip_y'][1]
    hr = BRG['house_r']
    house = smooth(union_all([Point(QX, QZ).buffer(hr, 64), sbox(QX - hr, Z_FLOOR, QX + hr, QZ)]), 0, 1.5)
    body = body + xz(house, y0, yi)
    # cuts: what moves, the stop slot, the 687's seat and its U lip, the rib's hole
    for e in moving_cuts():
        body = body - e
    body = body - xz(window_poly(), WALL_IN - 0.1, Y_TOP + 0.01)
    body = body - ycyl(BRG['pocket_r'], QX, QZ, y0 - 0.1, y1)
    lip = union_all([Point(QX, QZ).buffer(BRG['lip_r'], 64), sbox(QX - BRG['lip_r'], QZ, QX + BRG['lip_r'], QZ + 30.0)])
    body = body - xz(lip, y1 - 0.1, yi + 0.1)
    body = body - ycyl(RIB['hole_r'], QX, QZ, -RIB['y'][1] - 0.1, y0 + 0.01)
    # the fin screws' driver holes (v18, Dec 12); the SO-101's rear pair's pilots in the columns; the floor screws
    for x, y in AT.fin_access_pts():
        body = body - cyl(AT.FIN_ACCESS_D / 2, PLATE_TOP - Z_FLOOR + 2.0, (x, y, (PLATE_TOP + Z_FLOOR) / 2))
    for x, y in COLS['base']:
        body = body - cyl(M3_PILOT / 2, 10.0, (x, y, zt - 5.0 + 0.05))
    for x, y in REAR_SCREWS:                                           # through the wall (the seat's counterbore holds the head)
        body = body - cyl(M3_CLR / 2, zt - Z_FLOOR + 1.0, (x, y, (zt + Z_FLOOR) / 2))
    cb_d, cb_h = T['cb']
    for x, y in COLS['rear']:                                          # from the column's top, counterbored
        body = body - cyl(M3_CLR / 2, zt - Z_FLOOR + 1.0, (x, y, (zt + Z_FLOOR) / 2))
        body = body - cyl(cb_d / 2, cb_h + 0.5, (x, y, zt - cb_h + (cb_h + 0.5) / 2))
        hw.append(H.pan((x, y, zt - cb_h), (0, 0, -1), 25.0, 'bolt_riser_floor'))
    for x, y in [p for k in (('cage', 'rib') if SEP else ('cage', 'post', 'rib')) for p in FEET[k]]:
        body = body - cyl(M3_CLR / 2, FOOT['t'] + 1.0, (x, y, Z_FLOOR + FOOT['t'] / 2))
        hw.append(H.pan((x, y, Z_FLOOR + FOOT['t']), (0, 0, -1), FOOT['screw_l'], 'bolt_body_floor'))
    if SEP:                                                            # the mounts' screws' pilots: +y into the block (7.7 of thread, 0.9 short
        bx1 = MOUNT['block']['x1']                                     # of the cage's inside), -y down into the beam
        for y, z in MOUNT['front']:
            body = body - xcyl(M3_PILOT / 2, bx1 - MOUNT['front_pilot'], bx1 + 0.01, y, z)
        for x, ay in MOUNT['tongue_screws']:
            z1 = ramp_z(x)
            body = body - cyl(M3_PILOT / 2, MOUNT['tongue_pilot'] + 0.01, (x, -ay, z1 - MOUNT['tongue_pilot'] / 2 + 0.005))
    for X, Y in BACK_HOLES:                                            # every cage M2 in wall (the upper pair's wall went missing once, Dec 15)
        p = servo_pt(X, Y, 0.0)
        ring = ycyl(2.6, p[0], p[2], CAGE['outer_y'][0] + 0.2, CAGE['outer_y'][1] - 0.2)
        got = body & ring
        if got is None or not got.solids() or got.volume < 0.8 * (ring.volume - math.pi * 1.2 ** 2 * 3.1):
            raise RuntimeError(f'the cage wall round the M2 at model ({X}, {Y}) is missing')
    return body.clean(), hw + phw


def build_top():
    """the SO-101's seat: v18's plate (its plan, slots, the front pair's pilots, the fin holes), the rear pair and the rear floor screws
    through it, pockets over what moves"""
    T = AT.TOWER
    top = cprism(AT.plan_rounded(sbox(T['x'][0], -T['half_w'], T['x'][1], T['half_w']), T['r_plan']), UNDER, PLATE_TOP)
    top = round_outer(top, 1.0, skip_z=(PLATE_TOP,))                   # its underside's edge (the top prints on the bed)
    pocket, tab = seat_stop()                                          # the 30 deg stop over the nub's slot
    top = top - xz(pocket, WALL_IN - 0.1, WALL_OUT + 0.2)
    if tab is not None:
        top = top + xz(tab, WALL_IN + 0.1, WALL_OUT - 0.1)
    for e in moving_cuts():
        top = top - e
    for poly, y0, y1, clr in bands()[:3]:                              # over the camera, its back plate and the plug (lowered 7 mm: under 3 mm
        env = band_env(poly, clr).intersection(sbox(0.0, UNDER - 1.0, 400.0, 400.0))   # into the seat): flat-roofed pockets out of the front
        if not env.is_empty:                                           # (no wedges where a curved roof meets the underside)
            x0c, _, _, z1c = env.bounds
            top = top - box(x0c, 240.0, y0 - clr, y1 + clr, UNDER - 1.0, z1c)
    hr = BRG['house_r'] + 0.3                                          # the 687's housing
    top = top - ycyl(hr, QX, QZ, BRG['y'][0] - 0.5, BRG['lip_y'][1] + 0.3)   # (the axis is under the seat: the round top is all it meets)
    top = top - cprism(AT.base_slots(), BASE_Z, PLATE_TOP + 1.0)
    import pod_lean as PL                                              # Dec 15 r3 (Fernando: "add fillets here"): the outer pair's holes ran out
    rf = AT.FIN_ACCESS_D / 2                                           # of the seat's sides by its round front corners (a knife-thin horn left):
    slots = []                                                         # each now an open slot out of the front, its upright edges rounded
    for x, y in AT.fin_access_pts():
        g = Point(x, y).buffer(rf, 64)
        if abs(y) + rf > T['half_w']:
            g = union_all([g, Point(x + 12.0, y).buffer(rf, 64)]).convex_hull
            slots.append(g)
        top = top - cprism(g, UNDER - 1.0, PLATE_TOP + 1.0)

    def slot_edge(e):
        bb = e.bounding_box()
        if bb.max.Z - bb.min.Z < 5.0 or bb.max.X - bb.min.X > 0.01 or bb.max.Y - bb.min.Y > 0.01:
            return False                                               # upright straight edges only
        m = Point(e.position_at(0.5).X, e.position_at(0.5).Y)
        return any(g.exterior.distance(m) < 0.1 for g in slots)
    top, _ = PL.round_edges_each(top, [e for e in top.edges() if slot_edge(e)], 1.5)
    hw = []
    for x, y in AT.BASE_HOLES:
        r = M3_PILOT / 2 if x > 150 else M3_CLR / 2
        top = top - cyl(r, BASE_Z - UNDER + 2.0, (x, y, (BASE_Z + UNDER) / 2))
        hw.append(H.pan((x, y, AT.BASE_HEAD_Z), (0, 0, -1), BASE_SCREW_L[x], 'bolt_so101_base'))
    cb_d, cb_h = T['cb']
    zh = BASE_Z - cb_h
    for x, y in REAR_SCREWS:
        top = top - cyl(M3_CLR / 2, PLATE_TOP - UNDER + 2.0, (x, y, (PLATE_TOP + UNDER) / 2))
        top = top - cyl(cb_d / 2, PLATE_TOP - zh + 0.5, (x, y, zh + (PLATE_TOP - zh + 0.5) / 2))
        hw.append(H.pan((x, y, zh), (0, 0, -1), T['screw_l'], 'bolt_riser_floor'))
    return top.clean(), hw


# ---- the blank (no servo) --------------------------------------------------------------------------------------------------------------------
BLANK = dict(pilot_l=9.0, m2_pilot=1.6, m2_l=6.0)


def blank_pts(t):
    """the two hub holes the blank's screws use at tilt t: one diagonal pair at 30, the other at 20 (their pilots 80 deg apart)"""
    pts = horn_pts(t)
    return pts[:2] if t > 25 else pts[2:]


def blank():
    """the servo's stand-in: the case's block, a boss through the lip's opening to the hub (r 11, as the horn), pilots for both tilts"""
    (x0, x1), (y0, y1), (z0, z1) = CASE['x'], CASE['y'], CASE['z']
    bl = box(x0, x1, y0, y1, z0, z1) + ycyl(C['boss_r'], QX, QZ, HORN_Y, y0 + 0.01)
    for t in TILTS:
        for x, z in blank_pts(t):
            bl = bl - ycyl(M3_PILOT / 2, x, z, HORN_Y - 0.1, HORN_Y + BLANK['pilot_l'])
    for X, Y in BACK_HOLES:
        p = servo_pt(X, Y, 0)
        bl = bl - ycyl(BLANK['m2_pilot'] / 2, p[0], p[2], y1 - 4.5, y1 + 0.1)
    return bl.clean()


def blank_label(bl):
    """'20/30' engraved 0.8 deep in the blank's back, 7 mm tall, in the middle (after the edges are rounded)"""
    (x0, x1), (y0, y1), (z0, z1) = CASE['x'], CASE['y'], CASE['z']
    lab = b.Plane(origin=((x0 + x1) / 2 - 6.0, y1 + 0.01, QZ), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
    return bl - b.extrude(lab * b.Text('20 / 30', 6.0, align=(b.Align.CENTER, b.Align.CENTER)), amount=0.8)   # (spaced: no hairline walls)


def blank_screws(t):
    return [H.pan((x, C['horn_cb'][1], z), (0, 1, 0), C['blank_l'], 'bolt_tilt_blank') for x, z in blank_pts(t)]


# ---- the build ---------------------------------------------------------------------------------------------------------------------------------
_CACHE = {}


def round_outer(s, r, skip_z=(), keep_out=()):
    """real fillets on a part's edges (OCC's, each edge it can), except the rims of holes, pilots and counterbores (circles under r 5: a
    concave fillet there would fill the corner a screw head sits in), edges lying in a plane z in skip_z (the print bed, a joint face) and
    edges whose middle lies in a keep_out box (x0, x1, y0, y1, z0, z1) (a bought part's square seat)"""
    import pod_lean as PL

    def ok(e):
        if e.geom_type == b.GeomType.CIRCLE and e.radius < 5.0:
            return False
        bb = e.bounding_box()
        if any(abs(bb.min.Z - z) < 1e-3 and abs(bb.max.Z - z) < 1e-3 for z in skip_z):
            return False
        m = e.position_at(0.5)
        return not any(k[0] <= m.X <= k[1] and k[2] <= m.Y <= k[3] and k[4] <= m.Z <= k[5] for k in keep_out)

    def bad_faces(x):                                                   # a fillet OCC builds but cannot mesh (a degenerate patch)
        out_ = []
        for f in x.faces():
            try:
                f.tessellate(0.05, 0.2)
            except Exception:                                          # noqa: BLE001
                out_.append(f.bounding_box())
        return out_
    es = [e for e in s.edges() if ok(e)]
    for _ in range(4):
        out, _ = PL.round_edges_each(s, es, r)
        bad = bad_faces(out)
        if not bad:
            return out
        es = [e for e in es if not any(q.min.X - 2 <= e.position_at(0.5).X <= q.max.X + 2 and q.min.Y - 2 <= e.position_at(0.5).Y <= q.max.Y + 2
                                       and q.min.Z - 2 <= e.position_at(0.5).Z <= q.max.Z + 2 for q in bad)]
    return s


def static_parts():
    if 'static' not in _CACHE:
        body, bh = build_body()
        top, th = build_top()
        cr, crh = cradle()
        _CACHE['cradle_raw'] = cr
        bl = blank()
        try:                                                           # round every edge OCC can (Fernando: "generous fillets")
            nx0, nz0, nx1, nz1 = nub_poly(T_REF).buffer(1.0).bounds    # the nub's stop faces stay sharp (they set the angle)
            cr = round_outer(cr, 1.0, keep_out=[(nx0, nx1, C['nub_y'][0] - 1.0, C['nub_y'][1] + 1.0, nz0, nz1)])
            bl = round_outer(bl, 1.5)
            bl = blank_label(bl)
        except Exception as ex:                                        # noqa: BLE001
            print('round_edges failed', repr(ex), flush=True)
        _CACHE['static'] = (body, bh, top, th, cr, crh, bl)
    return _CACHE['static']


def build(t=30.0, servo=True):
    """{printed}, {bought}, hw for the module at tilt t, with the servo or the blank. Printed parts are the robot frame's"""
    body, bh, top, th, cr, crh, bl = static_parts()
    brg, sl, ph = pivot(t)
    printed = dict(riser_arm=body, riser_arm_top=top, bracket_d435_tilt=turn(cr, t), sleeve_d435_tilt=sl)
    hw = list(bh) + list(th) + [turn_rec(r, t) for r in crh] + ph
    if SEP:
        ms, mh = mounts()
        printed.update(ms)
        hw += mh
    bought = d435_items(t)
    bought['bearing_687_tilt'] = brg
    info = dict(tilt=t, servo=servo, axis_mm=[round(QX, 2), round(QZ, 2)])
    if servo:
        sv, route = servo_items()
        bought.update(sv)
        hw += horn_screws(t) + cage_screws()
        info['servo_lead_route'] = [list(map(float, p)) for p in route]
    else:
        printed['blank_d435_tilt'] = bl
        hw += blank_screws(t) + [dict(r, name='bolt_blank_cage') for r in cage_screws()]
    return printed, bought, hw, info


def turn_rec(r, t):
    """a fastener record turned with the cradle"""
    p = np.asarray(r['p'], float)
    d = np.asarray(r['d'], float)
    pq = turn_pt((p[0], p[2]), t - T_REF)
    dq = ry((d[0], d[2]), t - T_REF)
    return dict(r, p=(float(pq[0]), float(p[1]), float(pq[1])), d=(float(dq[0]), float(d[1]), float(dq[1])))


# ---- the assembly around it ----------------------------------------------------------------------------------------------------------------
# robot_step's cache holds v18's base and upper (v19 copied it): these items are the old tower, bracket, camera and the arm at the layout's
# stow; the module replaces them (the arm comes back at the stow taught on the robot)
REPLACED = ('upper/riser_arm', 'upper/bracket_d435_riser', 'upper/cots/d435', 'upper/cots/plug_d435', 'upper/cots/arm_',
            'upper/bolt_d435_camera#', 'upper/bolt_d435_seat#', 'upper/bolt_riser_floor#', 'upper/bolt_so101_base#')
ARM_POSES = ('taught_stow', 'stow', 'high', 'predrop', 'drop')
TAUGHT_STOW_DEG = (90.2, -99.9, 80.4, 78.0, 96.4, -3.9)               # stereo_mount's (Dec 14, ~/.omni/arm_named_poses.json)
METAL, DARK, PCB = (0.75, 0.75, 0.78), (0.12, 0.12, 0.12), (0.10, 0.45, 0.20)
UPS = {'riser_arm': (0, 0, 1.0), 'riser_arm_top': (0, 0, -1.0), 'sleeve_d435_tilt': (0, 1.0, 0), 'blank_d435_tilt': (0, -1.0, 0),   # print-up
       'mount_stereo_L': (0, 0, 1.0), 'mount_stereo_R': (0, 0, 1.0)}


def cradle_up(t=T_REF):
    """the cradle prints on its back plate's front face: up is the camera's -x at its tilt"""
    return tuple(-D.cam_R(t, 0)[:, 0])


def context():
    """{key: (solid, rgb)}: the cache's base and upper minus what the module replaces"""
    import robot_step as RS
    return {k: v for k, v in RS.load_cache().items() if not k.startswith(REPLACED)}


def near_region(s, lo=(60.0, -135.0, 140.0), hi=(260.0, 135.0, 320.0)):
    bb = s.bounding_box()
    return all(tuple(bb.min)[i] <= hi[i] and tuple(bb.max)[i] >= lo[i] for i in range(3))


def arm_at(pose):
    """{name: solid} of the SO-101 at a named pose (taught_stow: the robot's)"""
    import arm_pose as SS
    import upper as U
    if pose == 'taught_stow':
        kin = SS.ArmKinematics(SS.ArmConfig())
        parts = {f'arm_{n:02d}_{prod.replace("SO-101_", "")}': (U.REF_PARTS / f'{prod}.step', T)
                 for n, (prod, T) in enumerate(SS.part_poses(kin, np.radians(TAUGHT_STOW_DEG)))}
    else:
        parts, _ = U.arm_parts_at(pose)
    return U.load_vendor(parts)


def stereo():
    """the pair's bought parts (boards, plugs, leads, trigger wire) and the boards' M2 screws (their plates are the body's)"""
    bought = dict(SM.cameras())
    bought.update(SM.leads())
    return {}, bought, []                                              # the boards' M2 x 8 are the body's (build_body)


def module_items(t, servo=True):
    """{name: (solid, rgb, kind)} of the module at tilt t; kind: printed / bought / hw; and the names that turn with the cradle"""
    from palette import colour
    printed, bought, hw, info = build(t, servo)
    out = {k: (s, colour(k), 'printed') for k, s in printed.items()}
    for k, s in bought.items():
        rgb = METAL if k in ('d435', 'bearing_687_tilt') else (0.15, 0.15, 0.17) if k == 'servo_tilt' else DARK
        out[k] = (s, rgb, 'bought')
    for n, r in enumerate(hw):
        out[f"{r['name']}#{n}"] = (H.solid(r), H.MAGENTA, 'hw')
    moving = {'bracket_d435_tilt', 'd435', 'plug_d435', 'sleeve_d435_tilt'} | {k for k in out if k.startswith(('bolt_d435_camera', 'bolt_tilt_pivot'))}
    if servo:
        moving |= {k for k in out if k.startswith('bolt_tilt_horn')}
    return out, moving, hw, info


# pairs that touch or thread by design (prefix pairs, either order)
JOINED = [('bolt_tilt_pivot', 'bracket_d435_tilt'), ('bolt_tilt_pivot', 'sleeve_d435'), ('sleeve_d435', 'bearing_687'),
          ('bearing_687', 'riser_arm'), ('bearing_687', 'bracket_d435_tilt'), ('bolt_tilt_horn', 'servo_tilt'), ('bracket_d435_tilt', 'servo_tilt'),
          ('bolt_servo_cage', 'servo_tilt'), ('bolt_servo_cage', 'riser_arm'), ('bolt_blank_cage', 'blank_d435'), ('bolt_blank_cage', 'riser_arm'),
          ('bolt_tilt_blank', 'blank_d435'), ('bolt_tilt_blank', 'bracket_d435_tilt'), ('blank_d435', 'bracket_d435_tilt'),
          ('bolt_riser_floor', 'floor2_'), ('bolt_riser_floor', 'riser_arm'), ('bolt_body_floor', 'floor2_'), ('bolt_body_floor', 'riser_arm'),
          ('bolt_so101_base', 'riser_arm'), ('bolt_so101_base', 'arm_01_Base'), ('bolt_so101_base', 'arm_00_Base'), ('bolt_d435_camera', 'd435'),
          ('riser_arm', 'riser_arm_top'), ('riser_arm', 'floor2_'), ('riser_arm_top', 'arm_01_Base'),
          ('plug_d435', 'd435'), ('plug_d435', 'lead_d435'), ('plug_servo_tilt', 'servo_tilt'), ('plug_servo_tilt', 'lead_servo_tilt'),
          ('bolt_stereo_board', 'cam_stereo'), ('bolt_stereo_board', 'riser_arm'), ('cam_stereo', 'riser_arm'),
          ('plug_stereo', 'cam_stereo'), ('plug_stereo', 'lead_stereo'), ('lead_stereo', 'trigger_stereo'), ('plug_stereo', 'trigger_stereo'),
          ('trigger_stereo', 'cam_stereo'), ('trigger_stereo', 'trigger_stereo'), ('lead_stereo_R', 'lead_d435'), ('trigger_stereo_R', 'lead_d435'),
          ('lead_servo_tilt', 'lead_stereo_L'), ('lead_servo_tilt', 'trigger_stereo_L'),
          ('bolt_mount_stereo', 'mount_stereo'), ('bolt_mount_stereo', 'riser_arm'), ('bolt_mount_floor', 'mount_stereo'),
          ('bolt_mount_floor', 'floor2_'), ('mount_stereo', 'riser_arm'), ('mount_stereo', 'floor2_'), ('bolt_stereo_board', 'mount_stereo'),
          ('cam_stereo', 'mount_stereo')]


def joined(a, c):
    a, c = a.split('/')[-1], c.split('/')[-1]
    return any((a.startswith(p) and c.startswith(q)) or (a.startswith(q) and c.startswith(p)) for p, q in JOINED)


def skip_clash(a, c):
    """a joined pair whose overlap is by design: a screw in its pilot, a plug in its socket, a lead at its plug. Every other joined pair only
    touches (a board in its pocket, the seat on the body): its overlap is still measured (Dec 15 r3: the right board ran 104 mm^3 into the
    beam, unseen, because board~riser was skipped)"""
    if not joined(a, c):
        return False
    n = (a.split('/')[-1], c.split('/')[-1])
    return any(x.startswith(('bolt_', 'plug_', 'lead_', 'trigger_')) for x in n)


def head_way(hw, parts, reach=40.0):
    """each pan head (0.05 inside its size: a head on its face is fine) and a driver's way straight out of it (Ø size + 1, `reach` mm)
    against the parts (Dec 15 r3: a foot pad stood over a cage M2's head, unseen). Screws fitted on the bench before the module goes in
    (the camera's, the horn's) show here too: read their rows as such"""
    out = []
    for r in hw:
        if r.get('kind') != 'pan':
            continue
        p, d = np.asarray(r['p'], float), np.asarray(r['d'], float)
        d = d / np.linalg.norm(d)
        hd, hh = H.PAN_HEAD[r['size']]
        head = b.Solid.make_cylinder(hd / 2 - 0.05, hh - 0.05, b.Plane(origin=tuple(p - (hh - 0.05) * d), z_dir=tuple(d)))
        way = b.Solid.make_cylinder(r['size'] / 2 + 0.5, reach, b.Plane(origin=tuple(p - (hh + reach) * d), z_dir=tuple(d)))
        for nm, s in parts.items():
            for what, x in (('head', head), ('driver', way)):
                if not bb_near(x, s, 0.0):
                    continue
                v = common(x, s)
                if v > 0.05 or v < 0:
                    out.append([r['name'], what, nm, round(v, 2), [round(float(c), 1) for c in p]])
    return out


def bb_near(a, c, gap):
    p, q = a.bounding_box(), c.bounding_box()
    return all(tuple(p.min)[i] - gap <= tuple(q.max)[i] and tuple(q.min)[i] - gap <= tuple(p.max)[i] for i in range(3))


FLOOR_TOP = 186.5


def floor_short(k2, a):
    """floor 2 is a plate whose top is z 186.5: a part above it cannot clash with it, and its gap is at least its height over the top"""
    return k2.split('/')[-1].startswith('floor2_') and a.bounding_box().min.Z >= FLOOR_TOP - 0.01


def common(a, c):
    try:
        r = a & c
        return 0.0 if r is None else float(r.volume)
    except Exception:                                                  # noqa: BLE001
        return -1.0


def gap(a, c):
    try:
        return round(float(a.distance_to(c)), 2)
    except Exception:                                                  # noqa: BLE001
        return None


def cradle_free(cr_t, t):
    """the cradle at tilt t without its joint faces: the nub (meets the stops), the boss (on the horn), the land (on the 687's inner race)"""
    if 'cradle_raw' in _CACHE:                                         # the unrounded cradle (OCC's cut of the rounded one is invalid; rounding
        cr_t = turn(_CACHE['cradle_raw'], t)                           # only removes material, so its gaps are the smaller)
    nub = turn(xz(nub_poly(T_REF).buffer(0.3), C['nub_y'][0] - 0.2, C['nub_y'][1] + 0.2), t)
    x = cr_t - nub
    x = x - ycyl(C['boss_r'] + 0.3, QX, QZ, C['hub_y'][1] + 0.01, HORN_Y + 0.3)
    x = x - ycyl(C['land_r'] + 0.3, QX, QZ, C['land_y'][0] - 0.3, C['land_y'][1] - 0.01)
    return x


def sight(t, mesh_all, mesh_noarm):
    """the D435's depth and RGB fields at tilt t: rays ending on the robot (with the stowed arm, and without it), the nearest floor"""
    c = np.array(CAM_C, float)
    cq = turn_pt((c[0], c[2]), t - T_REF)
    c_t = np.array([cq[0], c[1], cq[1]])
    lens = D.lens_of(c_t, t, 0.0)
    rgb = c_t + D.cam_R(t, 0.0) @ np.array([D.RGB_LENS[0], D.RGB_LENS[1], 0.0])
    out = dict(centre_mm=[round(float(v), 1) for v in c_t], depth_lens_mm=[round(float(v), 1) for v in lens])
    for nm, m in (('with_arm', mesh_all), ('no_arm', mesh_noarm)):
        h = D.first_hits(lens, t, 0.0, (61, 41), m)
        out[f'depth_rays_on_robot_pct_{nm}'] = round(100.0 * float(np.mean(np.isfinite(h))), 2)
        h = D.first_hits(rgb, t, 0.0, (61, 41), m, fov=D.RGB_FOV)
        out[f'rgb_rays_on_robot_pct_{nm}'] = round(100.0 * float(np.mean(np.isfinite(h))), 2)
    out['floor'] = D.floor_sight(lens, t, 0.0, mesh_all)
    return out


def check(sweep=SWEEP):
    import time
    import print_beds as PB
    t0 = time.time()
    rep = dict(axis_mm=[round(QX, 2), round(QZ, 2)], pupils_mm=[list(SM.PUPIL), [SM.PUPIL[0], -SM.PUPIL[1], SM.PUPIL[2]]])
    ctx = {k.split('/', 1)[1] if k.startswith('upper/') else k: s for k, (s, _) in context().items() if near_region(s)}
    sp, sb, shw = stereo()
    st = dict(sb, **{f"{r['name']}#s{n}": H.solid(r) for n, r in enumerate(shw)})
    arms = {p: arm_at(p) for p in ARM_POSES}
    region = dict(lo=(90.0, -125.0, 176.0), hi=(216.0, 125.0, 260.0))
    ctx_m = {k: s for k, s in ctx.items() if near_region(s, **region)}
    print('context', len(ctx), len(ctx_m), 'stereo', len(st), round(time.time() - t0), 's', flush=True)
    st_clash = []
    for k, s in st.items():                                            # the pair's own parts and leads against the robot (static)
        for k2, s2 in list(ctx.items()) + list(arms['taught_stow'].items()):
            if skip_clash(k, k2) or not bb_near(s, s2, 0.0) or floor_short(k2, s):
                continue
            v = common(s, s2)
            if v > 0.01 or v < 0:
                st_clash.append([k, k2, round(v, 2)])
    for i, k in enumerate(list(st)):
        for k2 in list(st)[i + 1:]:
            if skip_clash(k, k2) or not bb_near(st[k], st[k2], 0.0):
                continue
            v = common(st[k], st[k2])
            if v > 0.01 or v < 0:
                st_clash.append([k, k2, round(v, 2)])
    rep['stereo_clashes'] = st_clash
    print('stereo clashes', st_clash, round(time.time() - t0), 's', flush=True)
    clashes, gaps, moving_gaps, lead_gaps = [], {}, {}, {}
    builds = [(t, True) for t in sweep] + [(t, False) for t in TILTS]
    tower_parts = None
    for t, servo in builds:
        items, moving, hw, info = module_items(t, servo)
        sol = {k: v[0] for k, v in items.items()}
        others = dict(ctx_m, **st, **{k: v for k, v in arms['taught_stow'].items() if near_region(v, **region)})
        names = list(sol)
        for i, k in enumerate(names):
            for k2 in names[i + 1:] + list(others):
                s2 = sol[k2] if k2 in sol else others[k2]
                if skip_clash(k, k2) or not bb_near(sol[k], s2, 0.0) or floor_short(k2, sol[k]):
                    continue
                v = common(sol[k], s2)
                if v > 0.01 or v < 0:
                    clashes.append([t, 'servo' if servo else 'blank', k, k2, round(v, 2)])
        if servo:                                                      # moving parts' gaps to everything static (joint faces off the cradle)
            cr_free = cradle_free(sol['bracket_d435_tilt'], t)
            for k in sorted(moving):
                s = cr_free if k == 'bracket_d435_tilt' else sol[k]
                for k2, s2 in list(sol.items()) + list(others.items()):
                    if k2 in moving or joined(k, k2) or not bb_near(s, s2, 6.0):
                        continue
                    if k in ('sleeve_d435_tilt',) and k2 == 'bearing_687_tilt':
                        continue
                    g = round(s.bounding_box().min.Z - FLOOR_TOP, 2) if floor_short(k2, s) else gap(s, s2)
                    key = f'{k.split("#")[0]}~{k2.split("#")[0]}'
                    if g is not None:
                        cur = moving_gaps.get(key)
                        if cur is None or g < cur[0]:
                            moving_gaps[key] = [g, t]
        nub = turn(xz(nub_poly(T_REF), *C['nub_y']), t)
        gaps[f'joint_nub~stop_20_body@{t}'] = gap(nub, sol['riser_arm'])
        gaps[f'joint_nub~stop_30_seat@{t}'] = gap(nub, sol['riser_arm_top'])
        gaps[f'joint_hub_boss~horn_or_blank@{t}'] = gap(sol['bracket_d435_tilt'], sol['servo_tilt' if servo else 'blank_d435_tilt'])
        gaps[f'joint_land~687@{t}'] = gap(sol['bracket_d435_tilt'], sol['bearing_687_tilt'])
        for kl in [k for k in list(sol) + list(st) if k.startswith(('lead_', 'trigger_', 'plug_servo', 'plug_stereo'))]:
            sl = sol[kl] if kl in sol else st[kl]
            for k in moving:
                if joined(kl, k) or not bb_near(sl, sol[k], 8.0):
                    continue
                g = gap(sl, sol[k])
                key = f'{kl}~{k.split("#")[0]}'
                if g is not None and (key not in lead_gaps or g < lead_gaps[key][0]):
                    lead_gaps[key] = [g, t]
        if servo and t == 30.0:
            tower_parts = (items, hw)
        print('tilt', t, 'servo' if servo else 'blank', 'clashes so far', len(clashes), round(time.time() - t0), 's', flush=True)
    rep['clashes'] = clashes
    rep['joint_gaps_mm'] = gaps
    rep['moving_min_gap_mm'] = dict(sorted(moving_gaps.items(), key=lambda kv: kv[1][0]))
    rep['moving_under_1mm'] = {k: v for k, v in moving_gaps.items() if v[0] < 1.0}
    rep['lead_gaps_mm'] = dict(sorted(lead_gaps.items(), key=lambda kv: kv[1][0]))
    rep['leads_under_4mm'] = {k: v for k, v in lead_gaps.items() if v[0] < 4.0}
    arm_rep = {}
    for t in TILTS:
        items, _, _, _ = module_items(t, True)
        for pose, parts in arms.items():
            worst, hits = None, []
            for k, (s, _, _) in dict(items, **{k: (v, None, None) for k, v in st.items()}).items():
                for ka, sa in parts.items():
                    if joined(k, ka) or ('Base' in ka and k.startswith('riser_arm')):
                        continue
                    if not bb_near(s, sa, 15.0):
                        continue
                    v = common(s, sa)
                    if v > 0.01:
                        hits.append([k, ka, round(v, 2)])
                    g = gap(s, sa)
                    if g is not None and (worst is None or g < worst[0]):
                        worst = (g, k, ka)
            arm_rep[f'{pose}@{t}'] = dict(clashes=hits, min_gap_mm=None if worst is None else list(worst))
    rep['arm_named_poses'] = arm_rep
    print('arm poses done', round(time.time() - t0), 's', flush=True)
    items, hw = tower_parts
    printed = {k: v[0] for k, v in items.items() if v[2] == 'printed'}
    printed['blank_d435_tilt'] = static_parts()[6]
    ups = dict(UPS, bracket_d435_tilt=cradle_up(30.0))
    others = {k: s for k, s in ctx.items() if k.startswith('floor2_')}
    others.update({k: items[k][0] for k in ('servo_tilt', 'd435')})
    others.update({k: s for k, s in arms['taught_stow'].items() if 'Base' in k})
    hw_all = hw + shw
    au = H.audit(hw_all, dict(printed, **others), lambda n: np.asarray(ups[n]) if n in ups else None)
    for tb in TILTS:                                                   # the no-servo builds' screws: blank + the cradle at that tilt
        upsb = dict(ups, bracket_d435_tilt=cradle_up(tb))
        _, _, hwb, _ = build(tb, False)
        recs = [r for r in hwb if r['name'] in ('bolt_tilt_blank', 'bolt_blank_cage')]
        aub = H.audit(recs, dict(blank_d435_tilt=printed['blank_d435_tilt'], bracket_d435_tilt=turn(static_parts()[4], tb),
                                 riser_arm=printed['riser_arm']), lambda n: np.asarray(upsb[n]) if n in upsb else None)
        for k, v in aub.items():
            if isinstance(v, dict) and k in au:
                au[k].update({f'{kk}@blank{int(tb)}': vv for kk, vv in v.items()})
    rep['hole_audit'] = {k: au[k] for k in ('thread', 'partial', 'across_layers', 'soft_across_layers', 'head', 'no_hole', 'pilot_rule', 'thread_over_max')}
    rep['short_threads'] = {k: v for k, v in au['thread'].items() if k.startswith(('bolt_tilt', 'bolt_riser', 'bolt_so101', 'bolt_body')) and
                            max(v.values()) < 5.9}
    rep['beds'] = {k: PB.bed_fit(s, ups[k]) for k, s in printed.items()}
    rep['solids'] = {k: [len(s.solids()), bool(s.is_valid)] for k, s in printed.items()}
    rep['r_max_mm'] = {k: round(SM.robot_r(s), 1) for k, s in printed.items()}
    rep['guard_radius_mm'] = 229.0
    try:
        sight_rep = {}
        for t in TILTS:
            items, _, _, _ = module_items(t, False)
            items_s, _, _, _ = module_items(t, True)
            world = [s for k, s in ctx.items()] + list(st.values()) + [v[0] for k, v in dict(items, **items_s).items()
                                                                     if k not in ('d435', 'plug_d435')]
            mesh_noarm, bad = SM.mesh_safe(world)
            mesh_all, bad2 = SM.mesh_safe(world + list(arms['taught_stow'].values()))
            sight_rep[f'd435@{t}'] = dict(sight(t, mesh_all, mesh_noarm), solids_not_meshed=bad2)
            mesh_t, _ = SM.mesh_safe(world + [items['d435'][0], items['plug_d435'][0]] + list(arms['taught_stow'].values()))
            for tag, side in (('L', 1), ('R', -1)):
                lens = SM.to_robot((SM.CAM['back'] + SM.CAM['pcb'] + sum(SM.CAM['holder'][1:]) + SM.CAM['lens'][1] + 0.5, 0, 0), side)
                h = D.first_hits(lens, SM.PITCH, 0.0, (61, 41), mesh_t, fov=SM.FOV)
                sight_rep[f'stereo_{tag}@d435_{t}'] = dict(rays_on_robot_pct=round(100.0 * float(np.mean(np.isfinite(h))), 2))
        rep['sight'] = sight_rep
    except Exception as ex:                                            # noqa: BLE001
        rep['sight'] = dict(error=repr(ex))
    rep['window_mm'] = [round(v, 2) for v in window_poly().bounds]
    rep['seconds'] = round(time.time() - t0)
    rep['not_checked'] = ('the arm swept between its poses (named poses only); SolidWorks interference; harness-wide leads; screwdriver '
                          'access (Fernando checks it); the servo\'s torque and the stops\' strength')
    return rep


# ---- export ------------------------------------------------------------------------------------------------------------------------------------
PRINTED_PARTS = ('riser_arm', 'riser_arm_top', 'bracket_d435_tilt', 'sleeve_d435_tilt', 'blank_d435_tilt') + (('mount_stereo_L', 'mount_stereo_R')
                                                                                                             if SEP else ())


def export(stage_t=TILTS, robot=True):
    """print STEPs (step_export/tilt/parts), then per tilt: the module (step_export/tilt/tilt_<t>.step, with servo; tilt_blank_<t>.step),
    the upper assembly (step_export/upper/upper_assembly_<t>.step) and the whole robot (step_export/robot_assembly_<t>.step)"""
    from palette import colour
    from step_colour import write_part, write_step
    (OUT / 'parts').mkdir(parents=True, exist_ok=True)
    printed, _, _, _ = build(T_REF, True)
    printed['blank_d435_tilt'] = static_parts()[6]
    for k in PRINTED_PARTS:
        write_part(printed[k], colour(k), OUT / 'parts' / f'{k}.step', k)
        print('wrote', OUT / 'parts' / f'{k}.step', flush=True)
    ctx = context()
    _, sb, shw = stereo()
    stereo_items = {}
    for k, s in sb.items():
        stereo_items[f'upper/cots/{k}'] = (s, PCB if k.endswith('_pcb') else DARK)
    for n, r in enumerate(shw):
        stereo_items[f"upper/{r['name']}#s{n}"] = (H.solid(r), H.MAGENTA)
    arm = {f'upper/cots/{k}': (s, (0.9, 0.9, 0.9)) for k, s in arm_at('taught_stow').items()}
    pods = {}
    if robot:
        import robot_step as RS
        for n, (st, mv) in RS.pods_placed().items():
            for k, s in {**st, **mv}.items():
                if isinstance(s, tuple):
                    pods[f'{n}/{k}'] = s
                elif k.startswith(RS.POD_PRINTED):
                    pods[f'{n}/{k}'] = (s, RS.R.colour(k))
                elif k.startswith(RS.POD_HARDWARE):
                    pods[f'{n}/{k}'] = (H.step_model(k, s), H.MAGENTA)
                elif k.startswith(tuple(RS.POD_COTS)):
                    pods[f'{n}/cots/{k}'] = (s, next(c for p_, c in RS.POD_COTS.items() if k.startswith(p_)))
    written = []
    for t in stage_t:
        tag = f'{int(t)}'
        for servo in (True, False):
            items, _, _, _ = module_items(t, servo)
            mod = {(f'upper/{k}' if kind != 'bought' else f'upper/cots/{k}'): (s, rgb) for k, (s, rgb, kind) in items.items()}
            near = {k: v for k, v in ctx.items() if k.startswith('upper/floor2_')}
            p = OUT / (f'tilt_{tag}.step' if servo else f'tilt_blank_{tag}.step')
            write_step(dict(near, **mod, **stereo_items, **arm), p, p.stem)
            print('wrote', p, flush=True)
            written.append(str(p))
            if not servo:
                continue
            up = {k: v for k, v in ctx.items() if k.startswith('upper/')}
            p = W.ROOT / 'step_export' / 'upper' / f'upper_assembly_{tag}.step'
            write_step(dict(up, **mod, **stereo_items, **arm), p, p.stem)
            print('wrote', p, flush=True)
            written.append(str(p))
            if robot:
                base = {k: v for k, v in ctx.items() if k.startswith('base/')}
                p = W.ROOT / 'step_export' / f'robot_assembly_{tag}.step'
                write_step(dict(base, **pods, **up, **mod, **stereo_items, **arm), p, p.stem)
                print('wrote', p, flush=True)
                written.append(str(p))
    return written


def thin_features(shape, t_warn=2.0, t_bad=1.2, n=4000, seed=1):
    """local wall thickness on a part's mesh: points sampled over its surface (area-weighted), a ray from each straight into the material to
    the next surface. Returns the share under t_bad and t_warn, and the thinnest places (5 mm cells, robot frame) under t_warn. A thin flake,
    a knife edge or a barely-connected neck shows as a cluster of short rays"""
    mesh, _ = SM.mesh_safe([shape])
    V = np.asarray(mesh.vertices, float)
    F = np.asarray(mesh.faces)
    tri = V[F]
    area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    nrm = nrm / np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
    rng = np.random.default_rng(seed)
    fi = rng.choice(len(F), size=n, p=area / area.sum())
    u, v = rng.random(n), rng.random(n)
    flip = u + v > 1
    u[flip], v[flip] = 1 - u[flip], 1 - v[flip]
    P = tri[fi, 0] + u[:, None] * (tri[fi, 1] - tri[fi, 0]) + v[:, None] * (tri[fi, 2] - tri[fi, 0])
    Dn = -nrm[fi]                                                      # into the material (outward normals)
    O = P + Dn * 1e-3
    e1, e2 = tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
    best = np.full(n, np.inf)
    for i0 in range(0, n, 16):                                         # Moller-Trumbore, rays in chunks against every triangle
        o, d = O[i0:i0 + 16, None, :], Dn[i0:i0 + 16, None, :]
        pv = np.cross(d, e2[None])
        det = np.einsum('rtk,tk->rt', pv, e1)
        ok = np.abs(det) > 1e-12
        inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
        tv = o - tri[None, :, 0]
        uu = np.einsum('rtk,rtk->rt', tv, pv) * inv
        qv = np.cross(tv, e1[None])
        vv = np.einsum('rk,rtk->rt', d[:, 0], qv) * inv
        tt = np.einsum('tk,rtk->rt', e2, qv) * inv
        hit = ok & (uu >= 0) & (vv >= 0) & (uu + vv <= 1) & (tt > 1e-3)
        best[i0:i0 + 16] = np.where(hit, tt, np.inf).min(1)
    fin = np.isfinite(best)
    cells = {}
    for p, t in zip(P[fin & (best < t_warn)], best[fin & (best < t_warn)]):
        k = tuple(int(round(c / 5.0) * 5) for c in p)
        cells[k] = min(cells.get(k, 9e9), float(t))
    worst = sorted(cells.items(), key=lambda kv: kv[1])[:25]
    return dict(samples=int(fin.sum()), min_mm=round(float(best[fin].min()), 2) if fin.any() else None,
                p05_mm=round(float(np.percentile(best[fin], 5)), 2) if fin.any() else None,
                share_under_bad=round(float(np.mean(best[fin] < t_bad)), 4), share_under_warn=round(float(np.mean(best[fin] < t_warn)), 4),
                thinnest_cells=[[list(k), round(t, 2)] for k, t in worst])


def review():
    """the quick stage before the robot-wide export (Fernando, Dec 15: show the printed parts first): print STEPs, one light module STEP per
    tilt (printed parts, servo, 687, D435 + plug, the boards, screws; no floor, no arm), and the part checks: one solid, bed fit, radius
    (and inside floor 2's edge at the floor), wall thickness, clashes inside the module, moving gaps to the body and seat"""
    import time
    import print_beds as PB
    from palette import colour
    from step_colour import write_part, write_step
    t0 = time.time()
    rep = {}
    (OUT / 'parts').mkdir(parents=True, exist_ok=True)
    printed, _, _, _ = build(T_REF, True)
    printed['blank_d435_tilt'] = static_parts()[6]
    for k in PRINTED_PARTS:
        write_part(printed[k], colour(k), OUT / 'parts' / f'{k}.step', k)
        print('wrote', OUT / 'parts' / f'{k}.step', flush=True)
    _, sb, _ = stereo()
    for t in TILTS:
        items, moving, _, _ = module_items(t, True)
        mod = {(f'upper/{k}' if kind != 'bought' else f'upper/cots/{k}'): (s, rgb) for k, (s, rgb, kind) in items.items()}
        mod.update({f'upper/cots/{k}': (s, PCB if k.endswith('_pcb') else DARK) for k, s in sb.items()})
        p = OUT / f'tilt_review_{int(t)}.step'
        write_step(mod, p, p.stem)
        print('wrote', p, round(time.time() - t0), 's', flush=True)
    ups = dict(UPS, bracket_d435_tilt=cradle_up(30.0))
    rep['solids'] = {k: [len(s.solids()), bool(s.is_valid)] for k, s in printed.items()}
    rep['loose_pieces'] = {k: [[round(p.volume, 1)] + [round(v, 1) for v in (*p.bounding_box().min, *p.bounding_box().max)] for p in s.solids()]
                           for k, s in printed.items() if len(s.solids()) > 1}
    rep['beds'] = {k: PB.bed_fit(s, ups[k]) for k, s in printed.items()}
    rep['r_max_mm'] = {k: round(SM.robot_r(s), 1) for k, s in printed.items()}
    low = printed['riser_arm'] & box(60.0, 260.0, -260.0, 260.0, Z_FLOOR - 1.0, Z_FLOOR + FOOT['t'] + 0.5)
    rep['body_at_floor_r_max_mm'] = dict(r=round(SM.robot_r(low), 1), floor2_edge=218.0, limit=R_EDGE)
    print('solids/beds/r', round(time.time() - t0), 's', flush=True)
    rep['thin'] = {}
    for k, s in printed.items():
        rep['thin'][k] = thin_features(s)
        print('thin', k, rep['thin'][k]['min_mm'], rep['thin'][k]['share_under_bad'], round(time.time() - t0), 's', flush=True)
    clashes, gaps = [], {}
    for t in TILTS:
        items, moving, _, _ = module_items(t, True)
        sol = dict({k: v[0] for k, v in items.items()}, **sb)
        names = list(sol)
        for i, k in enumerate(names):
            for k2 in names[i + 1:]:
                if skip_clash(k, k2) or not bb_near(sol[k], sol[k2], 0.0):
                    continue
                try:
                    r_ = sol[k] & sol[k2]
                    v = 0.0 if r_ is None else float(r_.volume)
                except Exception:                                      # noqa: BLE001
                    r_, v = None, -1.0
                if v > 0.01 or v < 0:
                    bb_ = None if r_ is None else [round(c, 1) for c in (*r_.bounding_box().min, *r_.bounding_box().max)]
                    clashes.append([t, k, k2, round(v, 2), bb_])
        cr_free = cradle_free(sol['bracket_d435_tilt'], t)
        for k in ('bracket_d435_tilt', 'd435', 'plug_d435'):
            s = cr_free if k == 'bracket_d435_tilt' else sol[k]
            for k2 in ('riser_arm', 'riser_arm_top', 'servo_tilt', 'bearing_687_tilt') + (('mount_stereo_L', 'mount_stereo_R') if SEP else ()):
                if joined(k, k2) and k != 'bracket_d435_tilt':
                    continue
                gaps[f'{k}~{k2}@{t}'] = gap(s, sol[k2])
                if gaps[f'{k}~{k2}@{t}'] is not None and gaps[f'{k}~{k2}@{t}'] < 1.0:
                    try:
                        _, p1, p2 = s.distance_to_with_closest_points(sol[k2])
                        gaps[f'{k}~{k2}@{t}_where'] = [[round(c, 1) for c in tuple(p1)], [round(c, 1) for c in tuple(p2)]]
                    except Exception as ex:                            # noqa: BLE001
                        gaps[f'{k}~{k2}@{t}_where'] = repr(ex)
        nub = turn(xz(nub_poly(T_REF), *C['nub_y']), t)
        gaps[f'joint_nub~stop_20_body@{t}'] = gap(nub, sol['riser_arm'])
        gaps[f'joint_nub~stop_30_seat@{t}'] = gap(nub, sol['riser_arm_top'])
        import fins as F                                               # the lidar's scan plane: what moves stays above it (the harness's
        lo = {k: round(float(sol[k].bounding_box().min.Z), 1) for k in ('bracket_d435_tilt', 'd435', 'plug_d435')}   # 3 mm band)
        rep.setdefault('lidar_scan', dict(plane_z=F.LIDAR['plane'], band_mm=3.0))[f'lowest_z@{t}'] = lo
        rep['lidar_scan'][f'margin_mm@{t}'] = round(min(lo.values()) - F.LIDAR['plane'], 1)
        print('module', t, len(clashes), round(time.time() - t0), 's', flush=True)
    rep['module_clashes'] = clashes
    heads = []
    for t in TILTS:
        pr_, bo_, hw_, _ = build(t, True)
        heads += [[t] + row for row in head_way(hw_, dict(pr_, **bo_, **sb))]
    rep['heads_and_driver_ways'] = heads
    print('heads', len(heads), round(time.time() - t0), 's', flush=True)
    rep['gaps_mm'] = gaps
    rep['nub_mm'] = dict(r_stop=R_STOP, up_deg=NUB_UP, deg_per_0p1mm=round(math.degrees(0.1 / R_STOP), 2))
    rep['seconds'] = round(time.time() - t0)
    VAL.mkdir(parents=True, exist_ok=True)
    (VAL / 'review.json').write_text(json.dumps(rep, indent=1, default=str), encoding='utf-8')
    print(json.dumps(rep, indent=1, default=str), flush=True)


def readback(paths):
    import robot_step as RS
    return {Path(p).name: RS.reimport(Path(p)) for p in paths}


def main(stage='build'):
    import time
    t0 = time.time()
    if stage == 'build':
        for t in TILTS:
            for servo in (True, False):
                printed, bought, hw, info = build(t, servo)
                print(t, servo, {k: (len(s.solids()), s.is_valid, round(s.volume / 1000, 1)) for k, s in printed.items()}, flush=True)
        print('axis', round(QX, 2), round(QZ, 2), 'case', {k: [round(v, 2) for v in vv] for k, vv in CASE.items()}, flush=True)
    if stage == 'review':
        review()
    if stage in ('export', 'export_quick', 'all'):
        paths = export(robot=stage != 'export_quick')
        rb = readback(paths)
        VAL.mkdir(parents=True, exist_ok=True)
        (VAL / 'export.json').write_text(json.dumps(rb, indent=1, default=str), encoding='utf-8')
        print(json.dumps(rb, default=str), flush=True)
    if stage in ('check', 'all'):
        rep = check()
        VAL.mkdir(parents=True, exist_ok=True)
        (VAL / 'checks.json').write_text(json.dumps(rep, indent=1, default=str), encoding='utf-8')
        print(json.dumps(rep, indent=1, default=str), flush=True)
    print('done', stage, round(time.time() - t0), 's', flush=True)


if __name__ == '__main__':
    main(sys.argv[1] if sys.argv[1:] else 'build')
