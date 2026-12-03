"""Temporary lidar + D435 + IMU mount for the printed first floor (Dec 2 2026).

Fernando: "a new mount for the lidar that uses the deck holes from 2 weeks ago, no new holes, doesn't interfere with the IMU and also
allows you to mount a realsense below the lidar looking down 10-20 deg. Camera needs to be inside the OD"; "only a temporary mount for
the one and only realsense, no need to modify robot assembly"; then "add two holes to mount 2 10mm standoffs for IMU, IMU could go behind
lidar on deck #1, ok to grow part", "use these fastener holes, they exist on my deck" (his screenshot: (85, -40), (87.5, +-17.25),
(101.97, +-18.03)). The front fins are not fitted.

His decks (Dec 2): deck #1 (FL) is the Nov 17 print (the 15 mm lattice only: reference/deck_FL_nov17.step, git b2b9d79), deck #2 (FR) has
the Nov 18 pilots (the v16 deck STEP). Every deck screw goes into a pilot those have.

Two orange prints:
 * BASE: on the deck. The lidar's tube (r 34, open at the top), the camera wall ahead of it and the IMU pad behind it on deck #1. All its
   deck screws go in from above before the lidar is fitted: the four old v15 pedestal pilots inside the tube (r 25.5), (87.5, +-17.25) just
   outside it, (85, -40), and at the front (180, 15), (180, +-30), (220, -15) (before the camera goes on).
 * RING: the A2 bolts to it at the bench (4 x M3 x 8 up through it, as the A2 pedestals); it drops onto the tube (the screw heads into
   pockets in the tube's top) and three M3 x 10 go in sideways through its tabs into the tube (at +-20 and -160 deg: a short driver or a
   2 mm L-key). The lidar stays at the CAD place (x 120, y 0, scan plane z 163), square to the robot.
The D435 sits ahead of the lidar under the scan plane, glass inside the rim, on a wall at its tilt (its two rear M3, M3 x 8). The IMU
(GY-BNO08X, Fernando's components/imu/IMU BNO085.SLDPRT, exported to reference/imu_bno085.step: 15.6 x 25.5, two Ø3.3 holes 20.2 apart)
stands on two M3 x 10 male-female standoffs screwed into the pad.

    python -B lidar_d435_mount.py [--tilt 15] [--all]     (omni-robot-sim interpreter; --all writes 10 / 15 / 20 deg)
Writes base_tilt<N>.step and ring.step (print, robot frame; the base prints as it stands, the ring upside down), assembly_tilt<N>.step,
pictures and checks_tilt<N>.json here.
"""
import argparse
import json
import math
import pickle
import sys
from pathlib import Path

import numpy as np
import build123d as b
from shapely import union_all
from shapely.geometry import Point, Polygon, box as sbox

HERE = Path(__file__).resolve().parent
V16 = HERE.parent
REF = HERE / 'reference'
sys.path.insert(0, str(V16 / 'tools'))
import fins as F                                                        # noqa: E402
import base as B                                                        # noqa: E402
import hardware as H                                                    # noqa: E402
import print_beds as PB                                                 # noqa: E402
import palette as PAL                                                   # noqa: E402
import wheel_motor as W                                                 # noqa: E402
from dims import M3_CLR                                                 # noqa: E402
from step_colour import write_part, write_step                          # noqa: E402


def cyl(r, h, c):
    return b.Solid.make_cylinder(r, h, b.Plane(origin=(c[0], c[1], c[2] - h / 2)))


def box(x0, x1, y0, y1, z0, z1):
    return b.Solid.make_box(x1 - x0, y1 - y0, z1 - z0, b.Plane(origin=(x0, y0, z0)))


def U(a):
    return np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])


Z1 = F.Z1                                   # deck top, 100
LX, ZB = F.LIDAR_X, F.LIDAR_BASE_Z          # lidar axis x 120, its base z 131.7 (scan plane 163): unchanged
R_RIM = 229.0                               # the deck's rim; the bumper (r 232.5) hangs under it, z 40..80
FLANGE_T = 4.0
M3_PILOT_SHORT = 2.85                       # thread under 10 mm (cad/AGENTS.md, Dec 1)
M3_PILOT_SIDE = 2.8                         # printed sideways
DECK_SCREW_L = 12.0                         # M3 x 12 pan heads down through the 4 mm flange: 8 mm into the deck's Ø2.8 pilot

# ---- the deck screws (robot x, y): pilots his decks have ------------------------------------------------------------------------------------
SCREWS = dict(
    in_FL=(138.03, 18.03), in_FR=(138.03, -18.03), in_RL=(101.97, 18.03), in_RR=(101.97, -18.03),   # v15's pedestal pilots, inside the tube
    tube_L=(87.5, 17.25), tube_R=(87.5, -17.25),                    # just outside the tube (r 36.8), under the ring's rim
    rear_R=(85.0, -40.0),                                           # deck #2
    front_L1=(180.0, 15.0), front_L2=(180.0, 30.0), front_R=(180.0, -30.0),   # behind the camera's slab
    nose_R=(220.0, -15.0),                                          # deck #2, ahead of the camera
)
EAR_R = 6.0

# ---- tube and ring ----------------------------------------------------------------------------------------------------------------------------
ZT = ZB - F.PED_TOP_T                       # the tube's top = the ring's underside, 126.7
TUBE_R, BORE_R = F.PED_R, F.PED_BORE_R      # 34 / 30
BOSS_R = F.PED_BOSS_R                       # round the lidar screws' head pockets (r 29.5, at 45 deg), outward
HEAD_POCKET = (3.6, 3.2)                    # the lidar screws' heads (Ø6.5 x 2.5) drop into these pockets in the tube's top
RING_IN, RING_OUT = 24.0, F.LIDAR['d'] / 2  # the ring: flush with the A2's Ø76 base
RING_CLR = 0.4
TAB_ANG = (20.0, -20.0, -160.0)             # the ring's tabs and their sideways screws (clear of the front wheels at +-55..105 deg, the
TAB_W, TAB_T, TAB_H = 12.0, 3.2, 8.0        # spine, the IMU at the rear left and the deck screws inside the tube at +-45 / +-135)
TAB_SCREW_Z = ZT - TAB_H / 2
TAB_SCREW_L = 10.0                          # M3 x 10: 3.2 tab + 0.4 + 4 wall + 2.4 into the pad inside
PAD_IN = 26.0                               # the pads inside the bore that take those screws (r 26 .. the wall)

# ---- the D435 -------------------------------------------------------------------------------------------------------------------------------
CAM = dict(d=25.0, w=90.0, h=25.0, x=204.0, z=133.0)   # its centre: glass corners ~r 222 (inside the rim), top under z 150
WALL_T = 4.0
WALL_HALF_W = 40.0                          # the wall stops short of the camera's ends (its USB-C plug at -y is free)
WALL_ZC = (-14.0, 6.0)                      # the tilted wall, camera frame z (its bottom: a vertical slab down to the plate)
CAM_SCREW_L, CAM_SCREW_Y = 8.0, 22.5
D435_FOV = dict(depth=(87.0, 58.0, (12.5 - 4.2, 17.5)), rgb=(69.0, 42.0, (12.5 - 4.2, 32.5)))
PLUG = dict(l=21.0, across=12.4, deep=6.5, from_back=3.25)   # straight USB-C plug (d435_riser.PLUG)
RIBS = ((0.0, 158.0, 130.0), (38.0, 170.0, 119.0), (-38.0, 170.0, 119.0))   # gussets behind the slab: (y, rearmost foot x, top z)
RIB_T = 4.0

# ---- the IMU (GY-BNO08X) --------------------------------------------------------------------------------------------------------------------
IMU_HOLES = ((59.0, 33.0), (79.2, 33.0))    # its two Ø3.3 holes (20.2 apart, along robot x), the board toward the robot's centreline
IMU_PAD = (54.0, 84.0, 26.0, 40.0, 8.0)     # the thick pad (x0, x1, y0, y1, thickness): 7.5 deep pilots for the standoffs' male M3
STANDOFF_L = 10.0
IMU_PLATE = sbox(53.0, 14.0, 92.0, 41.0)    # its 4 mm flange, joined to the tube's; y >= 14 keeps 7 mm off the spine fin

FIXED = ('support_side_L', 'support_side_R', 'support_spine')   # the fitted fins (the front ones are not fitted)


# ---- camera frame -----------------------------------------------------------------------------------------------------------------------------
def cam_R(tilt):
    """camera frame (x along the view, y its left, z its up) -> robot: nose down by tilt (d435_riser.cam_R, roll 0)"""
    t = math.radians(tilt)
    return np.array([[math.cos(t), 0, math.sin(t)], [0, 1, 0], [-math.sin(t), 0, math.cos(t)]])


def cam_loc(tilt):
    return b.Location((CAM['x'], 0.0, CAM['z']), (0, 1, 0), tilt)


def to_r(p, tilt):
    return np.array([CAM['x'], 0.0, CAM['z']]) + cam_R(tilt) @ np.asarray(p, float)


def cam_box(x0, x1, y0, y1, z0, z1, tilt):
    return box(x0, x1, y0, y1, z0, z1).moved(cam_loc(tilt))


def back_x(z, tilt):
    """x of the tilted wall's back face (y 0) at height z"""
    t = math.radians(tilt)
    xb = -12.5 - WALL_T
    zc = (z - CAM['z'] + math.sin(t) * xb) / math.cos(t)
    return CAM['x'] + math.cos(t) * xb + math.sin(t) * zc


# ---- bought parts -----------------------------------------------------------------------------------------------------------------------------
def _solid(path):
    s = b.import_step(str(path))
    return b.Compound(list(s.solids())) if not isinstance(s, b.Solid) else s


def d435(tilt):
    """Intel's D435 model (source X width, Y up, Z toward the lenses, front Z 0, back -25) in the robot frame"""
    s = _solid(V16 / 'reference' / 'parts' / 'd435_source.step')
    return s.moved(W.loc([[0, 0, 1, CAM['d'] / 2], [1, 0, 0, 0], [0, 1, 0, 0]])).moved(cam_loc(tilt))


def lidar():
    """the A2 (Fernando's STEP: part Y up, base underside at Y -9.3, front +Z = robot +x, X = robot y)"""
    return _solid(V16 / 'reference' / 'parts' / 'RPLIDAR A2.STEP').moved(W.loc([[0, 0, 1, LX], [1, 0, 0, 0], [0, 1, 0, ZB + 9.3]]))


def imu():
    """the board (part: X across -15.56..0, Y thickness -1..1, Z along -22.79..2.71, holes at X -3.06, Z -20.14 / 0.06) on its standoffs:
    part Z -> robot x, X -> robot y, Y -> robot z"""
    (x0, y0), _ = IMU_HOLES
    z_board = Z1 + IMU_PAD[4] + STANDOFF_L + 1.0                        # the board's mid plane
    return _solid(REF / 'imu_bno085.step').moved(W.loc([[0, 0, 1, x0 + 20.14], [1, 0, 0, y0 + 3.06], [0, 1, 0, z_board]]))


def standoffs():
    z0 = Z1 + IMU_PAD[4]
    return {f'standoff_imu_{i}': (cyl(2.75, STANDOFF_L, (x, y, z0 + STANDOFF_L / 2)) + cyl(1.4, 6.0, (x, y, z0 - 3.0)))
            for i, (x, y) in enumerate(IMU_HOLES)}


def plug(tilt):
    xc = -12.5 + PLUG['from_back']
    return cam_box(xc - PLUG['deep'] / 2, xc + PLUG['deep'] / 2, -45.0 - PLUG['l'], -45.0, -PLUG['across'] / 2, PLUG['across'] / 2, tilt)


# ---- the base ---------------------------------------------------------------------------------------------------------------------------------
def plan():
    """the base's flange on the deck (shapely)"""
    parts = [Point(LX, 0).buffer(TUBE_R, 128), IMU_PLATE]
    parts += [Point(x, y).buffer(BOSS_R, 64) for x, y in F.lidar_screws()]
    for k in ('tube_L', 'tube_R', 'rear_R'):
        x, y = SCREWS[k]
        u = np.array([x - LX, y]) / math.hypot(x - LX, y)
        inner = Point(*(np.array([LX, 0.0]) + u * (TUBE_R - 4.0))).buffer(4.0, 64)
        parts.append(union_all([Point(x, y).buffer(EAR_R, 64), inner]).convex_hull)
    # the plate: narrow between the front wheels' openings (x < 170), the camera's width ahead of them
    parts.append(Polygon([(148.0, -24.0), (170.0, -24.0), (175.0, -42.0), (212.0, -42.0), (212.0, 42.0), (175.0, 42.0), (170.0, 24.0),
                          (148.0, 24.0)]))
    x, y = SCREWS['nose_R']
    parts.append(union_all([Point(x, y).buffer(5.5, 64), Point(205.0, y).buffer(5.5, 64)]).convex_hull)
    return union_all(parts).buffer(3.0, 64).buffer(-3.0, 64)


def wall(tilt):
    """the tilted wall behind the camera, and the vertical slab under it down to the plate (it keeps the x 180 screws' driver path open)"""
    w = cam_box(-12.5 - WALL_T, -12.5, -WALL_HALF_W, WALL_HALF_W, WALL_ZC[0], WALL_ZC[1], tilt)
    lo = to_r((-12.5 - WALL_T, 0, WALL_ZC[0]), tilt)                     # the wall's bottom back edge
    xs = lo[0]
    zs = lo[2] + 1.0
    slab = box(xs, xs + WALL_T - 0.4, -WALL_HALF_W, WALL_HALF_W, Z1 + 1.0, zs)
    return w + slab, xs


def ribs(tilt, xs):
    """gussets behind the slab and the wall, in vertical planes (45 deg back edges, printable)"""
    out = []
    zb = Z1 + FLANGE_T - 0.5
    for y, xf, zt in RIBS:
        top = (max(xs, back_x(zt, tilt)) + 0.6, zt)
        xf = max(xf, top[0] - (zt - zb) + 0.1)                           # the back edge at 45 deg or steeper (xf: the furthest back it may go)
        pts = [(xf, zb), (xs + 0.6, zb), (xs + 0.6, zt - 2.0), top]
        s = b.Solid.extrude(b.Face(b.Wire.make_polygon([(x, 0.0, z) for x, z in pts], close=True)), b.Vector(0, RIB_T, 0))
        out.append(s.moved(b.Location((0, y - RIB_T / 2, 0))))
    return out


def build_base(tilt):
    z0 = Z1
    p = B.prism(plan(), z0, z0 + FLANGE_T)
    p = p + cyl(TUBE_R, ZT - z0, (LX, 0, (z0 + ZT) / 2))
    for x, y in F.lidar_screws():
        p = p + cyl(BOSS_R, ZT - z0, (x, y, (z0 + ZT) / 2))
    x0, x1, y0, y1, t = IMU_PAD
    p = p + box(x0, x1, y0, y1, z0, z0 + t)
    w, xs = wall(tilt)
    p = p + w
    for r in ribs(tilt, xs):
        p = p + r
    p = p - cyl(BORE_R, ZT - z0, (LX, 0, z0 + FLANGE_T + (ZT - z0) / 2))  # the bore, open at the top, down to the flange (its floor)
    p = p - cyl(18.0, FLANGE_T + 0.2, (LX, 0, z0 + FLANGE_T / 2))      # the floor's middle
    for a in TAB_ANG:                                                  # the pads that take the ring's sideways screws
        c = np.array([LX, 0.0]) + U(a) * ((PAD_IN + BORE_R) / 2 + 0.5)
        pad = box(-(BORE_R - PAD_IN + 1.0) / 2, (BORE_R - PAD_IN + 1.0) / 2, -5.0, 5.0, z0, ZT).moved(b.Location((c[0], c[1], 0), (0, 0, 1), a))
        p = p + pad
    hw = []
    for k, (x, y) in SCREWS.items():                                   # M3 x 12 down into the deck (heads on the flange)
        p = p - cyl(M3_CLR / 2, FLANGE_T + 0.2, (x, y, z0 + FLANGE_T / 2))
        if k.startswith('tube_'):                                      # the head and a driver beside the tube's wall
            p = p - cyl(3.6, ZT - z0, (x, y, z0 + FLANGE_T + (ZT - z0) / 2))
        hw.append(H.pan((x, y, z0 + FLANGE_T), (0, 0, -1), DECK_SCREW_L, f'bolt_deck_{k}'))
    for x, y in F.lidar_screws():                                      # the lidar screws' heads (under the ring) drop into pockets
        p = p - cyl(HEAD_POCKET[0], HEAD_POCKET[1] + 0.2, (x, y, ZT - HEAD_POCKET[1] / 2 + 0.1))
    for a in TAB_ANG:                                                  # the sideways pilots
        d = np.array([*U(a), 0.0])
        q = np.array([LX, 0.0, TAB_SCREW_Z]) + d * (TUBE_R + 0.2)
        p = p - b.Solid.make_cylinder(M3_PILOT_SIDE / 2, TUBE_R - PAD_IN + 0.5, b.Plane(origin=tuple(q), z_dir=tuple(-d)))
    for x, y in IMU_HOLES:                                             # the standoffs' pilots (blind, 0.5 over the deck)
        p = p - cyl(M3_PILOT_SHORT / 2, t - 0.5, (x, y, z0 + 0.5 + (t - 0.5) / 2))
    view = cam_R(tilt)[:, 0]
    for yc in (-CAM_SCREW_Y, CAM_SCREW_Y):                              # the camera's rear M3, through the wall
        q = to_r((-12.5, yc, 0.0), tilt)
        p = p - b.Solid.make_cylinder(M3_CLR / 2, WALL_T + 2.0, b.Plane(origin=tuple(q - view * (WALL_T + 1.0)), z_dir=tuple(view)))
        hw.append(H.pan(tuple(q - view * WALL_T), tuple(view), CAM_SCREW_L, 'bolt_d435'))
    p = p - cam_box(-12.5, 12.5, -45.5, 45.5, -13.0, 13.0, tilt)          # the camera's own box, 0.5 clear round it (its back on the wall)
    p = p - box(0, 400, -100, 100, Z1 - 5, Z1)
    p = p - wheel_notch()
    solids = p.solids()
    return (max(solids, key=lambda s: s.volume) if len(solids) > 1 else solids[0]), hw, len(solids)


def wheel_notch():
    """where the front wheels' rollers rise through their deck openings beside the tube (the pods' map: their tops + 3 mm, 3 mm round
    them in plan, every pose): the base gives that column up, to the map's height + 0.5 (its flange stood ~1 mm over the openings at +-60 deg)"""
    hm = pods_map()
    cells = []
    zmax = Z1
    for i in range(hm.N):
        x = hm.ORG + i
        if not (LX - 45 <= x <= LX + 45):
            continue
        for j in range(hm.N):
            y = hm.ORG + j
            req = hm.req[i, j]
            if np.isfinite(req) and req > Z1 and math.hypot(x + 0.5 - LX, y + 0.5) < 42.0:
                cells.append(sbox(x, y, x + 1.0, y + 1.0))
                zmax = max(zmax, req)
    reg = union_all(cells).buffer(0.01)
    return B.prism(reg, Z1 - 1.0, zmax + 0.5)


def build_ring():
    """the A2's ring and its three tabs down outside the tube"""
    r = cyl(RING_OUT, F.PED_TOP_T, (LX, 0, ZT + F.PED_TOP_T / 2)) - cyl(RING_IN, F.PED_TOP_T + 0.2, (LX, 0, ZT + F.PED_TOP_T / 2))
    hw = []
    ri = TUBE_R + RING_CLR
    for a in TAB_ANG:
        c = np.array([LX, 0.0]) + U(a) * ri
        tab = box(0.0, RING_OUT - ri, -TAB_W / 2, TAB_W / 2, ZT - TAB_H, ZT + 0.5).moved(b.Location((c[0], c[1], 0), (0, 0, 1), a))
        r = r + (tab - cyl(ri, TAB_H + 1.0, (LX, 0, ZT - TAB_H / 2)))
        d = np.array([*U(a), 0.0])
        q = np.array([LX, 0.0, TAB_SCREW_Z]) + d * (RING_OUT + 0.1)
        r = r - b.Solid.make_cylinder(M3_CLR / 2, RING_OUT - ri + 0.4, b.Plane(origin=tuple(q), z_dir=tuple(-d)))
        hw.append(H.pan(tuple(np.array([LX, 0.0, TAB_SCREW_Z]) + d * RING_OUT), tuple(-d), TAB_SCREW_L, 'bolt_ring'))
    for x, y in F.lidar_screws():
        r = r - cyl(M3_CLR / 2, F.PED_TOP_T + 0.2, (x, y, ZT + F.PED_TOP_T / 2))
        hw.append(H.pan((x, y, ZT), (0, 0, 1), F.LIDAR_SCREW_L, 'bolt_lidar'))
    # the rim's underside steps up 1 mm outside r 37 (the front wheels' rollers come within 2.4 mm of it at bump; 3 mm wanted), not at the tabs
    step = cyl(RING_OUT + 1.0, 1.0, (LX, 0, ZT + 0.5)) - cyl(37.0, 1.2, (LX, 0, ZT + 0.5))
    for a in TAB_ANG:
        c = np.array([LX, 0.0]) + U(a) * 37.0
        step = step - box(-3.0, 3.0, -TAB_W / 2 - 1.0, TAB_W / 2 + 1.0, ZT - 1.0, ZT + 2.0).moved(b.Location((c[0], c[1], 0), (0, 0, 1), a))
    r = r - step
    solids = r.solids()
    return (max(solids, key=lambda s: s.volume) if len(solids) > 1 else solids[0]), hw, len(solids)


# ---- checks ---------------------------------------------------------------------------------------------------------------------------------
def decks():
    """his decks: #1 FL the Nov 17 print, #2 FR with the Nov 18 pilots"""
    return dict(deck_FL=_solid(REF / 'deck_FL_nov17.step'), deck_FR=_solid(V16 / 'step_export' / 'chassis_mid' / 'deck_FR.step'))


def his_pilots(dk):
    cache = HERE / 'cache_his_pilots.json'
    if cache.exists():
        return [tuple(p) for p in json.loads(cache.read_text())]
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from build123d import GeomType
    pts = set()
    for s in dk.values():
        for fc in s.faces():
            if fc.geom_type == GeomType.CYLINDER:
                cy = BRepAdaptor_Surface(fc.wrapped).Cylinder()
                d, loc = cy.Axis().Direction(), cy.Location()
                if abs(abs(d.Z()) - 1) < 1e-3 and abs(cy.Radius() - 1.4) < 0.05:
                    pts.add((round(loc.X(), 2), round(loc.Y(), 2)))
    cache.write_text(json.dumps(sorted(pts)))
    return sorted(pts)


def pods_map():
    """the pods' moving parts only (droop .. bump, the wheel's revolved envelope, plungers, springs), as chassis_mid.height_map without the
    old pedestal and lidar (which hid the rollers near the lidar); cached here"""
    cache = HERE / 'cache_pods_map.pkl'
    if cache.exists():
        return pickle.loads(cache.read_bytes())
    import chassis_mid as CM
    import pod_rx as R
    hm = F.HeightMap()
    env = R.wheel_envelope(R.wheel_unit())
    for a in [R.A_DROOP, 0.0, R.A_BUMP / 3, 2 * R.A_BUMP / 3, R.A_BUMP]:
        for i, (n, (st, mv)) in enumerate(CM.pods_placed(a).items()):
            hm.add_wheel(i, a, env)
            for k, s in mv.items():
                if not k.startswith(CM.WHEEL_PARTS):
                    hm.add_shape(s, 'moving')
            for k, s in st.items():
                if k.startswith(('plunger', 'spring')):
                    hm.add_shape(s, 'moving')
                elif a == 0.0 and k.startswith(CM.STAYS):
                    hm.add_shape(s, 'static')
    hm.finish()
    hm.h = None
    cache.write_bytes(pickle.dumps(hm))
    return hm


def surface_points(s, tol=0.4, density=1.0):
    vs, ts = s.tessellate(tol, 0.3)
    V = np.array([[q.X, q.Y, q.Z] for q in vs])
    T = np.array(ts, dtype=int).reshape(-1, 3)
    A, Bv, Cv = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
    area = 0.5 * np.linalg.norm(np.cross(Bv - A, Cv - A), axis=1)
    idx = np.repeat(np.arange(len(T)), np.maximum(1, np.ceil(area * density)).astype(int))
    rng = np.random.default_rng(2)
    r1, r2 = rng.random(len(idx)), rng.random(len(idx))
    sq = np.sqrt(r1)
    pts = (1 - sq)[:, None] * A[idx] + (sq * (1 - r2))[:, None] * Bv[idx] + (sq * r2)[:, None] * Cv[idx]
    return np.vstack([V, pts])


def wheel_check(items, hm):
    """per cell the items touch, their lowest z there against the map's required z (the pods' tops + 3 mm, every pose)"""
    worst = (np.inf, None, None)
    for k, s in items.items():
        P = surface_points(s)
        ij = np.floor(P[:, :2] - hm.ORG).astype(int)
        lo = {}
        for (i, j), z in zip(map(tuple, ij), P[:, 2]):
            lo[(i, j)] = min(z, lo.get((i, j), np.inf))
        for (i, j), z in lo.items():
            req = hm.req[i, j]
            if np.isfinite(req) and z - req < worst[0]:
                worst = (float(z - req), k, (round(hm.ORG + i + 0.5, 1), round(hm.ORG + j + 0.5, 1), round(float(z), 1), round(float(req), 1)))
    return worst


def ivol(a, c):
    r = a & c
    return 0.0 if r is None else float(r.volume)


def fov_check(tilt, solids):
    """1 deg rays of each field from its lens: blocked by the deck (inside the rim), the bumper or the given solids before the floor?"""
    from scipy.spatial import cKDTree
    R = cam_R(tilt)
    tree = cKDTree(np.vstack([surface_points(s, 0.5, 0.2) for s in solids]))
    out = {}
    for name, (hf, vf, (lx, ly)) in D435_FOV.items():
        o = to_r((lx, ly, 0.0), tilt)
        az, el = np.meshgrid(np.radians(np.arange(-hf / 2, hf / 2 + 0.01, 1.0)), np.radians(np.arange(-vf / 2, vf / 2 + 0.01, 1.0)))
        dc = np.stack([np.ones(az.size), np.tan(az.ravel()), np.tan(el.ravel())], 1)
        D = (dc / np.linalg.norm(dc, axis=1)[:, None]) @ R.T
        t = np.arange(1.0, 1500.0, 1.0)
        P = o[None, None, :] + D[:, None, :] * t[None, :, None]
        r = np.hypot(P[..., 0], P[..., 1])
        hit = ((P[..., 2] <= Z1) & (r <= R_RIM)) | ((r >= 229.5) & (r <= 232.5) & (P[..., 2] >= 40) & (P[..., 2] <= 80))
        hit_m = (tree.query(P[:, :120, :].reshape(-1, 3), distance_upper_bound=0.8)[0] < 0.8).reshape(len(D), 120)
        hit[:, :120] |= hit_m
        floor = P[..., 2] <= 0
        fh = np.where(hit.any(1), hit.argmax(1), 10 ** 6)
        ff = np.where(floor.any(1), floor.argmax(1), 10 ** 6)
        blocked = fh < ff
        ok = ~blocked & (ff < 10 ** 6)
        reach = r[np.arange(len(D))[ok], ff[ok]] - R_RIM
        out[name] = dict(blocked_pct=round(100.0 * blocked.mean(), 1), nearest_floor_beyond_rim_mm=round(float(reach.min()), 0) if ok.any() else None)
    return out


def driver(x, y, z0, z1=230.0, r=2.6):
    """a straight driver's shaft from a vertical screw's head up"""
    return cyl(r, z1 - z0, (x, y, (z0 + z1) / 2))


def checks(tilt, base, ring, nb, nr, cam, lid, plg, board, sts, dk):
    rep = dict(tilt_deg=tilt, solids=dict(base=nb, ring=nr), volume_cm3=dict(base=round(base.volume / 1000, 1), ring=round(ring.volume / 1000, 1)))
    pil = his_pilots(dk)
    rep['deck_screws_on_his_pilots'] = {k: bool(min(math.hypot(x - a, y - c) for a, c in pil) < 0.3) for k, (x, y) in SCREWS.items()}
    fixed = {k: _solid(V16 / 'step_export' / 'chassis_mid' / f'{k}.step') for k in FIXED}
    movers = dict(base=base, ring=ring, camera=cam, plug=plg, imu=board, **sts)
    inter = {}
    others = dict(fixed, lidar=lid, **dk)
    for nm, o in movers.items():
        for k, s in others.items():
            v = ivol(o, s)
            if v > 0.05:
                inter[f'{nm}~{k}'] = round(v, 2)
    pairs = [('base', 'ring'), ('base', 'camera'), ('base', 'imu'), ('ring', 'camera'), ('ring', 'imu'), ('camera', 'imu')]
    for a, c in pairs:
        v = ivol(movers[a], movers[c])
        if v > 0.05:
            inter[f'{a}~{c}'] = round(v, 2)
    rep['interference_mm3'] = inter
    rep['nearest_mm'] = {f'{a}~{k}': round(movers[a].distance_to(s), 1) for a in ('base', 'ring', 'camera', 'imu') for k, s in fixed.items()}
    rep['nearest_mm'].update(base_ring=round(base.distance_to(ring), 2), ring_lidar=round(ring.distance_to(lid), 2))
    # every deck screw: a straight driver from its head up, clear of the base (all of them go in before the ring and the camera); the rear
    # right one also with the ring and lidar on
    acc = {}
    for k, (x, y) in SCREWS.items():
        d = driver(x, y, Z1 + FLANGE_T + 0.05)
        v = ivol(d, base)
        if k == 'rear_R':
            v += ivol(d, ring) + ivol(d, lid)
        acc[k] = round(v, 2)
    rep['deck_screw_driver_clash_mm3'] = acc
    hm = pods_map()
    w = wheel_check(dict(base=base, ring=ring, camera=cam, plug=plg, imu=board), hm)
    rep['wheels_worst_margin_mm'] = dict(margin=round(w[0], 1), item=w[1], at_xyz_req=w[2])

    def rmax(s):
        P = surface_points(s, 0.4, 0.1)
        return round(float(np.max(np.hypot(P[:, 0], P[:, 1]))), 1)
    rep['max_radius_mm'] = dict(camera=rmax(cam), plug=rmax(plg), base=rmax(base), rim=R_RIM)
    P = surface_points(base, 0.4, 0.1)
    out_l = np.hypot(P[:, 0] - LX, P[:, 1]) > F.LIDAR['d'] / 2 + 0.5
    rep['top_z_outside_lidar_mm'] = dict(base=round(float(P[out_l, 2].max()), 1), camera=round(float(cam.bounding_box().max.Z), 1),
                                         imu=round(float(board.bounding_box().max.Z), 1), scan_plane=F.LIDAR['plane'])
    # the flange's underside: over deck, not over an opening (mm2 of it with no deck under it)
    foot = base & box(0, 400, -300, 300, Z1, Z1 + 0.4)
    under = None
    for s in dk.values():
        sl = s & box(0, 400, -300, 300, Z1 - 0.4, Z1)
        if sl is not None:
            sl = sl.moved(b.Location((0, 0, 0.4)))
            under = sl if under is None else under + sl
    rep['flange_off_deck_mm2'] = round((foot.volume - ivol(foot, under)) / 0.4, 1) if foot is not None else None
    rep['fov'] = fov_check(tilt, [base])
    rep['bed'] = {}
    for nm, s, up in (('base', base, '+z'), ('ring', ring, '-z')):
        f = PB.bed_fit(s, up)
        rep['bed'][nm] = dict(fits=f.get('fits'), best=f.get('best'), height=round(f.get('height', 0), 1))
    return rep


# ---- pictures -------------------------------------------------------------------------------------------------------------------------------
def view(toward_viewer):
    d = np.asarray(toward_viewer, float)
    d /= np.linalg.norm(d)
    r = np.cross([0, 0, 1.0], d)
    r /= np.linalg.norm(r)
    return np.array([r, np.cross(d, r), d])


VIEWS = dict(top=np.array([[0, -1.0, 0], [1.0, 0, 0], [0, 0, 1.0]]),        # front up, the robot's left on the left
             side=np.array([[1.0, 0, 0], [0, 0, 1.0], [0, -1.0, 0]]),       # from the right, front to the right
             iso=view((1.0, -0.9, 0.9)), iso_rear=view((-1.0, 0.8, 0.9)))


def render(items, colours, out, Rm, title):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    light = np.array([0.35, -0.75, 0.55])
    light /= np.linalg.norm(light)
    polys, cols, depth = [], [], []
    for k, s in items.items():
        v, t = s.tessellate(0.3, 0.3)
        V = np.array([[q.X, q.Y, q.Z] for q in v]) @ Rm.T
        for tri in np.array(t, dtype=int).reshape(-1, 3):
            P3 = V[tri]
            nrm = np.cross(P3[1] - P3[0], P3[2] - P3[0])
            ln = np.linalg.norm(nrm)
            if ln < 1e-9:
                continue
            shade = 0.45 + 0.55 * abs(np.dot(nrm / ln, Rm @ light))
            polys.append(P3[:, :2])
            cols.append(np.clip(np.array(colours[k]) * shade, 0, 1))
            depth.append(P3[:, 2].mean())
    order = np.argsort(depth)
    fig, ax = plt.subplots(figsize=(12, 9))
    ax.add_collection(PolyCollection([polys[i] for i in order], facecolors=[cols[i] for i in order], edgecolors='none'))
    ax.autoscale_view()
    ax.set_aspect('equal')
    ax.set_title(title)
    ax.axis('off')
    fig.savefig(out, dpi=110, bbox_inches='tight')
    plt.close(fig)


def run(tilt):
    base, hw_b, nb = build_base(tilt)
    ring, hw_r, nr = build_ring()
    cam, lid, plg, board, sts, dk = d435(tilt), lidar(), plug(tilt), imu(), standoffs(), decks()
    screws = {f"{h['name']}_{i}": H.solid(h) for i, h in enumerate(hw_b + hw_r)}
    write_part(base, PAL.ORANGE, HERE / f'base_tilt{tilt:.0f}.step', f'mount_base_tilt{tilt:.0f}')
    write_part(ring, PAL.ORANGE, HERE / 'ring.step', 'mount_lidar_ring')
    fixed = {k: _solid(V16 / 'step_export' / 'chassis_mid' / f'{k}.step') for k in FIXED}
    mag, brass = (1.0, 0.0, 1.0), (0.85, 0.7, 0.3)
    parts = dict(base=(base, PAL.ORANGE), ring=(ring, PAL.ORANGE), rplidar_a2=(lid, (0.12, 0.12, 0.12)), d435=(cam, (0.75, 0.75, 0.78)),
                 usb_c_plug=(plg, (0.2, 0.2, 0.2)), imu_bno085=(board, (0.5, 0.2, 0.6)))
    parts.update({k: (s, brass) for k, s in sts.items()})
    parts.update({k: (s, mag) for k, s in screws.items()})
    parts.update({k: (s, (0.86, 0.86, 0.82)) for k, s in dk.items()})
    parts.update({k: (s, PAL.DARK_GRAY) for k, s in fixed.items()})
    write_step(parts, HERE / f'assembly_tilt{tilt:.0f}.step', f'lidar_d435_imu_mount_tilt{tilt:.0f}')
    rep = checks(tilt, base, ring, nb, nr, cam, lid, plg, board, sts, dk)
    (HERE / f'checks_tilt{tilt:.0f}.json').write_text(json.dumps(rep, indent=1))
    cols = {k: v[1] for k, v in parts.items()}
    items = {k: v[0] for k, v in parts.items()}
    near = {k: s for k, s in items.items() if not k.startswith(('deck', 'support'))}
    render(items, cols, HERE / f'iso_tilt{tilt:.0f}.png', VIEWS['iso'], f'lidar + D435 + IMU mount, tilt {tilt:.0f} deg, on his decks')
    render(items, cols, HERE / f'iso_rear_tilt{tilt:.0f}.png', VIEWS['iso_rear'], f'from the rear left (IMU on deck #1), tilt {tilt:.0f} deg')
    render({k: s for k, s in items.items() if not k.startswith('support')}, cols, HERE / f'top_tilt{tilt:.0f}.png', VIEWS['top'],
           f'top, front up (tilt {tilt:.0f} deg)')
    render(near, cols, HERE / f'side_tilt{tilt:.0f}.png', VIEWS['side'], f'from the right, front to the right (tilt {tilt:.0f} deg)')
    bare = {k: s for k, s in near.items() if k not in ('rplidar_a2', 'ring') and not k.startswith(('bolt_lidar', 'bolt_ring'))}
    render(bare, cols, HERE / f'base_only_tilt{tilt:.0f}.png', VIEWS['iso'], f'the base, ring and lidar off (tilt {tilt:.0f} deg)')
    return rep


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--tilt', type=float, default=15.0)
    ap.add_argument('--all', action='store_true')
    a = ap.parse_args()
    for t in ((10.0, 15.0, 20.0) if a.all else (a.tilt,)):
        print(json.dumps(run(t), indent=1))
