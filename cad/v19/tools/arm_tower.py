"""v18 (Dec 6, Fernando: "design a brand new arm riser from scratch ... rigidly and solidly mount the RealSense in its current pose; put
the arm as low as possible but still above the RealSense; as few parts as you can; flat-ish on one side, clampable to a table ... one part to
hold the arm, one part to bolt the camera onto which then bolts onto the main structure"; his answers: the arm keeps its plan place over the
camera, two parts, the bottom flat (the camera overhangs a table's edge), the structure's screws thread into floor 2).

Two printed parts and three layers of screws, each with one job:
  riser_arm (the tower): one print, upside down on its top. A plate the SO-101's base stands in (its ribs in slots to z BASE_Z) over two side walls, a rear wall
      and four outboard columns, all down to one flat bottom on floor 2's top (z 186.5): the module stands flat on a table (the camera
      overhangs the edge). Under the plate, a nest for the camera bracket and a pocket round the camera (1 mm off its body).
  bracket_d435_riser (the camera bracket): one print, on its top. Its front face is the camera's back (the camera's two M3 pull it flat on
      it); its flat top face bears on the nest's roof and its back face on the nest's back wall: those faces fix the camera's 30 deg and its
      place; its sides run between the nest's sides.
  1. arm -> tower: four M3 pan heads (x 25 at the rear pair, x 24 at the front pair) (Dec 6, Fernando: M3, not the kit's M4) down through the base's bosses (the Ø6.5 head bears on
     the boss's countersink cone; its bore below is Ø6.07, too wide for an M3 flat head) into Ø2.9 pilots from the slot floor (z BASE_Z): 8.9 / 7.9 mm of thread.
     The base is located by its own underside (Dec 6, Fernando: "alignment features so robot base fits precisely"): the plate's top is
     BASE_LIFT above the base's seat and every rib and boss under the base drops into its own slot (+0.2 a side) down to the seat (z
     BASE_Z), which fixes x, y and yaw; the slots are narrow recesses in the print's bed face (short bridges).
  2. camera -> bracket -> tower: the camera's two M3 x 8 through the bracket's front (driven along tunnels from its back, on the bench);
     four M3 x 14 flat heads down through the plate's top (countersunk flush, under the arm's base) into the bracket.
  3. tower -> floor 2: six M3 x 35 from the tower's top (counterbored) the whole height down into floor 2's 10 mm plate (Ø2.9, 8.5 mm of
     thread): four in the columns outside the base, two at the rear behind it, each with a straight driver path with the arm on.
Order: camera on bracket; bracket into the tower (upside down on the bench); the arm on the tower; the module onto the robot (six screws).
The front fins' floor screws are their own; the plate overhangs them, with a Ø7.5 hole over each (Dec 12): with the arm at 'high' they
are driven from above with the module on, so floor 2 comes off with everything on it.
Nominal CAD; nothing printed or load-tested.
"""
import math
import sys
from pathlib import Path

import numpy as np
import build123d as b
from shapely import union_all
from shapely.geometry import Point, Polygon, box as sbox

sys.path.insert(0, str(Path(__file__).resolve().parent))
import base as B                                                       # noqa: E402
import hardware as H                                                   # noqa: E402
import pod as P                                                        # noqa: E402
import wheel_motor as W                                                # noqa: E402
import d435_riser as D                                                 # noqa: E402
from dims import M3_PILOT, M3_CLR                                      # noqa: E402

box, cyl = P.box, W.cyl
Z_FLOOR = D.Z_FLOOR[1]                                                 # floor 2's top (186.5): the module's flat bottom
BASE_Z_V17 = 222.1                                                     # where v10's adapter put the SO-101's base
BASE_Z = 216.0                                                         # the SO-101's base stands here: the camera's top (its model 208.6, its
                                                                       # 25 mm box 210.1 at x 186) + 1 mm + a 4.9 mm roof
ARM_DZ = BASE_Z - BASE_Z_V17                                           # -6.1: the whole arm drops this much (arm_pose.MOUNT_DZ)
BASE_HOLES = ((125.8, 31.8), (125.8, -31.8), (195.5, 27.8), (195.5, -27.8))   # the base's four Ø5 teardrop holes (official model)
BASE_SCREW_L = {125.8: 25.0, 195.5: 24.0}                             # Dec 6: M3 pan heads (were the kit's M4 flat heads), per hole x: the
                                                                       # front pair shorter: its tip (z 208.1) stays in the plate over the camera's pocket
BASE_HEAD_Z = BASE_Z + 16.1                                            # the pan head's bearing face on the boss's cone (clear of the official
                                                                       # model's cone from here up; at +15.2 it sat 5.6 mm3 in it)
BASE_ISLAND_R = 3.2                                                    # the rear pair sit in gaps of their ribs: the slot is filled round
                                                                       # them (no 0.3 mm plate island round the pilot)
BASE_LIFT = 2.2                                                        # the plate's top above the base's seat (its ribs stand 2.45)
BASE_SLOT_CLR = 0.2                                                    # each rib/boss slot this much wider a side
BASE_UNDERSIDE = Path(__file__).resolve().parent.parent / 'reference' / 'so101_base_underside.json'   # the ribs' plan (official model)
PLATE_TOP = BASE_Z + BASE_LIFT
TOWER = dict(x=(102.0, 206.0), half_w=56.0, under=205.0, r_plan=6.0,   # the plate: plan (the base: x 117.6..204.6, y +-55.5), underside
             wall=(47.0, 56.0), wall_x1=174.0, rear=(102.0, 116.0),    # side walls (|y|, to x wall_x1: the plug passes in front), rear wall (x)
             cols=((134.0, 62.0), (166.0, 62.0)), col_r=5.5,           # columns (x, |y|) outside the base, tied to the walls
             rear_screws=((110.5, 30.0), (110.5, -30.0)),              # the rear pair, through the plate's strip behind the base
             cb=(7.2, 3.0), screw_l=35.0,                              # counterbores for the floor screws' heads; M3 x 35
             cam_clr=1.0, plug_clr=1.0)
BRACKET = dict(x0=158.0, z0=189.0, top=211.0, half_w=45.5, clr=0.2,    # back face x, bottom, top (the nest's roof), half width; the nest's
             front_t=4.0, tunnel_d=7.6,                                # clearance; the camera screws' plate (along the view) and head tunnels
             screws=((165.0, 33.0), (165.0, -33.0), (176.0, 33.0), (176.0, -33.0)), screw_l=14.0)   # the four M3 x 14 down into it
# Dec 12 (Fernando: "tweak the arm mount so I can access the fasteners that attach the top deck to the front fins. I want to be able to
# take out the top deck with everything attached to it"): the plate overhangs the front fins' four floor screws (x 194 / 202, y +-49 /
# +-55); a hole through it over each, wide enough for the M3 pan head (Ø6.5) to come out with the driver. Nothing else is over them: the
# SO-101's base, the camera, its bracket, plug and lead clear a Ø9 column; the arm's links do only at stow (at 'high', 'predrop' and
# 'drop' all four columns are clear: move the arm to 'high' first)
FIN_ACCESS_D = 7.5
LEAD_Y = 72.5                                                         # the camera lead runs back outside the columns at y -LEAD_Y
LEAD_END_X = TOWER['x'][0]


def cam_back_x(z):
    """x of the camera's back face (its 25 mm box) at robot height z"""
    c, tilt, _ = D.POSE
    t = math.radians(tilt)
    p0 = D.to_r((-12.5, 0.0, 0.0))                                     # a point on the back face; the face rises at 90 - tilt deg
    return float(p0[0] + (z - p0[2]) * math.tan(t))


def plan_rounded(g, r):
    return g.buffer(-r, 16).buffer(r, 16)


def tower_plan():
    """the tower's footprint on floor 2 (and its plan for the holders' keep-out)"""
    T = TOWER
    plate = plan_rounded(sbox(T['x'][0], -T['half_w'], T['x'][1], T['half_w']), T['r_plan'])
    cols = [Point(x, s * y).buffer(T['col_r'], 32) for x, y in T['cols'] for s in (1, -1)]
    ties = [sbox(x - T['col_r'], min(s * T['wall'][1], s * y), x + T['col_r'], max(s * T['wall'][1], s * y)) for x, y in T['cols'] for s in (1, -1)]
    return union_all([plate] + cols + ties).buffer(2.0, 16).buffer(-2.0, 16)


def floor_screws():
    T = TOWER
    return [(x, s * y) for x, y in T['cols'] for s in (1, -1)] + list(T['rear_screws'])


def fin_access_pts():
    """Dec 12: the front fins' floor-2 screws (fins.floor_pts) under the tower's plan: an access hole through the plate over each"""
    import fins as F
    tp = tower_plan()
    pts = [p for _, kind, side in F.FINS for p in F.floor_pts(kind, side)]
    return [(float(x), float(y)) for x, y in pts if tp.buffer(FIN_ACCESS_D / 2).contains(Point(x, y))]


def bracket_profile():
    """the bracket's side profile (x, z): back face, bottom, the camera's back face, the flat top"""
    K = BRACKET
    return Polygon([(K['x0'], K['z0']), (cam_back_x(K['z0']), K['z0']), (cam_back_x(K['top']), K['top']), (K['x0'], K['top'])])


def xz_solid(poly, y0, y1):
    pts = list(poly.exterior.coords)[:-1]
    return b.extrude(b.Plane.XZ * b.Polygon(*pts, align=None), amount=(y1 - y0) / 2, both=True).moved(b.Location((0, (y0 + y1) / 2, 0)))


def build_mount():
    """the camera, its bracket, the plug and lead, their screws (the same keys d435_riser.build_mount gave, so check_mount reads them)"""
    K = BRACKET
    c, tilt, _ = D.POSE
    camera = D.d435_real(D.cam_loc())
    view = D.cam_R(tilt, 0)[:, 0]
    br = xz_solid(bracket_profile(), -K['half_w'], K['half_w'])
    br = br - D.cam_box(-12.5, 12.5, -45.0, 45.0, -12.5, 12.5)
    hw = []
    for yc in (-22.5, 22.5):                                           # the camera's two rear M3 (vendor: 45 apart, depth VERIFY): Ø3.4
        p = D.to_r((-12.5, yc, 0.0))                                   # through the front plate, a head tunnel from the bracket's back
        br = br - b.Solid.make_cylinder(M3_CLR / 2, K['front_t'] + 2.0, b.Plane(origin=tuple(p - view * (K['front_t'] + 1.0)), z_dir=tuple(view)))
        br = br - b.Solid.make_cylinder(K['tunnel_d'] / 2, 60.0, b.Plane(origin=tuple(p - view * K['front_t']), z_dir=tuple(-view)))
        hw.append(H.pan(tuple(p - view * K['front_t']), tuple(view), 8.0, 'bolt_d435_camera'))
    for x, y in K['screws']:                                           # down from the tower's top into the bracket (Ø2.9)
        br = br - cyl(M3_PILOT / 2, K['top'] - (BASE_Z - K['screw_l']) + 2.0, (x, y, (K['top'] + BASE_Z - K['screw_l'] - 2.0) / 2))
        hw.append(dict(kind='flat', size=3.0, L=K['screw_l'], p=(x, y, BASE_Z), d=(0.0, 0.0, -1.0), name='bolt_d435_seat'))
    br = round_edges(br, 1.0, keep_z=(K['top'],))
    # the plug: straight USB-C out of the camera's -y end (3.25 from its back face, the vendor model's port); the lead on along -y, a sharp
    # 90 deg bend back (-x), then back outside the tower's columns to its rear
    Q = D.PLUG
    xc = -12.5 + Q['from_back']
    plug = D.cam_box(xc - Q['deep'] / 2, xc + Q['deep'] / 2, -45.0 - Q['l'], -45.0, -Q['across'] / 2, Q['across'] / 2)
    a = D.to_r((xc, -45.0 - Q['l'], 0.0))
    rl = Q['lead_d'] / 2
    route = [a, a + (0, -2.0, 0), a + (-rl - 2.25, -2.0 - rl - 2.25, 0), (150.0, -LEAD_Y, a[2]), (LEAD_END_X, -LEAD_Y, a[2])]
    lead = None
    for p0, p1 in zip(route[:-1], route[1:]):
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        seg = b.Solid.make_cylinder(rl, float(np.linalg.norm(p1 - p0)), b.Plane(origin=tuple(p0), z_dir=tuple((p1 - p0) / np.linalg.norm(p1 - p0))))
        seg = seg + b.Solid.make_sphere(rl).moved(b.Location(tuple(p1)))
        lead = seg if lead is None else lead + seg
    plug = plug + lead
    return dict(camera=camera, cradle=br, plug=plug, lead=lead, hw=hw, rounded=True, route=route)


def round_edges(s, r, keep_z=()):
    """round a part's edges (each on its own: the ones that will not round are left), except those lying in the planes z in keep_z"""
    import pod_lean as PL
    es = [e for e in s.edges() if not any(all(abs(e.position_at(t).Z - z) < 1e-3 for t in (0, 0.5, 1)) for z in keep_z)]
    out, _ = PL.round_edges_each(s, es, r)
    return out


def base_slots():
    """Dec 6: the plan of the slots the base's underside ribs and bosses drop into (reference/so101_base_underside.json, + BASE_SLOT_CLR)"""
    import json
    polys = [Polygon(p) for p in json.loads(BASE_UNDERSIDE.read_text())['polygons']]
    g = union_all(polys).buffer(BASE_SLOT_CLR, 8, join_style=2).buffer(-0.3, 8).buffer(0.3, 8)
    isl = [Point(x, y).buffer(BASE_ISLAND_R, 32) for x, y in BASE_HOLES]   # rear pair: in their ribs' gaps; front pair: on a 4.5 mm ridge
                                                                          # between two slots (0.8 mm walls round the pilot)
    return union_all([g] + isl)


def build_tower(mount):
    """the tower (riser_arm) and its screws: the floor screws and the SO-101's base screws"""
    T, K = TOWER, BRACKET
    x0, x1 = T['x']
    hw_ = T['half_w']
    plate = B.prism(plan_rounded(sbox(x0, -hw_, x1, hw_), T['r_plan']), T['under'], PLATE_TOP)
    walls = [box(x0, T['wall_x1'], *sorted((s * T['wall'][0], s * T['wall'][1])), Z_FLOOR, T['under'] + 0.01) for s in (1, -1)]
    rear = box(*T['rear'], -hw_, hw_, Z_FLOOR, T['under'] + 0.01)
    t = plate + rear + walls[0] + walls[1]
    for x, y in T['cols']:                                             # the columns, tied to the walls, the plate's height
        for s in (1, -1):
            t = t + cyl(T['col_r'], PLATE_TOP - Z_FLOOR, (x, s * y, (PLATE_TOP + Z_FLOOR) / 2))
            t = t + box(x - T['col_r'], x + T['col_r'], *sorted((s * (T['wall'][1] - 0.5), s * y)), Z_FLOOR, PLATE_TOP)
    # under the plate: the bracket's nest (its outline + clr up to the roof) and the pocket round the camera, its plug and lead
    nest = xz_solid(bracket_profile().buffer(K['clr'], join_style=2), -K['half_w'] - K['clr'], K['half_w'] + K['clr'])
    t = t - nest
    t = t - D.cam_box(-12.5 - T['cam_clr'], 12.5 + T['cam_clr'] + 20.0, -45.0 - T['cam_clr'], 45.0 + T['cam_clr'], -12.5 - T['cam_clr'] - 20.0,
                      12.5 + T['cam_clr'])
    pq = D.PLUG
    xc = -12.5 + pq['from_back']
    c_ = T['plug_clr']
    t = t - D.cam_box(xc - pq['deep'] / 2 - c_, xc + pq['deep'] / 2 + c_, -45.0 - pq['l'] - 4.0, -40.0, -pq['across'] / 2 - c_, pq['across'] / 2 + c_)
    hw = []
    zh = BASE_Z - T['cb'][1]                                           # the floor screws' heads' seat
    for x, y in floor_screws():
        t = t - cyl(M3_CLR / 2, BASE_Z - Z_FLOOR + 1.0, (x, y, (BASE_Z + Z_FLOOR) / 2))
        t = t - cyl(T['cb'][0] / 2, PLATE_TOP - zh + 0.5, (x, y, zh + (PLATE_TOP - zh + 0.5) / 2))
        hw.append(H.pan((x, y, zh), (0, 0, -1), T['screw_l'], 'bolt_riser_floor'))
    t = t - B.prism(base_slots(), BASE_Z, PLATE_TOP + 1.0)              # Dec 6: the base's locating slots
    for x, y in fin_access_pts():                                      # Dec 12: the driver (and the head) down to the fins' floor screws
        t = t - cyl(FIN_ACCESS_D / 2, PLATE_TOP - Z_FLOOR + 2.0, (x, y, (PLATE_TOP + Z_FLOOR) / 2))
    for x, y in BASE_HOLES:                                            # the SO-101's base: M3 x 25 pan heads into Ø2.9 pilots (hardware.relieve keeps 10 mm)
        t = t - cyl(M3_PILOT / 2, BASE_Z - T['under'] + 2.0, (x, y, (BASE_Z + T['under']) / 2))
        hw.append(H.pan((x, y, BASE_HEAD_Z), (0, 0, -1), BASE_SCREW_L[x], 'bolt_so101_base'))
    for r in mount['hw']:                                              # the bracket's screws: countersunk flush in the plate's top
        if r['name'] != 'bolt_d435_seat':
            continue
        x, y, _ = r['p']
        r0, r1 = H.FLAT_HEAD[3.0] / 2 + 0.25, M3_CLR / 2
        t = t - b.Solid.make_cone(r0, r1, r0 - r1, b.Plane(origin=(x, y, BASE_Z), z_dir=(0, 0, -1))) - cyl(r0, PLATE_TOP - BASE_Z + 1.0, (x, y, (BASE_Z + PLATE_TOP + 1.0) / 2 - 0.01))
        t = t - cyl(r1, BASE_Z - K['top'] + 1.0, (x, y, (BASE_Z + K['top']) / 2))
    return t, hw


def build():
    """{'riser_arm': tower}, {} (vendor), hw (the tower's), mount (camera, bracket, plug: d435_riser.build_mount's keys)"""
    mount = build_mount()
    tower, hw = build_tower(mount)
    return dict(riser_arm=tower), {}, hw, mount
