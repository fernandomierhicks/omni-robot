"""cad/v18 MID-DECK base (PROPOSAL, Nov 14 2026, Fernando): the floor deck at z 80..100, above the pods' pivots (z 70) and under their
spring towers; the pods (pod_mid.py) hang under it, bolted up from below; the towers, the fins (fins.py), the lidar pedestal and the bumper
hang on it; the battery hangs under its centre. build123d + shapely, STEP review only; nothing printed.

    C:/Users/ferna/.venvs/omni-robot-sim/Scripts/python.exe -B chassis_mid.py [study|build|check|render|export|all]

 * Layout F (base.py): rolling lines tangent to r 154, wheels slid 20 mm (v14's wheel positions: kinematics, front gap, arm reach unchanged).
   Robot frame: origin on the floor under the centre, x forward, y left, z up.
 * The deck: a disc 20 mm deep in four quadrant pieces (one pod each; each fits the 256 bed), joined by dovetail half-laps across the seams;
   less each pod's opening (everything of the pod above the deck's underside, every pose, + pod_mid.CLR) and lightening pockets where nothing
   bears. The seams cross at SEAM_O, off the centre: the spine fin runs along y 0 and its screws must not land on a seam.
 * The fins (fins.py): their lower edges generated from a height map of everything on the deck; feet screwed up from below.
 * The battery (Nov 14 review): under the deck's centre, along x, its top against the deck's underside: four printed corner clips (an M3 up
   into the deck each) locate it, two straps through slots in the deck hold it up; the XT90 end toward the rear, the mated pair under the
   deck behind it, the board's lead up through LEAD_HOLE. Out: strap open, XT90 unplugged, the pack drops out downward (the pods' way).
 * Service stand (Nov 14 review): four pads on the deck's underside where nothing hangs or drops (STAND), each with a Ø8.4 socket for a peg;
   the stand height that lets a pod drop clear under the bumper is in the checks.
 * The bumper: four 3 mm quarters (z 40..80) hung on tabs under the deck's rim (an M3 up into the deck each).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
import build123d as b
from shapely import affinity, union_all
from shapely.geometry import Point, Polygon, box as sbox

TOOLS = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS))
import base as B                                                       # noqa: E402
import fins as F                                                       # noqa: E402
import pod_mid as PM                                                   # noqa: E402
import pod_rx as R                                                     # noqa: E402
import hardware as H                                                   # noqa: E402
import wheel_motor as W                                                # noqa: E402
from dims import M3_CLR, M3_PILOT, M3_SHORT_PILOT, M3_LONG_PILOT, M3_RELIEF_D, M3_THREAD_MAX, R_WHEEL   # noqa: E402
import palette as PAL                                                  # noqa: E402
import print_beds as PB                                                # noqa: E402
from step_colour import write_part, write_step, unlink_retry   # noqa: E402

VAL = W.ROOT / 'validation' / 'chassis_mid'
OUT = W.ROOT / 'step_export' / 'chassis_mid'
Z0, Z1 = PM.DECK_Z[0] + R_WHEEL, PM.DECK_Z[1] + R_WHEEL               # 80, 100
assert (Z0, Z1) == (F.Z0, F.Z1), 'fins.Z0 / Z1 must be the deck (pod_mid.DECK_Z + R_WHEEL)'
ZL = (Z0 + Z1) / 2                 # the half-lap line
CLR = PM.CLR
JOINT_GAP, SEAM_KEEP = 0.0, 22.0   # quadrant seams; no pocket within SEAM_KEEP of a seam (the laps go there). Nov 15 evening (Fernando): the
                                   # pieces meet along the seams (was a 0.2 gap), so their walls bear on each other and stiffen the deck; only
                                   # the dovetail sockets keep a clearance (TAB['clr'])
SEAM_O = (6.0, -10.0)              # the seams cross here, not at the centre: the spine fin (y 0) and the side fins' screws stay off them
SEAM_SCREW_KEEP = 7.0              # no screw this close to a seam line (its counterbore would straddle two pieces)
FLOOR2_R_MAX = 208.0               # Dec 6, later: a fin's floor screw inside this radius of floor 2 (r 218: its head 6 mm in from the edge)
# the joints: dovetail half-laps across each seam. On every seam one piece is the LOWER one: its bottom half runs across the seam as a
# dovetail tab into a socket in the other piece's bottom half, whose top half covers it; 2 x M3 x 16 down through the top half into the tab.
# FL and RR are the lower pieces on all their seams, RL and FR drop onto them: the deck goes together from above
SEAMS = [(90.0, 'FL', 'RL'), (180.0, 'RR', 'RL'), (270.0, 'RR', 'FR'), (0.0, 'FL', 'FR')]    # (seam angle, lower piece, upper piece)
LAP_R = (45.0, 100.0, 155.0, 205.0)   # nominal radii of the laps on each seam (moved up to +-30 to land on solid deck). Nov 15 evening: 4 per seam
                                   # where the deck has room (was 3), the tabs 20 deep (was 14; 13 since Nov 16, the bed); 2 screws each, a flush hex recess for an optional
                                   # nut under each (the Ø2.8 pilot stays, so the screw still threads without one)
TAB = dict(neck=8.0, flare=11.0, depth=13.0, root=1.0, clr=0.05, r=0.5)   # half widths at the seam / at the far end, depth past the seam.
                                   # clr: the socket's clearance per face; Nov 17 (Fernando): 0.05 (was 0.1), the best fit on the printed
                                   # dovetail coupon (coupon_dovetail.py). r: Nov 17 (Fernando: a very small fillet on the outside sharp
                                   # corners so they slide in better): R0.5 on the tab's far corners and on the socket's two lips at the seam
                                   # Nov 16: depth 20 -> 13 so deck_FL and deck_RR (the lower pieces on both their seams: tabs past two
                                   # edges) fit the 256 bed with its 2 mm margin (FL was 243 x 258.6); 4 laps now fit on every seam
LAP_GAP = 6.0                      # two tabs on one seam at least this far apart
LAP_HOLE_KEEP = 3.0                # Dec 6: a tab (+ its clearance) this far off every hole through the deck that is not its own (the lead holes)
# Nov 15 evening (Fernando, "B"): a flush four-arm key over the seams' crossing, set 6 mm into the deck's top: its arms run along the diagonals
# into the four pieces and flare like dovetails, so the pieces cannot pull apart at the crossing; one M3 x 16 down through each arm into its piece
KEY = dict(depth=6.0, r0=6.0, r1=22.0, neck=4.0, flare=7.0, hub_r=8.0, screw_r=14.0, clr=0.05, keep=3.0)   # clr as TAB's (Nov 17, the coupon)
# Nov 15 evening (Fernando, "A"): no lightening pockets (at 15 % infill a closed deck costs little and is far stiffer); a few larger openings for
# access, zip ties and leads instead: up to WINDOW['n'] rounded slots per piece where the old pockets could go
WINDOW = dict(w=25.0, l=50.0, n=3, sep=55.0, step=3.0)
LAP_SEAT_KEEP = 1.0                # Nov 15: a tab (+ its clearance) this far off every pod's seat under the deck (the beams' and hangers' tops)
DECK_MARK = dict(size=16.0, keep=5.0)   # Nov 15 (Fernando): each deck piece's number (1 FL, 2 FR, 3 RL, 4 RR) engraved in its top, reading with the
                                   # robot's front up; this far from any hole, pocket, seat or edge
LAP_SCREW_L, LAP_SCREW_DU = 16.0, 4.5
LAP_PILOT = M3_SHORT_PILOT          # Dec 1 (Fernando's rule): the lap screw's 8.9 mm of thread in the lower piece's tab: Ø2.85
RIM_KEEP, OPEN_KEEP, SCREW_KEEP, SEAT_KEEP = 12.0, 10.0, 8.0, 3.0      # solid deck kept: rim band, round each opening, round screws, round seats
HUB_KEEP, POCKET_MIN, POCKET_R, FILLET = 30.0, 400.0, 6.0, 8.0
FOOT_KEEP = 3.0                    # solid deck round each fin's foot
FIN_DRIVER_R = 4.0                 # v17: a fin screw's straight driver (Ø6) + 1 clear of the pods' swept moving parts (plan)
SLIVER_W = 14.0                    # Nov 14 (Fernando): strips narrower than this held at one end only (cantilevers that add no stiffness) go
BUMPER_T, BUMPER_Z = 3.0, (40.0, 80.0)   # Nov 14 (Fernando): its top at the deck's underside, tabs under it
# the bumper's attachment: tabs from the quarter's top inward under the deck's rim, each with an M3 x 16 pan head up through it (Ø3.4,
# counterbored in its underside) into a Ø2.9 pilot through the deck. A 45 deg gusset under each tab; the quarter prints upside down.
# Dec 1 (Fernando: "bumper screws are not reachable, they collide with bumper"): the screw sat at r 222.5, right over the gusset (r 221.5 ..
# the wall), so no driver reached its head from below. The tab now reaches in to r 209 and the screw sits at r 214.5: a straight driver
# (BTAB_DRIVER) passes 3.7 inside the gusset's root; the brackets' joins to the wall filleted (BTAB_FILLET)
# Dec 1 later (Fernando: "make the bumpers flush with the main OD ... no need for them to be wider than the white panels"): the wall's outside
# on the deck's edge (bumper_rb: r_deck - BUMPER_T; it was r_deck + 0.5 inside, Ø465 overall, now Ø458); the tabs moved in 3.5 with it (r_in
# 209 -> 205.5, screw 214.5 -> 211: the driver's gap to the gusset unchanged)
BTAB = dict(r_in=205.5, w=14.0, t=6.0, gusset=8.0, screw_r=211.0, screw_L=16.0, per_quarter=3, end_keep=6.0, min_sep=15.0, step=0.5)
# Dec 1 later (Fernando: "features at the edges so they join seamlessly and appear as a full circle"): a shiplap at every seam, L of arc
# (mid wall) centred on the seam: the quarter clockwise of it carries the outer half on, the other the inner half back under it; gap the
# hairline left at each lap's tip (the only visible seam: outside at +L/2, inside at -L/2), clr between the two halves (each 1.4 thick)
BUMPER_LAP = dict(L=16.0, gap=0.2, clr=0.2)
BUMPER_POD_CLR = 0.5               # Dec 1 later: the flush wall's inside pocketed this far off what of the pods reaches it (the outer hangers,
                                   # r 226.7, and their pivot bolts' heads): full height, so a pod still drops out with the bumper on


def bumper_rb(r_deck):
    """the bumper wall's inside radius: its outside flush with the deck's edge (Dec 1 later)"""
    return r_deck - BUMPER_T


TAB_BAND_R = 216.0                 # Dec 1: the bumper tabs' band as it was (r_in before the tabs grew inward): the stand pads keep inside it
FIN_SCREW_R_MAX = TAB_BAND_R - 6.0  # the fins' foot screws inside this radius (was BTAB r_in - 6 with the tabs at r 216; Dec 1 kept where it was
                                   # when the tabs grew inward: they find their angles round the fins' screws)
BTAB_DRIVER = (3.25, 60.0)         # the driver checked under each bumper screw: the head's radius, this long down from the head
BTAB_FILLET = (3.0, 2.0, 1.5)      # Dec 1: the bracket (tab + gusset) to the wall, the first radius OCC accepts
BTAB_CLR_MOVING, BTAB_CLR_STATIC = 3.0, 1.5      # plan clearance of a tab (and its gusset) to the pods' swept moving parts / their static parts
CB_D = 7.2


def ped_pad(extra=0.0):
    """v17: the deck's keep-out for the pedestal: its flange's footprint (arms and ears) + 2, and r 37 round the lidar's axis (v16: r 37 only,
    as printed: the A2's pedestal then sat on the printed decks' existing pilots)"""
    return union_all([F.pedestal_plan().buffer(2.0 + extra, 32), Point(F.LIDAR_X, 0).buffer(37.0 + extra, 128)])


QUAD = {'FL': (0.0, 90.0), 'RL': (90.0, 180.0), 'RR': (180.0, 270.0), 'FR': (270.0, 360.0)}   # the bumper quarters (angles)
# ---- the battery under the deck (Nov 14 review, Fernando: "move it down there") ------------------------------------------------------------
# Nov 16 (Fernando): the HRB 6S 3300 mAh (components/battery: 136 x 46 x 43, 558 g) replaces the OVONIC Roam 6S 5200 (157 x 47 x 46, 706 g).
# Same centre, so the straps keep their places on the deck (29 / 35.5 mm in from the pack's ends); laid with its 43 mm side vertical (z 37-80).
# Along x on the centreline: under the deck the pods leave a corridor 55 mm wide from x -135 to +135 (3 mm off every pod part, every pose).
# The XT90 end toward the rear (the HRB's connector VERIFY: XT90 ASSUMED): the mated pair behind the pack under the deck, the board's lead up
# through LEAD_HOLE beside the spine (forward, it would come up under the lidar's pedestal).
BATTERY = dict(size=(136.0, 46.0, 43.0), xy=(11.5, 0.0), mass=0.558,
               clip=dict(wall=2.5, h=30.0, arm=14.0, tab=3.0, tab_reach=11.0, screw_l=10.0),   # four corner Ls hung from the deck, tab out
               strap_u=(-39.25, 32.5), strap=(20.0, 1.5), slot=(22.0, 3.5),                    # two straps (Nov 15 evening: the front one moved
                                                                                                # back 6.75, off the seam-0 dovetail and the spine's nose)
               xt90=dict(x=(-118.0, -72.0), y=(-10.5, 10.5), z=(51.5, 62.5)), pigtail_r=4.5)  # the mated pair (harness.CONN XT90, ASSUMED)
LEAD_HOLE = (-128.0, -24.0, 12.0)  # (x, y, Ø): the board's 12 AWG XT90 lead up through the deck (rounded edges; no grommet). Dec 6,
                                   # later: y -17 -> -24 (it had 1 mm of wall to the 180 deg seam; v18: the 12 V converter's leads)
# v18 (Fernando, Dec 5: "move battery to the top surface of the lower deck for easier access. Right now I have to flip robot around ...
# leave original battery strap pockets there, add more for the new battery position"): BATTERY above is now only where v17's pack hung:
# its strap slots, clip pilots and lead hole stay in the deck (the v17 pockets, unused); nothing hangs there (the 12 V and 19 V converters
# do: electrical.BLOCKS, floor 0). The pack lies on the deck's top in the LEFT side lens, along x, its outer side at the deck's edge between
# FL's and RL's wheels: it slides out sideways (+y) under floor 2 (deck 100 .. floor 176.5; the bumper is under the deck, z 40..80).
# The only place it fits (plan search, Dec 5: 4 mm off every pod part in every pose, 2.5 off fins / towers / pedestal): there, with the
# side fins arched over it (Fernando: "shorten both fins or add cutouts to both of them to make robot symmetric"): the height map carries the
# pack's zone on BOTH sides (BATTERY_TOP['zone'], mirrored to -y), so both side fins rise over it and the right lens stays a free bay.
# Held by two L stops at its inner corners (on the deck's grid pilots, M3 x 10 from above) and two straps through new deck slots.
LEAD_HOLE_19 = (-8.0, 22.0, 12.0)  # v18: the 19 V converter's leads up from under the deck (between the two converters; off the spine's
                                   # foot, the centre key and v17's strap slots). Dec 6 (Fernando: "large hole next to dovetail"): it was at
                                   # (0, 22), on the 90 deg seam (x 6) and into its r 45 dovetail tab; now wholly in RL, 8 off the seam, and
                                   # make_laps keeps every tab off the lead holes
# Dec 6 (Fernando: "move the battery slightly more outward so the side fins can complete and not be cantilever"): the pack 8 mm further out
# (y 168..214, its outer corners r 224.5 inside the deck's r 229), the side fins 8 mm shorter (fins.SIDE top 230), the pigtail and XT90 pair
# at the pack's +x end (they lay under the fin's tail): the fin's tail now stands on the deck as a foot inboard of the pack, both sides
BATTERY_TOP = dict(size=(136.0, 46.0, 43.0), xy=(0.0, 191.0), mass=0.558,
                   stop=dict(wall=2.5, h=15.0, arm=14.0, tab=3.0, want=(((-80.0, 200.0), (-80.0, 210.0)), ((80.0, 200.0), (80.0, 210.0))),
                             screw_l=10.0, reach=3.0, boss_r=4.0),
                   strap_u=(-14.0, 22.0), strap=(20.0, 1.5), slot=(22.0, 3.5),   # Dec 6: both slots off the 90 deg seam (x 6; was +-12)
                   zone_z=146.0,                              # the fins' lower edge over the pack's zone (battery_top_boxes, both sides)
                   xt90=dict(l=46.0, w=21.0, h=11.0), pigtail_r=4.5)   # the mated pair (harness.CONN XT90, ASSUMED), on the deck along the pack's
                                                              # inner side from x 0, its pigtail out of the pack's +x end (harness.battery_items)
# ---- service stand (Nov 14 review, Fernando: "features for a future service stand") ---------------------------------------------------------
STAND = dict(pad_r=12.0, socket_d=8.4, socket_h=Z1 - Z0, clr=5.0, dirs=(0.0, 90.0, 180.0, 270.0), spread=25.0, r=(110.0, 214.0))
# a pad per direction: the outermost point within +-spread deg of it where a Ø24 pad is solid deck (no pocket, hole or seam), 5 mm off every
# pod's drop-out column (everything of it, every pose), the battery's and the bumper's tabs' zone. A Ø8 peg in each socket locates the robot;
# the socket runs through the deck (cad/solidworks.md 18: every hole through its part).


def U(a):
    return np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])


def sector(a0, a1, r):
    return Polygon([(0, 0)] + [tuple(r * U(t)) for t in np.linspace(a0, a1, 64)])


def rmax(g):
    return max(math.hypot(*c) for q in getattr(g, 'geoms', [g]) for c in q.exterior.coords)


def piece_box(n, big=600.0):
    ox, oy = SEAM_O
    return dict(FL=sbox(ox, oy, big, big), RL=sbox(-big, oy, ox, big), RR=sbox(-big, -big, ox, oy), FR=sbox(ox, -big, big, oy))[n]


COLOURS = dict(deck=(0.86, 0.86, 0.82), bumper=(0.90, 0.45, 0.15))


def colour(name):
    """display / STEP colour of a base part (the printed parts: their filament)"""
    n = name.split('/')[-1]
    if n.startswith('bumper'):
        return PAL.ORANGE
    if n.startswith(('bolt', 'nut')):
        return H.MAGENTA
    if n.startswith('battery'):
        return (0.85, 0.25, 0.25)
    if n.startswith('strap'):
        return (0.15, 0.15, 0.15)
    return PAL.colour(n) or PAL.WHITE


_POD = None


def pod_build():
    """the pod (pod frame) and its footprints, once"""
    global _POD
    if _POD is None:
        parts, rm, rs, _ = PM.build()
        unit = R.wheel_unit()
        R.wheel_envelope(unit)                                         # primes the envelope footprints() uses when its cache is stale
        fp = PM.footprints(parts, rm, rs, unit)
        _POD = (parts, rm, rs, unit, fp)
        pedestal_keepout(fp)                                           # Dec 1: before anything builds the pedestal
    return _POD


PED_WHEEL_CLR = 4.0                # Dec 1: the pedestal's clearance to the front wheels' swept envelope (as the deck's openings, CLR_WHEEL_DECK)
PED_POSES = 13                     # fork angles droop .. bump the envelope is swept through (1.7 deg apart)


def wheel_keepout_solid(clr):
    """the wheel's revolved envelope grown by clr (its (x, r) section buffered, so the solid is the true offset), pod frame, fork at 0"""
    from shapely.geometry import box as sb
    g = R.wheel_envelope(None).buffer(clr, 16).intersection(sb(-1000, 0.0, 1000, 1000)).simplify(0.1)
    g = max(getattr(g, 'geoms', [g]), key=lambda q: q.area)
    face = b.Face(b.Wire.make_polygon([b.Vector(x, r, 0) for x, r in list(g.exterior.coords)[:-1]], close=True))
    return b.revolve(face, b.Axis.X, 360)


def pedestal_keepout(fp):
    """Dec 1 (Fernando: "does the pedestal collide with wheels? its bottom surface can be smaller"): fins.PED_KEEPOUT: the front pods' wheel
    envelope + PED_WHEEL_CLR swept droop .. bump, cropped round the pedestal (robot frame), and its plan at deck level (the deck's opening)"""
    if F.PED_KEEPOUT['solid'] is not None:
        return
    env = wheel_keepout_solid(PED_WHEEL_CLR)
    crop = P_box(F.LIDAR_X - 70, F.LIDAR_X + 70, -70, 70, Z1 - 3.0, F.LIDAR_BASE_Z + 1.0)
    cuts = []
    for i, n in enumerate(B.NAMES):
        if not n.startswith('F'):
            continue
        for a in np.linspace(R.A_DROOP, R.A_BUMP, PED_POSES):
            s = B.place3d(env.rotate(R.PIVOT_AXIS, float(a)) if a else env, i) & crop
            if s is not None and s.volume > 1e-3:
                cuts.append(s)
    F.PED_KEEPOUT['solid'] = b.Compound(cuts).fuse() if len(cuts) > 1 else (cuts[0] if cuts else None)
    F.PED_KEEPOUT['cuts'] = cuts                                       # Dec 3: build_pedestal subtracts these one by one (the fused union's
                                                                       # cut sometimes ran away to 30 GB; the same shape, smaller booleans)
    F.PED_KEEPOUT['plan'] = union_all([B.place2d(fp['wheel_above'], i).buffer(PM.CLR_WHEEL_DECK, 32) for i, n in enumerate(B.NAMES) if n.startswith('F')])


def pedestal_wheel_gap(ped, step=0.6):
    """Dec 1: the pedestal's smallest gap to the front wheels' swept envelope (every roller angle, droop .. bump), from points on its surface"""
    import math as m
    from shapely import points as spoints, distance
    env = R.wheel_envelope(None)
    pts = R.surface_points(ped, step)
    out = {}
    for i, n in enumerate(B.NAMES):
        if not n.startswith('F'):
            continue
        A, xh, yh, mi = B.frame(i)
        q = pts[:, :2] - A
        px, py, pz = q @ xh, (-(q @ yh) if mi else q @ yh), pts[:, 2] - R_WHEEL
        best = (99.0, None, None)
        for a in np.linspace(R.A_DROOP, R.A_BUMP, 25):
            c, s = m.cos(m.radians(-a)), m.sin(m.radians(-a))
            y, z = py - R.PIVOT_Y, pz - R.PIVOT_Z
            xr = np.stack([px, np.hypot(R.PIVOT_Y + y * c - z * s, R.PIVOT_Z + y * s + z * c)], 1)
            bb = env.bounds
            k = (xr[:, 0] > bb[0] - 10) & (xr[:, 0] < bb[2] + 10) & (xr[:, 1] < bb[3] + 10)
            if k.any():
                d = distance(env, spoints(xr[k]))
                j = int(np.argmin(d))
                if d[j] < best[0]:
                    best = (round(float(d[j]), 2), round(float(a), 1), [round(float(v), 1) for v in pts[k][j]])
        out[n] = dict(gap_mm=best[0], fork_deg=best[1], at=best[2])
    return out


def pods_placed(a=0.0, labelled=False):
    """robot coordinates at fork angle a: {pod: (static dict, moving dict)}; the towers and their screws count as the deck's.
    labelled=True: each pod's big parts carry its number and IN / OUT (pod_mid.labelled; for the STEPs and SolidWorks, not needed by checks)"""
    parts, rm, rs, unit, _ = pod_build()
    out = {}
    for i, n in enumerate(B.NAMES):
        sh, moving, _ = PM.assembly(PM.labelled(parts, i) if labelled else parts, rm, rs, unit, a, deck=False)
        st = {k: B.place3d(v, i) for k, v in sh.items() if k not in moving}
        mv = {k: B.place3d(v, i) for k, v in sh.items() if k in moving}
        out[n] = (st, mv)
    return out


# ---- the battery (plan and solids) ---------------------------------------------------------------------------------------------------------
def battery_plan(grow=0.0):
    (l, w, _), (cx, cy) = BATTERY['size'], BATTERY['xy']
    return sbox(cx - l / 2 - grow, cy - w / 2 - grow, cx + l / 2 + grow, cy + w / 2 + grow)


def battery_zone():
    """everything of the battery's that hangs under the deck (pack, clips and their tabs, straps, XT90 pair, the lead to the hole), plan"""
    (l, w, _), (cx, cy) = BATTERY['size'], BATTERY['xy']
    c, x, (sw, st) = BATTERY['clip'], BATTERY['xt90'], BATTERY['strap']
    hx, hy, hd = LEAD_HOLE
    reach = c['wall'] + c['tab_reach']                                 # the clips' tabs reach out along x, their walls 2.5 round the pack
    pack = sbox(cx - l / 2 - reach, cy - w / 2 - c['wall'], cx + l / 2 + reach, cy + w / 2 + c['wall'])
    straps = union_all([sbox(cx + u - sw / 2, cy - w / 2 - 0.25 - st, cx + u + sw / 2, cy + w / 2 + 0.25 + st) for u in BATTERY['strap_u']])
    lead = Polygon([(x['x'][0], -BATTERY['pigtail_r']), (x['x'][0], BATTERY['pigtail_r']), (hx, hy + hd / 2), (hx, hy - hd / 2)]).convex_hull
    return union_all([pack, straps, sbox(x['x'][0], x['y'][0], x['x'][1], x['y'][1]), lead, Point(hx, hy).buffer(hd / 2)])


CORNERS = ((1, 1), (-1, 1), (-1, -1), (1, -1))


def under_zone():
    """v18: what hangs under the deck's centre now: the two converters' plates, bodies and leads (electrical floor 0), plan"""
    import electrical as EL
    from shapely.geometry import LineString
    out = []
    for n, blk in EL.BLOCKS.items():
        if blk[0] != 0:
            continue
        out.append(EL.holder_plan(n))
        for pair in ('in', 'out'):
            p, d = EL.conv_lead_end(n, pair)
            out.append(LineString([tuple(p[:2]), tuple(p[:2] - d[:2] * (EL.CONV['lead_l'] + EL.CONV['grommet'][1]))]).buffer(8.0))
    return union_all(out)


def battery_top_plan(grow=0.0):
    (l, w, _), (cx, cy) = BATTERY_TOP['size'], BATTERY_TOP['xy']
    return sbox(cx - l / 2 - grow, cy - w / 2 - grow, cx + l / 2 + grow, cy + w / 2 + grow)


def top_strap_slots():
    """v18: the new straps' slots through the deck, two per strap right beside the pack's long sides"""
    (l, w, _), (cx, cy) = BATTERY_TOP['size'], BATTERY_TOP['xy']
    sl, st = BATTERY_TOP['slot']
    return [sbox(cx + u - sl / 2, cy + w / 2 + 0.25, cx + u + sl / 2, cy + w / 2 + 0.25 + st) if sy > 0 else
            sbox(cx + u - sl / 2, cy - w / 2 - 0.25 - st, cx + u + sl / 2, cy - w / 2 - 0.25)
            for u in BATTERY_TOP['strap_u'] for sy in (1, -1)]


XT90_X0 = 0.0                      # Dec 6: the mated XT90 pair's -x end on the deck (the pair runs +x from here along the pack's inner side)


def xt90_place():
    """Dec 6: (x0, x1, y centre) of the mated XT90 pair on the deck beside the pack's inner side"""
    (l, w, _), (cx, cy) = BATTERY_TOP['size'], BATTERY_TOP['xy']
    x = BATTERY_TOP['xt90']
    yp = cy - w / 2 - BATTERY_TOP['stop']['wall'] - 2.0 - x['w'] / 2
    return XT90_X0, XT90_X0 + x['l'], yp


def battery_top_boxes():
    """Dec 6: the pack's things on the deck as plan boxes (x0, x1, y0, y1): pack + stops (walls, tabs), the straps (slots, loops), the XT90
    pair + the pigtail from the pack's +x end. The fins' lower edge keeps over them (height_map, both sides); the deck stays solid under them"""
    (l, w, _), (cx, cy) = BATTERY_TOP['size'], BATTERY_TOP['xy']
    K, (sl, st) = BATTERY_TOP['stop'], BATTERY_TOP['slot']
    out = [(cx - l / 2 - K['wall'], cx + l / 2 + K['wall'], cy - w / 2 - 0.5, cy + w / 2 + K['wall'])]
    for sx in (-1, 1):                                                 # the stops' tabs out to their pilots
        xe = cx + sx * (l / 2 + K['wall'])
        xs = max(abs(p[0]) for c in K['want'] for p in c) + K['boss_r']
        out.append((*sorted((xe, cx + sx * xs)), min(p[1] for c in K['want'] for p in c) - K['boss_r'], cy + w / 2 + K['wall']))
    out += [(cx + u - sl / 2, cx + u + sl / 2, cy - w / 2 - 0.25 - st, cy + w / 2 + 0.25 + st) for u in BATTERY_TOP['strap_u']]
    x0, x1, yp = xt90_place()
    r = BATTERY_TOP['pigtail_r']
    out.append((x0 - 1.0, cx + l / 2 + 5.0 + r, yp - BATTERY_TOP['xt90']['w'] / 2 - 1.0, cy + r))
    return out


def battery_top_zone():
    """v18: plan of everything of the pack's on the deck (pack, stops, straps' slots, the XT90 pair and pigtail)"""
    return union_all([sbox(x0, y0, x1, y1) for x0, x1, y0, y1 in battery_top_boxes()])


def battery_stop_screws(acc_pilots):
    """v18: for each L stop the deck grid pilot nearest the first of its wanted places that has one within reach"""
    out = []
    K = BATTERY_TOP['stop']
    for cands in K['want']:
        for wx, wy in cands:
            best = min(acc_pilots, key=lambda q: math.hypot(q[0] - wx, q[1] - wy))
            if math.hypot(best[0] - wx, best[1] - wy) <= K['reach']:
                out.append((float(best[0]), float(best[1])))
                break
        else:
            raise RuntimeError(f'battery stop: no deck grid pilot within {K["reach"]} of any of {cands}')
    return out


def battery_top_parts(acc_pilots):
    """v18: printed: two L stops at the pack's outer corners, each on a tab out to a deck grid pilot (M3 x 10 from above, 7 mm of thread
    in the pilot's top Ø2.9); bought (envelopes): the pack lying on the deck, two straps through the deck's new slots and over it"""
    (l, w, h), (cx, cy) = BATTERY_TOP['size'], BATTERY_TOP['xy']
    K = BATTERY_TOP['stop']
    printed, bought, hw = {}, {}, {}
    bought['battery'] = P_box(cx - l / 2, cx + l / 2, cy - w / 2, cy + w / 2, Z1, Z1 + h)
    yo = cy + w / 2                                                    # the pack's outer side (Dec 5: the inner corners have no grid pilot
    for k, (sx, (px, py)) in enumerate(zip((-1, 1), battery_stop_screws(acc_pilots))):   # near: the pods' seats and fin feet; (±80, 210) free)
        xe = cx + sx * l / 2
        end = P_box(*sorted((xe, xe + sx * K['wall'])), yo - K['arm'], yo + K['wall'], Z1, Z1 + K['h'])     # along y beside the pack's end
        side = P_box(*sorted((xe + sx * K['wall'], xe - sx * K['arm'])), yo, yo + K['wall'], Z1, Z1 + K['h'])  # along x at its outer side
        r = K['boss_r']
        tab = (P_box(*sorted((xe + sx * K['wall'], px)), min(yo - K['arm'] / 2, py - r), py + r, Z1, Z1 + K['tab'])
               + W.cyl(r, K['tab'], (px, py, Z1 + K['tab'] / 2)))
        stop = (end + side + tab).clean() - W.cyl(M3_CLR / 2, K['tab'] + 0.4, (px, py, Z1 + K['tab'] / 2))
        printed[f'bracket_battery_stop_{k}'] = stop
        hw[f'bolt_battery_stop_{k}'] = H.pan_screw((px, py, Z1 + K['tab']), (0, 0, -1), K['screw_l'])
    sw, stt = BATTERY_TOP['strap']
    for j, u in enumerate(BATTERY_TOP['strap_u']):                     # each strap: up a slot, over the pack, down the other, under the deck
        x0, x1 = cx + u - sw / 2, cx + u + sw / 2
        loop = (P_box(x0, x1, cy - w / 2 - 0.25 - stt, cy + w / 2 + 0.25 + stt, Z0 - stt, Z1 + h + stt)
                - P_box(x0 - 1, x1 + 1, cy - w / 2 - 0.25, cy + w / 2 + 0.25, Z0, Z1 + h))
        bought[f'strap_battery_{j}'] = loop
    return printed, bought, hw


def clip_screw(sx, sy):
    """a clip's M3 (plan): in its tab beyond the end wall (along x), over the side wall's half"""
    (l, w, _), (cx, cy) = BATTERY['size'], BATTERY['xy']
    c = BATTERY['clip']
    return (cx + sx * (l / 2 + c['wall'] + c['tab_reach'] / 2), cy + sy * (w / 2 + c['wall'] - (c['arm'] + c['wall']) / 2))


def battery_clip_screws():
    """v15-v17's under-deck pack's four clip screws: unused in v18, their pilots kept by Fernando's Dec 5 request ("leave the original strap
    pockets")"""
    return [clip_screw(sx, sy) for sx, sy in CORNERS]


def strap_slots():
    """v15-v17's under-deck pack's strap slots (plan boxes): two per strap, right beside the pack's sides. Unused in v18, kept by Fernando's
    Dec 5 request ("leave the original strap pockets")"""
    (l, w, _), (cx, cy) = BATTERY['size'], BATTERY['xy']
    sl, st = BATTERY['slot']
    return [sbox(cx + u - sl / 2, cy + sy * (w / 2 + 0.25), cx + u + sl / 2, cy + sy * (w / 2 + 0.25 + st)) if sy > 0 else
            sbox(cx + u - sl / 2, cy - w / 2 - 0.25 - st, cx + u + sl / 2, cy - w / 2 - 0.25)
            for u in BATTERY['strap_u'] for sy in (1, -1)]


def battery_parts():
    """printed: the four corner clips; bought (envelopes): the pack, its two straps; hardware: the clips' screws"""
    (l, w, h), (cx, cy) = BATTERY['size'], BATTERY['xy']
    c = BATTERY['clip']
    zt, zb = Z0, Z0 - h
    printed, bought, hw = {}, {}, {}
    bought['battery'] = P_box(cx - l / 2, cx + l / 2, cy - w / 2, cy + w / 2, zb, zt)
    for k, (sx, sy) in enumerate(CORNERS):                             # an L round each corner, 30 tall, hung from its tab (printed tab down)
        x_end, y_side = cx + sx * l / 2, cy + sy * w / 2
        z_low = zt - c['h']
        end = P_box(*sorted((x_end, x_end + sx * c['wall'])), *sorted((y_side + sy * c['wall'], y_side - sy * c['arm'])), z_low, zt)   # the end wall
        side = P_box(*sorted((x_end + sx * c['wall'], x_end - sx * c['arm'])), *sorted((y_side, y_side + sy * c['wall'])), z_low, zt)  # the side wall
        tab = P_box(*sorted((x_end + sx * c['wall'], x_end + sx * (c['wall'] + c['tab_reach']))),
                    *sorted((y_side + sy * c['wall'], y_side - sy * c['arm'])), zt - c['tab'], zt)
        px, py = clip_screw(sx, sy)
        clip = (end + side + tab).clean() - W.cyl(M3_CLR / 2, c['tab'] + 0.4, (px, py, zt - c['tab'] / 2))
        hw[f'bolt_battery_clip_{k}'] = H.pan_screw((px, py, zt - c['tab']), (0, 0, 1), c['screw_l'])
        printed[f'bracket_battery_clip_{k}'] = clip
    sw, stt = BATTERY['strap']
    for j, u in enumerate(BATTERY['strap_u']):
        x0, x1 = cx + u - sw / 2, cx + u + sw / 2
        loop = (P_box(x0, x1, cy - w / 2 - 0.25 - stt, cy + w / 2 + 0.25 + stt, zb - stt, Z1 + stt)
                - P_box(x0 - 1, x1 + 1, cy - w / 2 - 0.25, cy + w / 2 + 0.25, zb, Z1))
        bought[f'strap_battery_{j}'] = loop
    return printed, bought, hw


def P_box(x0, x1, y0, y1, z0, z1):
    return b.Solid.make_box(x1 - x0, y1 - y0, z1 - z0).moved(b.Location((x0, y0, z0)))


# ---- the height map the fins are generated from -----------------------------------------------------------------------------------------------
STAYS = ('rx_tower', 'bolt_tower', 'nut_tower', 'bolt_towerfix')     # a pod's parts that stand on the deck (static)
WHEEL_PARTS = ('roller_', 'bearing_687', 'wheel_', 'bolt_1', 'bolt_2', 'bolt_cart', 'tread')   # inside the wheel's revolved envelope


def height_map():
    """fins.HeightMap of the pods (moving parts in five poses, droop .. bump, with the wheel's envelope; plungers and springs; the towers),
    the pedestal, the lidar and the battery straps over the deck. Cached against the sources"""
    import pickle
    srcs = [TOOLS / n for n in ('fins.py', 'pod_mid.py', 'pod_p4.py', 'pod_rx.py', 'pod.py', 'pod_lean.py', 'wheel_motor.py', 'base.py', 'dims.py')]
    key = [round(s.stat().st_mtime) for s in srcs] + [repr(BATTERY_TOP), repr(WHEEL_PARTS), repr(STAYS)]
    cache = VAL / 'hmap.pkl'
    if cache.exists():
        k, hm = pickle.loads(cache.read_bytes())
        if k == key:
            return hm
    hm = F.HeightMap()
    env = R.wheel_envelope(None)
    poses = [R.A_DROOP, 0.0, R.A_BUMP / 3, 2 * R.A_BUMP / 3, R.A_BUMP]
    for a in poses:
        for i, (n, (st, mv)) in enumerate(pods_placed(a).items()):
            hm.add_wheel(i, a, env)
            for k, s in mv.items():
                if not k.startswith(WHEEL_PARTS):
                    hm.add_shape(s, 'moving')
            for k, s in st.items():
                if k.startswith(('plunger', 'spring')):
                    hm.add_shape(s, 'moving')
                elif a == 0.0 and k.startswith(STAYS):
                    hm.add_shape(s, 'static')
    hm.add_shape(F.build_pedestal(), 'static')                         # v17: the A2's pedestal (v16 generated the fins round v15's, as printed)
    hm.add_shape(F.lidar_env(), 'static')
    zt = BATTERY_TOP['zone_z']                                         # v18: the pack on the deck (left lens) and its mirror (right lens):
    for x0, x1, y0, y1 in battery_top_boxes():                         # the side fins keep over it (symmetric; Dec 6: their tails now end
        for sy in (1, -1):                                             # on the deck inboard of it)
            hm.add_box(x0, x1, *sorted((sy * y0, sy * y1)), zt, 'static')
    hm.finish()
    hm.h = None                                                        # keep only the required-edge map
    VAL.mkdir(parents=True, exist_ok=True)
    cache.write_bytes(pickle.dumps((key, hm)))
    return hm


# ---- the deck (plan) -------------------------------------------------------------------------------------------------------------------------
def outline(fp):
    """the deck's disc and the pods' openings (no pockets yet)"""
    openings = union_all([B.place2d(PM.opening(fp), i) for i in range(4)])
    hold = union_all([B.place2d(union_all([fp['pod_static'], fp['towers']]), i) for i in range(4)])
    r_hold, r_open = rmax(hold), rmax(openings)
    r_deck = math.ceil(max(r_hold + 1.5, r_open + 6.0))
    return dict(openings=openings, r_deck=r_deck, r_hold=round(r_hold, 1), r_open=round(r_open, 1), disc=Point(0, 0).buffer(r_deck, 256))


def pod_screw_points(fp):
    place = lambda pts: [tuple(B.place2d(Point(*p), i).coords[0]) for i in range(4) for p in pts]   # noqa: E731
    return place(fp['up_screws']), place(fp['tower_screws']), place(fp['tower_fix'])


def stand_pads(o, fp):
    """STAND: one pad per direction (see STAND), robot (x, y)"""
    S = STAND
    pods = union_all([B.place2d(union_all([fp['moving'], fp['pod_static']]), i) for i in range(4)]).buffer(S['clr'])
    bad = union_all([pods, o['openings'].buffer(S['clr']), under_zone().buffer(S['clr']),
                     Point(0, 0).buffer(o['r_deck'] + 1).difference(Point(0, 0).buffer(TAB_BAND_R - S['clr'])),
                     sbox(SEAM_O[0] - S['pad_r'] - 2, -500, SEAM_O[0] + S['pad_r'] + 2, 500), sbox(-500, SEAM_O[1] - S['pad_r'] - 2, 500, SEAM_O[1] + S['pad_r'] + 2)])
    ok_disc = o['disc']
    out = []
    for d in S['dirs']:
        best = None
        for r in np.arange(S['r'][1], S['r'][0], -2.0):
            for da in np.arange(0.0, S['spread'] + 0.1, 1.0):
                for sgn in ((1,) if da == 0 else (1, -1)):
                    x, y = r * U(d + sgn * da)
                    c = Point(x, y).buffer(S['pad_r'])
                    if ok_disc.contains(c) and not c.intersects(bad):
                        best = (float(x), float(y))
                        break
                if best:
                    break
            if best:
                break
        if best:
            out.append(best)
    return out


def layout(fp):
    o = outline(fp)
    openings, r_deck, disc = o['openings'], o['r_deck'], o['disc']
    up, tw, fix = pod_screw_points(fp)
    pads = stand_pads(o, fp)
    hx, hy, hd = LEAD_HOLE
    lead = Point(hx, hy).buffer(hd / 2).union(Point(*LEAD_HOLE_19[:2]).buffer(LEAD_HOLE_19[2] / 2))   # v18: + the 19 V's
    deck_free = disc.difference(openings).difference(lead.buffer(2.0))
    others = up + tw + fix + F.pedestal_screws() + battery_clip_screws()
    # v17 (Fernando, Nov 30: "I can't attach fins onto deck if wheels or beams are already there. Add a cutout to beams to fit mounting holes
    # for fins"): a fin's screw goes in from below, so a straight driver must reach its head with the pods in. Over a pod's static parts
    # (hangers, beam, lug, pin, their screws) only where the beam can take an access hole (pod_mid.beam_access_plan); never over the moving
    # parts' swept plan (the fork and wheel in every pose) + the driver's radius
    pod_static = union_all([B.place2d(fp['pod_static'], i) for i in range(4)]).buffer(CB_D / 2 + 0.5)
    beam_ok = union_all([B.place2d(PM.beam_access_plan(), i) for i in range(4)])
    swept = union_all([B.place2d(fp['moving'], i) for i in range(4)]).buffer(FIN_DRIVER_R)
    slots = union_all(strap_slots() + top_strap_slots())               # v18: + the new pack's
    # Nov 15: no screw head from below over a pod's alignment boss (its counterbore would meet the boss's pocket; one over the rest of a beam is
    # an order of work, as before: the pod comes out first)
    under_pods = union_all([B.place2d(fp['align_bottom'], i) for i in range(4)]).buffer(PM.ALIGN_CLR + CB_D / 2 + 1.0)
    key_zone = key_plan(KEY['clr'] + KEY['keep'])                      # Nov 15 evening: the centre key (nothing else in its recess)
    key_edge = key_plan().boundary

    def screw_ok(x, y):
        p = Point(x, y)
        if not deck_free.buffer(-5.0).contains(p) or slots.buffer(5.0).contains(p) or abs(x - SEAM_O[0]) < SEAM_SCREW_KEEP or abs(y - SEAM_O[1]) < SEAM_SCREW_KEEP:
            return False                                               # (over the battery is fine: the heads sit recessed in counterbores)
        if under_pods.contains(p) or any(p.distance(Point(q)) < 9.0 for q in key_screws()) or key_edge.distance(p) < M3_CLR / 2 + 1.5:
            return False                                               # (through the key, not across its edge: no half hole)
        if any(p.distance(Point(q)) < 9.0 for q in others) or any(p.distance(Point(q)) < STAND['pad_r'] + 6.0 for q in pads):
            return False
        if swept.contains(p) or (pod_static.contains(p) and not beam_ok.contains(p)):   # v17: a driver reaches it from below
            return False
        if ped_pad(1.0).contains(p):                                   # v17: not under the pedestal's key
            return False
        return math.hypot(x, y) < FIN_SCREW_R_MAX                      # inside the bumper tabs' band (the tabs, placed after the fins,
                                                                       # keep off the fins' screws: bumper_tabs)

    def seam_ok(g):                                                    # v17: a fin's key kept off the seams (each key on one piece)
        k = F.FOOT_KEY['seam_keep'] + F.FOOT_KEY['clr']
        g = g.difference(sbox(SEAM_O[0] - k, -500, SEAM_O[0] + k, 500)).difference(sbox(-500, SEAM_O[1] - k, 500, SEAM_O[1] + k))
        return g.difference(key_plan(KEY['clr'] + KEY['keep']))       # and off the centre key's recess
    def floor_ok(x, y):                                                # Dec 6, later: a floor-only screw off floor 2's seams (they run on
        return abs(x - SEAM_O[0]) >= SEAM_SCREW_KEEP and abs(y - SEAM_O[1]) >= SEAM_SCREW_KEEP and math.hypot(x, y) < FLOOR2_R_MAX   # the deck's)
    fins, feet, sections, fin_rep, foot_keys = F.build_fins(height_map(), deck_free, screw_ok, seam_ok, floor_ok)
    VAL.mkdir(parents=True, exist_ok=True)                             # Dec 3: the fins' top (harness channels, the floor's keys) for upper.py
    (VAL / 'fin_top.json').write_text(json.dumps(dict(channels=[p for r in fin_rep.values() for p in r['channels_xy']],
                                                      keys=[k for r in fin_rep.values() for k in r['flange_keys']],
                                                      floor_u={n: r['floor_u'] for n, r in fin_rep.items()}), indent=1), encoding='utf-8')
    access = beam_access(feet, fp)                                     # v17: the beams' access holes under the fins' screws
    foot_plans = union_all([g for g in (B.proj(s, True, Z1 - 0.01, Z1 + 1.0) for s in fins.values()) if g is not None])
    seats = union_all([B.place2d(union_all([fp['seats'], fp['towers']]), i) for i in range(4)])
    keep = union_all([openings.buffer(OPEN_KEEP), disc.difference(Point(0, 0).buffer(r_deck - RIM_KEEP, 256)),
                      sbox(-r_deck, SEAM_O[1] - SEAM_KEEP, r_deck, SEAM_O[1] + SEAM_KEEP), sbox(SEAM_O[0] - SEAM_KEEP, -r_deck, SEAM_O[0] + SEAM_KEEP, r_deck),
                      Point(*SEAM_O).buffer(HUB_KEEP), seats.buffer(SEAT_KEEP), ped_pad(),
                      foot_plans.buffer(FOOT_KEEP), battery_zone().buffer(4.0), slots.buffer(6.0), ped_pad(),
                      battery_top_zone().buffer(4.0), under_zone().buffer(4.0),   # v18: solid deck under the pack and over the converters
                      lead.buffer(6.0)] + [Point(p).buffer(STAND['pad_r'] + 4.0) for p in pads]
                     + [Point(p).buffer(SCREW_KEEP) for p in up + tw + fix + feet])
    keep = keep.union(key_zone)
    room = disc.difference(keep).buffer(-POCKET_R, 32).buffer(POCKET_R, 32)   # where the old lightening pockets went
    pockets = access_windows(room)                                     # Nov 15 evening: a few access windows there instead
    decks, pruned = {}, {}
    protect = union_all([seats.buffer(SEAT_KEEP), foot_plans, slots.buffer(3.0), lead.buffer(3.0)]
                        + [Point(p).buffer(SCREW_KEEP) for p in up + tw + fix + feet + F.pedestal_screws() + battery_clip_screws()]
                        + [Point(p).buffer(STAND['pad_r']) for p in pads])
    for n in B.NAMES:
        sec = piece_box(n).buffer(-JOINT_GAP / 2, join_style=2)
        g = disc.intersection(sec).difference(openings).difference(pockets)
        g = g.buffer(FILLET, 32).buffer(-FILLET, 32).intersection(sec).intersection(disc).difference(openings)
        g = g.buffer(-1.5).buffer(1.5)                                 # nothing under 3 mm
        if g.geom_type == 'MultiPolygon':
            g = max(g.geoms, key=lambda q: q.area)
        g, cut = prune_cantilevers(g, protect, sec)
        pruned[n] = cut
        decks[n] = g
    avoid = up + tw + fix + feet + F.pedestal_screws() + battery_clip_screws() + pads + [(hx, hy)]
    pod_seats = union_all([B.place2d(fp['seats'], i) for i in range(4)])   # Nov 15: no tab over a pod's seat (FR's beam lay under RR's tab)
    laps, lower = make_laps(decks, avoid + key_screws() + [LEAD_HOLE_19[:2]], union_all([slots, foot_plans, lead]),
                            no_tab=union_all([pod_seats.buffer(LAP_SEAT_KEEP), slots.buffer(3.0), key_zone, lead.buffer(LAP_HOLE_KEEP)]))
                                                                       # Nov 15 evening: + the strap slots, the key (the slot beside the seam-0
                                                                       # dovetail, Fernando); Dec 6: + the lead holes (the 19 V's had cut a tab)
    return dict(decks=decks, lower=lower, laps=laps, openings=openings, pockets=pockets, pruned=pruned, r_deck=r_deck, r_hold=o['r_hold'],
                r_open=o['r_open'], up=up, tw=tw, fix=fix, feet=feet, fins=fins, sections=sections, fin_rep=fin_rep, foot_plans=foot_plans,
                pads=pads, deck_free=deck_free, foot_keys=union_all(foot_keys) if foot_keys else Polygon(), foot_key_list=foot_keys,
                beam_access=access)


def beam_access(feet, fp):
    """v17: {pod: [(x, y) pod frame (drawn)]}: an access hole through the pod's beam under each fin screw that lies over it (pod_mid cuts them
    in that pod's beam: labelled()); written to VAL / beam_access.json for pod_mid's own export"""
    import json
    out = {}
    beams = [B.place2d(fp['beam_plan'], i) for i in range(4)]
    for i, n in enumerate(B.NAMES):
        A, xh, yh, m = B.frame(i)
        sg = -1.0 if m else 1.0
        pts = []
        for x, y in feet:
            if beams[i].buffer(PM.ACCESS_D / 2).contains(Point(x, y)):
                d = np.array([x, y]) - np.asarray(A[:2], float)
                pts.append((round(float(d @ np.asarray(xh[:2], float)), 3), round(float(sg * (d @ np.asarray(yh[:2], float))), 3)))
        out[n] = pts
    VAL.mkdir(parents=True, exist_ok=True)
    (VAL / 'beam_access.json').write_text(json.dumps(out, indent=1), encoding='utf-8')
    PM.set_beam_access(out)
    return out


def key_plan(grow=0.0):
    """the centre key's plan (robot frame): a hub round the seams' crossing and four arms along the diagonals, each flaring from KEY['neck'] at
    r0 to KEY['flare'] at r1 (half widths) like a dovetail, so a piece cannot pull away from the crossing; grown by `grow`"""
    K, O = KEY, np.array(SEAM_O)
    parts = [Point(*O).buffer(K['hub_r'], 32)]
    for a in (45.0, 135.0, 225.0, 315.0):
        d, n = U(a), U(a + 90.0)
        parts.append(Polygon([tuple(O + d * K['r0'] + n * s * K['neck']) for s in (1, -1)] + [tuple(O + d * K['r1'] + n * s * K['flare']) for s in (-1, 1)]))
    g = union_all(parts).buffer(-1.0, 16, join_style=2).buffer(1.0, 16)  # outside corners R1
    return g.buffer(grow, 16, join_style=2) if grow else g


def key_screws():
    """one M3 down through each south arm into its piece (FR, RR). The north arms (FL, RL) lie under the spine fin's first foot, which holds
    them down; the fin's foot screws may pass up through the key (holes cut in it)"""
    return [tuple(np.array(SEAM_O) + U(a) * KEY['screw_r']) for a in (225.0, 315.0)]


def access_windows(room):
    """Nov 15 evening (Fernando: fewer mass-saving pockets, some larger openings for access, zip ties and leads): per deck piece up to
    WINDOW['n'] rounded slots (w x l) where the old pockets could go, at least WINDOW['sep'] apart, the first nearest the piece's middle"""
    W_ = WINDOW

    def slot(w, l):
        base = Point(0, 0).buffer(w / 2, 32)
        return union_all([affinity.translate(base, dx, 0) for dx in (-(l - w) / 2, (l - w) / 2)]).convex_hull
    sizes = [(W_['w'], W_['l']), (22.0, 40.0), (20.0, 32.0), (24.0, 24.0)]   # the largest that fits each place (the old pockets' rooms are
    out = []                                                           # roughly triangular, ~50 across)
    for n in B.NAMES:
        reg = room.intersection(piece_box(n).buffer(-SEAM_KEEP))
        if reg.is_empty:
            continue
        c = reg.centroid
        cands = []
        x0, y0, x1, y1 = reg.bounds
        for rank, (sw, sl) in enumerate(sizes):
            shapes = [affinity.rotate(slot(sw, sl), a, origin=(0, 0)) for a in ((0, 45, 90, 135) if sl > sw else (0,))]
            for x in np.arange(x0, x1, W_['step']):
                for y in np.arange(y0, y1, W_['step']):
                    for s in shapes:
                        w = affinity.translate(s, x, y)
                        if reg.contains(w):
                            cands.append((rank, math.hypot(x - c.x, y - c.y), (x, y), w))
        cands = [(d, xy, w) for _, d, xy, w in sorted(cands, key=lambda t: (t[0], t[1]))]
        got = []
        for _, xy, w in cands:
            if len(got) >= W_['n']:
                break
            if all(math.hypot(xy[0] - q[0], xy[1] - q[1]) >= W_['sep'] for q, _ in got):
                got.append((xy, w))
        out += [w for _, w in got]
    return union_all(out) if out else Polygon()


def prune_cantilevers(g, protect, sec, w=SLIVER_W):
    """remove the strips of g narrower than w that hang from the rest at one end only (they stiffen nothing), unless they carry a seat or a
    screw; the strips that join two wider regions (the rings round the openings, the rim) stay. Returns the plan and what was cut (mm2)"""
    cut = 0.0
    for _ in range(3):                                                 # a removed finger can leave another one behind
        core = g.buffer(-w / 2, 16).buffer(w / 2, 16).intersection(g)
        thin = g.difference(core.buffer(0.05))
        drop = []
        for c in getattr(thin, 'geoms', [thin]):
            if c.area < 1.0 or c.intersects(protect):
                continue
            touch = c.buffer(0.3).intersection(core)
            n_touch = len(getattr(touch, 'geoms', [touch])) if not touch.is_empty else 0
            if n_touch <= 1:
                drop.append(c)
        if not drop:
            break
        dd = union_all(drop)
        cut += dd.area
        g = g.difference(dd.buffer(0.1)).buffer(-0.5).buffer(0.5)
        if g.geom_type == 'MultiPolygon':
            g = max(g.geoms, key=lambda q: q.area)
    return g, round(cut, 1)


def round_convex(g, r, where=None):
    """g with its outside (convex) corners rounded to r: everywhere, or only inside the region `where` (Nov 17, the dovetails)"""
    if r <= 0:
        return g
    o = g.buffer(-r, 16, join_style=1).buffer(r, 16, join_style=1)
    return o if where is None else g.difference(where.difference(o))


def tab_poly(theta, side, u):
    """the dovetail tab at radius u on the seam at angle theta, reaching `side` (+-1: across the seam toward +-normal)"""
    T = TAB
    loc = Polygon([(u - T['neck'], -T['root']), (u + T['neck'], -T['root']), (u + T['flare'], T['depth']), (u - T['flare'], T['depth'])])
    loc = round_convex(loc, T['r'])                                    # Nov 17: R0.5 on its corners (the root's lie inside the lower piece)
    loc = affinity.scale(loc, 1.0, side, origin=(0, 0))
    return affinity.translate(affinity.rotate(loc, theta, origin=(0, 0)), *SEAM_O)   # u from the seams' crossing


def make_laps(decks, avoid, avoid_geom=None, no_tab=None):
    """place the laps (first radius near each nominal where the tab and a margin round it are solid deck on both sides, clear of other
    screws and of avoid_geom: the strap slots, the fins' feet over the lap screws' heads; the tab itself off no_tab: the pods' seats under the
    deck, Nov 15); returns the laps and each piece's bottom-half plan"""
    lower = dict(decks)
    laps = []
    for theta, lo, hi in SEAMS:
        nrm, O = U(theta + 90.0), np.array(SEAM_O)
        rp = decks[hi].representative_point()
        side = 1.0 if rp.distance(Point(*(O + nrm * 50))) < rp.distance(Point(*(O - nrm * 50))) else -1.0
        both = decks[lo].union(decks[hi]).buffer(max(JOINT_GAP, 0.02), join_style=2)   # (touching pieces leave a hairline in the union)
        for u0 in LAP_R:
            for du in (0, 5, -5, 10, -10, 15, -15, 20, -20, 25, -25, 30, -30):
                tab = tab_poly(theta, side, u0 + du)
                if not both.buffer(-3.0).contains(tab) or (no_tab is not None and tab.buffer(TAB['clr']).intersects(no_tab)):
                    continue
                if any(l_['tab'].distance(tab) < LAP_GAP for l_ in laps if l_['seam'] == theta):   # Nov 15 evening: 4 per seam
                    continue
                d = U(theta)
                screws = [tuple(O + d * (u0 + du + k * LAP_SCREW_DU) + nrm * side * TAB['depth'] * 0.5) for k in (-1, 1)]
                if any(Point(p).distance(Point(q)) < 9.0 for p in screws for q in avoid):
                    continue
                if avoid_geom is not None and any(avoid_geom.distance(Point(p)) < CB_D / 2 + 1.0 for p in screws):
                    continue
                laps.append(dict(seam=theta, lower=lo, upper=hi, u=u0 + du, tab=tab, screws=screws))
                lower[lo] = lower[lo].union(tab)
                sock = tab.buffer(TAB['clr'], join_style=2)
                band = affinity.translate(affinity.rotate(sbox(-400, -3 * TAB['r'], 400, 3 * TAB['r']), theta, origin=(0, 0)), *SEAM_O)
                lips = sock.buffer(3 * TAB['r']).intersection(band)    # Nov 17: round only the socket's two outside corners at the seam
                lower[hi] = round_convex(lower[hi].difference(sock), TAB['r'], lips)
                break
    return laps, lower


def deck_marks(g, fp):
    """Nov 15 (Fernando): each deck piece's number (labels.NUMBER: 1 FL, 2 FR, 3 RL, 4 RR) engraved in its top, glyphs toward the robot's front
    (read from above with the front up), where a box round it keeps DECK_MARK['keep'] off every hole, pocket, seat, tower, fin foot and edge"""
    import labels as LB
    from shapely import affinity as AF
    keep = DECK_MARK['keep']
    pts = (g['up'] + g['tw'] + g['fix'] + g['feet'] + F.pedestal_screws() + battery_clip_screws() + [p for lap in g['laps'] for p in lap['screws']]
           + [xy for _, _, xy, _ in g.get('btabs', [])])
    busy = union_all([B.place2d(union_all([fp['seats'], fp['towers']]), i) for i in range(4)] + [g['foot_plans'], union_all(strap_slots() + top_strap_slots()),
                     Point(*LEAD_HOLE[:2]).buffer(LEAD_HOLE[2] / 2), Point(*LEAD_HOLE_19[:2]).buffer(LEAD_HOLE_19[2] / 2), ped_pad(), key_plan(KEY['clr'])]
                     + [Point(p).buffer(CB_D / 2) for p in pts] + [Point(p).buffer(STAND['pad_r']) for p in g['pads']])
    out = {}
    for n, d in g['decks'].items():
        pieces, (w, h) = LB.layout(str(LB.NUMBER[n]), DECK_MARK['size'])
        free = d.buffer(-keep).difference(busy.buffer(keep))
        to_uv = lambda q: AF.affine_transform(q, [0, -1, 1, 0, 0, 0])   # noqa: E731  (x, y) -> (u, v) = (-y, x): u reads toward -y, v = +x
        reg = to_uv(free)
        c = reg.representative_point() if not reg.is_empty else None
        uv = LB.fit(reg, w, h, (c.x, c.y), margin=0.0, step=2.0, reach=250.0) if c is not None else None
        if uv is None:
            out[n] = dict(placed=False)
            continue
        x, y = uv[1], -uv[0]
        cut = LB._mark_solid(pieces, DECK_MARK['size'], (x, y, Z1), (0, 0, 1), (1, 0, 0), LB.MARK_DEPTH)
        out[n] = dict(placed=True, text=str(LB.NUMBER[n]), xy=(round(x, 1), round(y, 1)), cut=cut,
                      zone=sbox(x - h / 2, y - w / 2, x + h / 2, y + w / 2))
    return out


def owner(decks, x, y):
    return next((n for n, g in decks.items() if g.buffer(0.3).contains(Point(x, y))), None)


# ---- accessory holes (Nov 14, Fernando): zip-tie anchors and spare M3 pilots through every deck piece -----------------------------------------
ACC_PITCH = 10.0                   # v17 (Fernando, Nov 30: "reduce the number of zip ties holes and increase the number of 2.9 mm mounting screws
                                   # in a determined pattern"; his pick: a 10 mm square grid): an M3 pilot (Ø2.9, through) on every point of a
                                   # 10 mm square grid on the robot's origin, square to x / y, wherever the deck is solid and free, so a bracket
                                   # drawn to the grid fits anywhere and across the seams. v16: a 15 mm lattice + its centres + fill-ins (216)
ACC_WALL, ACC_KEEP = 2.6, 3.0      # walls: ACC_WALL from a pilot or slot to the deck's edge (both halves), ACC_KEEP off seats, laps, fin feet,
ACC_SCREW_KEEP = 6.5               # the pedestal; ACC_SCREW_KEEP round the other screws
ACC_BATTERY_KEEP = 10.0            # Nov 14: none over the battery (a screw from the top would reach the pack) nor its straps, the stand pads
ACC_TIE_LATTICE = 40.0             # v17 (Fernando: half the tie pairs, spread evenly): one pair per 40 mm lattice point where it fits (v16: 72
                                   # pairs, greedy, >= 22 mm apart), nudged by one grid step at most. Each pair's two slots sit in neighbouring
ACC_TIE_SLOT = (5.2, 2.4)          # grid cells (their centres ACC_TIE_PITCH apart, across the cable), so a slot never meets a pilot: v17 slots
ACC_TIE_PITCH = 10.0               # 5.2 x 2.4 (v16 4.6 x 2.0: tight for the tie), 3.0 mm of deck from a slot to the nearest pilot's edge
ACC_TIE_WALL = 1.5                 # a pilot's edge at least this far from a slot
HARNESS_TIE_REACH = 45.0           # v17: a tie pair on the deck within this of each pod's harness exit (pod_rx.HARNESS_GUIDE: where the motor
                                   # leads come up through the deck's opening), placed before the lattice's


def harness_exits():
    """v17: each pod's harness guide exit (robot plan, nominal): where its motor leads come up through the deck's opening"""
    e, _ = R.harness_guide_exit()
    return {n: tuple(B.place2d(Point(float(e[0]), float(e[1])), i).coords[0]) for i, n in enumerate(B.NAMES)}


def grid_pilot(x, y):
    """Dec 4 (Fernando: "more than 10 mm of thread should be a pass-through hole of 3.2 ... the first deck 20 mm thick: every hole 10 x 3.2
    pass-through and 10 x 2.9 for thread"): a grid pilot has no screw of its own, and what screws into it comes from above (cradles, stands),
    so its thread is the top M3_THREAD_MAX (Ø M3_PILOT) and the rest of the deck under it a Ø M3_RELIEF_D bore, a 45 deg step between (as
    hardware.relieve's). A screw from above threads at most 10 mm, whatever its length"""
    zt = Z1 - M3_THREAD_MAX
    return (W.cyl(M3_PILOT / 2, M3_THREAD_MAX + 1.0, (x, y, zt + (M3_THREAD_MAX + 1.0) / 2))
            + W.cyl(M3_RELIEF_D / 2, zt - Z0 + 1.0, (x, y, (Z0 - 1.0 + zt) / 2))
            + b.Solid.make_cone(M3_RELIEF_D / 2, M3_PILOT / 2, (M3_RELIEF_D - M3_PILOT) / 2, b.Plane(origin=(x, y, zt - 1e-3), z_dir=(0, 0, 1))))


def accessory_holes(g, fp):
    """plan positions and cutters per piece: zip-tie pairs (two ACC_TIE_SLOT slots ACC_TIE_PITCH apart across the cable: the tie goes down one,
    under the bridge, up the other) on a 30 mm lattice, then M3 pilots on the 10 mm grid, all straight through the 20 mm deck (along the print
    axis; Dec 4: each the top 10 mm Ø2.9, the bottom 10 Ø3.2, grid_pilot)"""
    seats = union_all([B.place2d(union_all([fp['seats'], fp['towers']]), i) for i in range(4)])
    pts = g['up'] + g['tw'] + g['fix'] + g['feet'] + F.pedestal_screws() + [p for lap in g['laps'] for p in lap['screws']] + battery_clip_screws()
    avoid = union_all([seats.buffer(ACC_KEEP), ped_pad(ACC_KEEP), g['foot_plans'].buffer(ACC_KEEP), g['foot_keys'].buffer(ACC_KEEP + F.FOOT_KEY['clr']),
                       union_all(strap_slots()).buffer(ACC_BATTERY_KEEP), Point(*LEAD_HOLE[:2]).buffer(LEAD_HOLE[2] / 2 + ACC_BATTERY_KEEP),
                       Point(*LEAD_HOLE_19[:2]).buffer(LEAD_HOLE_19[2] / 2 + ACC_KEEP + 2.0),
                       union_all(top_strap_slots()).buffer(ACC_KEEP + 2.0), battery_top_plan(-3.0)]   # v18: the old pack's place is open
                                                                       # (only its slots, clip pilots, lead hole kept); a few pilots under the new
                                                                       # pack's edges are fine, none mid-pack
                      + [lap['tab'].buffer(ACC_KEEP + TAB['clr']) for lap in g['laps']] + [Point(p).buffer(ACC_SCREW_KEEP) for p in pts]
                      + [Point(p).buffer(STAND['pad_r'] + ACC_KEEP) for p in g['pads']]
                      + [tab_plan(ang, bumper_rb(g['r_deck'])).buffer(ACC_KEEP) for _, ang, _, _ in g.get('btabs', [])]
                      + [m['zone'].buffer(ACC_KEEP) for m in g.get('marks', {}).values() if m.get('placed')]
                      + [key_plan(KEY['clr'] + ACC_KEEP)] + g.get('acc_avoid', []))
    cutters, count, points = {}, {}, {}
    sl_x = sbox(-ACC_TIE_SLOT[0] / 2, -ACC_TIE_SLOT[1] / 2, ACC_TIE_SLOT[0] / 2, ACC_TIE_SLOT[1] / 2)   # cable along x: slots long in x
    P, h = ACC_PITCH, ACC_TIE_PITCH / 2
    for n, d in g['decks'].items():
        ok = d.intersection(g['lower'][n]).buffer(-ACC_WALL).difference(avoid)
        x0, y0, x1, y1 = d.bounds
        cut, ties, slots, pil_pts = [], [], [], []

        def pair(c, deg):                                                              # the two slots of a pair centred at c
            if deg == 0.0:
                return [affinity.translate(sl_x, c[0], c[1] + k * h) for k in (-1, 1)]
            return [affinity.translate(affinity.rotate(sl_x, 90, origin=(0, 0)), c[0] + k * h, c[1]) for k in (-1, 1)]

        def free(sl):
            return all(ok.contains(q) for q in sl) and not any(q.distance(t) < 3.0 for q in sl for t in slots)
        harness = []
        for pod, (ex, ey) in harness_exits().items():                                  # v17: a pair beside each pod's harness exit
            if not d.buffer(HARNESS_TIE_REACH).contains(Point(ex, ey)):
                continue
            cands = []
            for gx in np.arange(math.floor((ex - HARNESS_TIE_REACH) / P) * P, ex + HARNESS_TIE_REACH + 1e-6, P):
                for gy in np.arange(math.floor((ey - HARNESS_TIE_REACH) / P) * P, ey + HARNESS_TIE_REACH + 1e-6, P):
                    for c, deg in (((gx + P / 2, gy), 0.0), ((gx, gy + P / 2), 90.0)):
                        dd = math.hypot(c[0] - ex, c[1] - ey)
                        if dd <= HARNESS_TIE_REACH:
                            cands.append((dd, c, deg))
            for dd, c, deg in sorted(cands):
                sl = pair(c, deg)
                if free(sl):
                    cut += [B.solid_of(q, Z0 - 1.0, Z1 + 1.0) for q in sl]
                    slots += sl
                    ties.append((float(c[0]), float(c[1]), deg))
                    harness.append(dict(pod=pod, at=[round(float(c[0]), 1), round(float(c[1]), 1)], from_exit_mm=round(dd, 1)))
                    break
        L_ = ACC_TIE_LATTICE
        for X in np.arange(math.floor(x0 / L_) * L_, x1 + 1e-6, L_):                          # tie pairs on the lattice
            for Y in np.arange(math.floor(y0 / L_) * L_, y1 + 1e-6, L_):
                done = False
                for dx, dy in ((0, 0), (P, 0), (-P, 0), (0, P), (0, -P), (P, P), (-P, P), (P, -P), (-P, -P)):
                    for deg in (0.0, 90.0):                                                    # the cable along x (slots at y +- 5) / along y
                        c = (X + dx + P / 2, Y + dy) if deg == 0.0 else (X + dx, Y + dy + P / 2)
                        sl = pair(c, deg)
                        if free(sl):
                            cut += [B.solid_of(q, Z0 - 1.0, Z1 + 1.0) for q in sl]
                            slots += sl
                            ties.append((float(c[0]), float(c[1]), deg))
                            done = True
                            break
                    if done:
                        break
        for x in np.arange(math.floor(x0 / P) * P, x1 + 1e-6, P):                             # pilots on the grid
            for y in np.arange(math.floor(y0 / P) * P, y1 + 1e-6, P):
                q = Point(x, y)
                if ok.contains(q.buffer(M3_PILOT / 2, 16)) and not any(t.distance(q) < M3_PILOT / 2 + ACC_TIE_WALL for t in slots):
                    pil_pts.append((float(x), float(y)))
        cut += [grid_pilot(x, y) for x, y in pil_pts]
        cutters[n], count[n] = cut, dict(tie_pairs=len(ties), m3_pilots=len(pil_pts), harness_ties=harness)
        points[n] = dict(ties=ties, pilots=pil_pts)                                            # Nov 18: for the electrics' cradles
    return dict(cutters=cutters, count=count, points=points)


# ---- the bumper's tabs ---------------------------------------------------------------------------------------------------------------------
def tab_plan(ang, rb):
    """a tab's plan (with its gusset: the same footprint) at angle ang: r_in .. the bumper's inside, w wide"""
    T = BTAB
    p = sbox(T['r_in'], -T['w'] / 2, rb + 0.5, T['w'] / 2)
    return affinity.rotate(p, ang, origin=(0, 0))


def bumper_tabs(g, fp):
    """per quarter, up to BTAB['per_quarter'] tab angles where the tab's plan keeps clear of the pods (moving: swept, all heights; static), the
    fin feet's counterbores and the stand pads, and its screw lands on deck ACC_WALL + 1.5 inside a piece; near the quarter's 1/6, 1/2, 5/6
    points, >= min_sep deg apart. Returns [(quarter, angle, (x, y) screw, deck piece)]"""
    T, rb = BTAB, bumper_rb(g['r_deck'])
    obst = union_all([B.place2d(fp['moving'], i).buffer(BTAB_CLR_MOVING) for i in range(4)]
                     + [B.place2d(fp['pod_static'], i).buffer(BTAB_CLR_STATIC) for i in range(4)]
                     + [Point(p).buffer(CB_D / 2 + 2.0) for p in g['feet']] + [Point(p).buffer(STAND['pad_r'] + 2.0) for p in g['pads']]
                     + [b_.buffer(2.0) for b_ in top_strap_slots()]   # Dec 6: the pack's straps run under the deck's rim there
                     + [sbox(x0, y0, x1, y1).buffer(2.0) for x0, x1, y0, y1 in battery_top_boxes()[-3:-1]])
    out = []
    for n in B.NAMES:
        a0, a1 = QUAD[n]
        ok = []
        for ang in np.arange(a0 + T['end_keep'], a1 - T['end_keep'] + 1e-6, T['step']):
            if tab_plan(ang, rb).intersects(obst):
                continue
            sx, sy = T['screw_r'] * U(ang)
            piece = next((m for m, d in g['decks'].items() if d.buffer(-(M3_PILOT / 2 + ACC_WALL + 1.5)).contains(Point(sx, sy))), None)
            if piece:
                ok.append((float(ang), (float(sx), float(sy)), piece))
        chosen = []
        for f in (1 / 6, 1 / 2, 5 / 6):
            tgt = a0 + f * (a1 - a0)
            cand = [c for c in ok if all(abs(c[0] - q[0]) >= T['min_sep'] for q in chosen)]
            if cand and len(chosen) < T['per_quarter']:
                chosen.append(min(cand, key=lambda c: abs(c[0] - tgt)))
        out += [(n, a, xy, pc) for a, xy, pc in sorted(chosen)]
    return out


def bumper_pockets(rb):
    """Dec 1 later: plan pockets for the flush wall's inside, round what of the pods (static: the outer hangers, their pivot bolts' heads) comes
    within BUMPER_POD_CLR + 2 of it between the bumper's bottom and the deck: each piece's plan hull + BUMPER_POD_CLR (robot frame)"""
    zc, h = sum(BUMPER_Z) / 2, BUMPER_Z[1] - BUMPER_Z[0]
    band = W.cyl(rb + BUMPER_T + 5.0, h, (0, 0, zc)) - W.cyl(rb - BUMPER_POD_CLR - 2.0, h + 2.0, (0, 0, zc))
    hulls = []
    for st, _ in pods_placed(0.0).values():
        for k, s in st.items():
            if not W.near(s, band, 0.0):
                continue
            g = B.proj(s & band, True, tol=0.05)
            if g is not None and g.area > 0.05:
                hulls.append(g.convex_hull)
    pk = union_all([q.buffer(BUMPER_POD_CLR, 32) for q in hulls]) if hulls else None
    return pk


def bumper_wall(n, rb):
    """Dec 1 later: a quarter's wall, true cylinders, with its shiplap halves at the seams (BUMPER_LAP): the outer half on past a1, the inner
    half back past a0, the full wall between"""
    a0, a1 = QUAD[n]
    L, gap, clr = BUMPER_LAP['L'], BUMPER_LAP['gap'], BUMPER_LAP['clr']
    rm, h, zc = rb + BUMPER_T / 2, BUMPER_Z[1] - BUMPER_Z[0], sum(BUMPER_Z) / 2
    deg = lambda u: math.degrees(u / rm)                               # noqa: E731  arc (mid wall) -> degrees
    ring = lambda r0, r1: W.cyl(r1, h, (0, 0, zc)) - W.cyl(r0, h + 2.0, (0, 0, zc))   # noqa: E731
    sec = lambda s0, s1: B.prism(sector(s0, s1, rb + BUMPER_T + 20.0), BUMPER_Z[0] - 1.0, BUMPER_Z[1] + 1.0)   # noqa: E731
    full = ring(rb, rb + BUMPER_T) & sec(a0 + deg(L / 2), a1 - deg(L / 2))
    outer = ring(rm + clr / 2, rb + BUMPER_T) & sec(a1 - deg(L / 2) - 0.5, a1 + deg(L / 2 - gap))
    inner = ring(rb, rm - clr / 2) & sec(a0 - deg(L / 2 - gap), a0 + deg(L / 2) + 0.5)
    return (full + outer + inner).clean()


def bumper_quarter(n, tabs, rb, pockets=None):
    """a bumper quarter: the 3 mm wall (z BUMPER_Z, its outside flush with the deck's edge, shiplapped to its neighbours) and its tabs (t thick
    under the deck, a 45 deg gusset under each), screw holes; the pockets round the pods' hangers (bumper_pockets)"""
    T = BTAB
    q = bumper_wall(n, rb)                                             # Dec 1: true cylinders (the plan's 256-gon left facet corners at the
    zt = BUMPER_Z[1]                                                   # brackets' joins: no fillet)
    zb = zt - T['t']
    for qn, ang, (sx, sy), _ in tabs:
        if qn != n:
            continue
        sec = [(rb + 1.0, zb - T['gusset']), (rb + 1.0, zt), (T['r_in'], zt), (T['r_in'], zb), (rb - T['gusset'], zb)]   # radial section (r, z)
        tab = b.extrude(b.Plane.XZ * b.Polygon(*sec, align=None), amount=T['w'] / 2, both=True)
        tab = tab.rotate(b.Axis.Z, ang)
        try:
            tab = b.fillet([e for e in tab.edges() if e.center().Z > zb - 0.01 and math.hypot(e.center().X, e.center().Y) < rb - 0.5
                            and abs(e.position_at(1).Z - e.position_at(0).Z) > 1.0], 1.5)    # the tab's two inner vertical corners
        except Exception:                                              # noqa: BLE001
            pass
        q = (q + tab).clean()
        u = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
        joins = [e for e in q.edges() if abs(e.position_at(1).Z - e.position_at(0).Z) > 1.0                  # Dec 1: the bracket's side
                 and all(abs(math.hypot(*tuple(e.position_at(t))[:2]) - rb) < 0.05 for t in (0, 0.5, 1))          # edges on the wall's inner
                 and abs(float(np.cross(u, tuple(e.center())[:2]))) < T['w'] / 2 + 0.5                            # face: filleted
                 and float(np.dot(u, tuple(e.center())[:2])) > 0]
        for r in BTAB_FILLET + (1.0,):
            try:
                out = b.fillet(joins, r)
                if out.is_valid and len(out.solids()) == 1:
                    q = out
                    BUMPER_FILLETS[f'{n}_{ang:g}'] = dict(edges=len(joins), r=r)
                    break
            except Exception:                                          # noqa: BLE001
                pass
        else:
            BUMPER_FILLETS[f'{n}_{ang:g}'] = dict(edges=len(joins), r=None)
        q = q - W.cyl(M3_CLR / 2, T['t'] + 2.0, (sx, sy, zb + T['t'] / 2)) - W.cyl(CB_D / 2, 2.9 + 0.1, (sx, sy, zb + 2.9 / 2 - 0.05))
    if pockets is not None:
        q = q - B.solid_of(pockets, BUMPER_Z[0] - 1.0, BUMPER_Z[1] + 1.0)
    return q.clean()


def bumper_seam_report(parts, rb, pockets):
    """Dec 1 later: the shiplaps (each pair's gaps: tip to wall, half to half) and the pockets (where, the wall left outside them)"""
    seams = {}
    for n in B.NAMES:
        m = next(k for k, (a0, _) in QUAD.items() if abs(a0 - QUAD[n][1] % 360) < 1e-6)   # its neighbour counter-clockwise
        a, c = parts[f'bumper_{n}'], parts[f'bumper_{m}']
        seams[f'{n}/{m} at {QUAD[n][1] % 360:g} deg'] = dict(gap_mm=round(a.distance_to(c), 3), overlap_mm3=round(W.overlap(a, c), 3) if W.near(a, c, 0.0) else 0.0)
    pk = []
    for p in getattr(pockets, 'geoms', [pockets]) if pockets is not None else []:
        r_out = max(math.hypot(*c) for c in p.exterior.coords)
        cx, cy = p.centroid.coords[0]
        pk.append(dict(deg=round(math.degrees(math.atan2(cy, cx)) % 360, 1), r_out=round(r_out, 2), wall_left_mm=round(rb + BUMPER_T - r_out, 2),
                       arc_mm=round(p.length / 2, 1)))
    return dict(lap=BUMPER_LAP, seams=seams, pockets=pk, pocket_clr=BUMPER_POD_CLR,
                note='outside flush with the deck (r_deck); a shiplap at each seam: the visible joints are the 0.2 hairlines at the laps\' tips')


BUMPER_FILLETS = {}                # Dec 1: per tab, the joins filleted and the radius taken (the checks' bumper report)


def bumper_driver_report(parts, tabs):
    """Dec 1: a straight driver (BTAB_DRIVER: radius, length) up to each bumper screw's head from below: its smallest gap to every base part"""
    zb = BUMPER_Z[1] - BTAB['t']
    rd, ld = BTAB_DRIVER
    gaps = {}
    for qn, ang, (sx, sy), _ in tabs:
        drv = W.cyl(rd, ld, (sx, sy, zb - 1.0 - ld / 2))               # from 1 mm under the tab (the counterbore's rim above is the head's)
        below = P_box(sx - 30, sx + 30, sy - 30, sy + 30, zb - 1.0 - ld - 5.0, zb - 0.5)   # what lies below the tab (its own underside,
        near = {k: v & below for k, v in parts.items() if W.near(v, drv, 5.0)}            # right over the driver, left out)
        gaps[f'{qn}_{ang:g}'] = min([(round(W.min_dist(drv, v), 2), k) for k, v in near.items() if v is not None and v.volume > 1e-6] or [(99.0, None)])
    return dict(driver=f'r {rd:g}, {ld:g} long, straight down from 1 mm under the tab', min_gap_mm=min(g[0] for g in gaps.values()), per_screw=gaps)


# ---- solids ------------------------------------------------------------------------------------------------------------------------------
def snap(g):
    """a plan outline snapped to a 0.01 mm grid before it is extruded (Nov 15 audit: the booleans left a 0.0003 mm hole in deck_FR's plan,
    four zero-area faces that failed the validity check once the part was meshed)"""
    import shapely
    return shapely.set_precision(g, 0.01)


def drill(parts, decks, cutter, every=False):
    """cut `cutter` from the deck piece(s) it actually overlaps (every=True: all of them, for a hole on or near a seam). Nov 14 audit: an exact
    overlap, not a bounding-box test: the lower pieces' dovetail tabs reach across the seams, so a box test let FL take FR's pilots"""
    for n in decks:
        s = parts[f'deck_{n}']
        if W.near(s, cutter, 0.0) and W.overlap(s, cutter) > 1e-3:
            parts[f'deck_{n}'] = s - cutter
            if not every:
                return


def decks_valid(parts, stage):
    """Dec 4: stop at the first stage that leaves a deck piece broken (one Dec 4 boolean left deck_RR as 263 invalid solids and the check
    then ran for 9 h on it)"""
    bad = {k: (len(v.solids()), bool(v.is_valid)) for k, v in parts.items() if k.startswith('deck_') and (len(v.solids()) != 1 or not v.is_valid)}
    print('decks after', stage, 'OK' if not bad else f'BROKEN {bad}', flush=True)
    if bad:
        raise SystemExit(f'deck piece broken after {stage}: {bad}')


def build(fp):
    """the base's printed parts, its hardware, the bought items it carries (the battery, straps) and the layout"""
    g = layout(fp)
    decks = g['decks']
    parts, hw, info = {}, {}, {}
    for n, pl in decks.items():
        s = (B.prism(snap(g['lower'][n]), Z0, ZL) + B.prism(snap(pl), ZL, Z1)).clean()
        top = [e for e in s.edges() if all(abs(e.position_at(t).Z - Z1) < 1e-3 for t in (0, 0.5, 1))]
        info[n] = 'top edges sharp (refused)'
        for r in (1.5, 1.0, 0.6):
            try:
                out = b.fillet(top, r)
                if out.is_valid and len(out.solids()) == 1:
                    s, info[n] = out, f'top edges R{r:g}'
                    break
            except Exception:                                              # noqa: BLE001
                pass
        else:
            try:
                out = b.chamfer(top, 0.8)
                if out.is_valid:
                    s, info[n] = out, 'top edges chamfer 0.8'
            except Exception:                                              # noqa: BLE001
                pass
        parts[f'deck_{n}'] = s
    for k, lap in enumerate(g['laps']):                                # the laps: down through the upper piece's top half into the tab
        for j, (x, y) in enumerate(lap['screws']):
            lo, hi = f'deck_{lap["lower"]}', f'deck_{lap["upper"]}'
            parts[hi] = parts[hi] - W.cyl(M3_CLR / 2, Z1 - ZL + 0.2, (x, y, (Z1 + ZL) / 2)) - W.cyl(CB_D / 2, 3.0, (x, y, Z1 - 1.45))
            parts[lo] = parts[lo] - W.cyl(LAP_PILOT / 2, ZL - Z0 + 0.2, (x, y, (ZL + Z0) / 2)) - H.hex_recess((x, y, Z0), (0, 0, 1))
            hw[f'bolt_lap_{k}_{j}'] = H.pan_screw((x, y, Z1 - 2.9), (0, 0, -1), LAP_SCREW_L)   # (Nov 15 evening: a flush hex recess under the
                                                                       # tab for an optional nut, with a longer screw; the pilot threads without)
    through = lambda d, x, y: W.cyl(d / 2, Z1 - Z0 + 1, (x, y, (Z0 + Z1) / 2))   # noqa: E731
    lugs = [tuple(B.place2d(Point(*PM.LUG_BOLT), i).coords[0]) for i in range(4)]
    for x, y in g['up'] + g['fix']:                                    # hangers, beams, the towers' short screws: the threads in the deck
        lug = any(math.dist((x, y), q) < 0.01 for q in lugs)           # (10-15 mm: Ø2.9); Dec 1 (Fernando): the lug bolt (M3 x 50) Ø3.0
        drill(parts, decks, through(M3_LONG_PILOT if lug else M3_PILOT, x, y))
    for x, y in g['tw']:                                               # the hangers' long bolts pass up through the deck into the towers
        drill(parts, decks, through(M3_CLR, x, y))
    for k, (x, y) in enumerate(g['feet']):                             # the fins' feet: M3 x 30 up through the deck (counterbored below)
        drill(parts, decks, through(M3_CLR, x, y) + W.cyl(CB_D / 2, 3.0, (x, y, Z0 + 1.45)), every=True)
        hw[f'bolt_fin_{k}'] = H.pan_screw((x, y, Z0 + 2.9), (0, 0, 1), F.FIN_SCREW_L)
    for x, y in F.pedestal_screws():                                   # v17: the pedestal's four M3 x 14 (grid points), through the deck
        drill(parts, decks, through(M3_PILOT, x, y))
    for k in g['foot_key_list']:                                       # v17: the pockets for the fins' keys (deck top; Dec 7: the pedestal's gone)
        drill(parts, decks, B.solid_of(k.buffer(F.FOOT_KEY['clr'], 16), Z1 - F.FOOT_KEY['depth'], Z1 + 1.0))
    g['btabs'] = bumper_tabs(g, fp)                                   # the bumper's tabs under the rim, an M3 up into the deck each
    for k, (qn, ang, (x, y), piece) in enumerate(g['btabs']):
        parts[f'deck_{piece}'] = parts[f'deck_{piece}'] - through(M3_PILOT, x, y)
        hw[f'bolt_bumper_{k}'] = H.pan_screw((x, y, BUMPER_Z[1] - BTAB['t'] + 2.9), (0, 0, 1), BTAB['screw_L'])
    # Nov 15: the pods' alignment pockets (the towers' bosses into the top, the hangers' and beams' into the underside)
    for i in range(4):
        drill(parts, decks, B.solid_of(B.place2d(fp['align_top'], i).buffer(PM.ALIGN_CLR, 16), Z1 - PM.ALIGN_DEPTH, Z1 + 1.0), every=True)
        drill(parts, decks, B.solid_of(B.place2d(fp['align_bottom'], i).buffer(PM.ALIGN_CLR, 16), Z0 - 1.0, Z0 + PM.ALIGN_DEPTH), every=True)
    # Nov 15 evening: the centre key, flush in a recess over the seams' crossing; one M3 x 16 down through each arm into its piece (a flush hex
    # recess under the deck for an optional nut, as the laps)
    kz0 = Z1 - KEY['depth']
    drill(parts, decks, B.solid_of(key_plan(KEY['clr']), kz0, Z1 + 1.0), every=True)
    key = B.solid_of(key_plan(), kz0, Z1)
    try:
        key = b.fillet([e for e in key.edges() if all(abs(e.position_at(t).Z - Z1) < 1e-3 for t in (0, 0.5, 1))], 0.6)
    except Exception:                                                  # noqa: BLE001
        pass
    for k, (x, y) in enumerate(key_screws()):
        key = key - W.cyl(M3_CLR / 2, KEY['depth'] + 1.0, (x, y, (kz0 + Z1) / 2)) - W.cyl(CB_D / 2, 3.0, (x, y, Z1 - 1.45))
        drill(parts, decks, W.cyl(M3_PILOT / 2, kz0 - Z0 + 0.2, (x, y, (kz0 + Z0) / 2)) + H.hex_recess((x, y, Z0), (0, 0, 1)))
        hw[f'bolt_key_{k}'] = H.pan_screw((x, y, Z1 - 2.9), (0, 0, -1), LAP_SCREW_L)
    kp = key_plan()
    for x, y in g['feet']:                                             # fin feet's screws that pass up through the key
        if kp.buffer(M3_CLR / 2).intersects(Point(x, y)):
            key = key - W.cyl(M3_CLR / 2, KEY['depth'] + 1.0, (x, y, (kz0 + Z1) / 2))
    parts['deck_key'] = key
    decks_valid(parts, 'screws, keys, pockets')
    # Nov 15: each piece's number in its top (before the accessory holes, which keep off it)
    g['marks'] = deck_marks(g, fp)
    for n, m in g['marks'].items():
        if m['placed']:
            parts[f'deck_{n}'] = parts[f'deck_{n}'] - m['cut']
    # Dec 3 (Fernando: a small relief for every holder, "so we don't get lost in a sea of holes"): each electrical holder's outline and name
    # engraved in the deck's top, the battery's outline in its underside (where its clips go)
    import electrical as EL
    (bl, bw_, _), (bcx, bcy) = BATTERY['size'], BATTERY['xy']
    seams = union_all([sbox(SEAM_O[0] - 1.5, -500, SEAM_O[0] + 1.5, 500), sbox(-500, SEAM_O[1] - 1.5, 500, SEAM_O[1] + 1.5)])   # Dec 4
    for c in (EL.mark_cutter(EL.holder_marks(1) + [(battery_top_plan(), 'BATT'), (F.pedestal_plan(), '')], Z1, keep_off=seams)   # v18: the pack's
              # place on top; Dec 7: the lidar pedestal's flange outline (its key and pocket gone; no label, the flange covers it),
              + EL.mark_cutter(EL.holder_marks(0), Z0, top=False, keep_off=seams)):   # the converters' plates under the deck (v17: the pack's outline)
        drill(parts, decks, c, every=True)
    decks_valid(parts, 'numbers and holder marks')
    # the battery: clip screws' pilots, strap slots, the lead's hole (its edges chamfered), all through the deck
    for x, y in battery_clip_screws():                                 # Dec 1: 7 mm of thread (M3 x 10 through the 3 mm tab): Ø2.85
        drill(parts, decks, through(M3_SHORT_PILOT, x, y))
    for s in strap_slots() + top_strap_slots():                       # v18: v17's slots kept (Fernando, Dec 5), the new pack's added
        drill(parts, decks, B.solid_of(s, Z0 - 1.0, Z1 + 1.0), every=True)
    for hx, hy, hd in (LEAD_HOLE, LEAD_HOLE_19):                       # v18: + the 19 V's leads
        lead_cut = (through(hd, hx, hy) + b.Solid.make_cone(hd / 2 + 1.5, hd / 2, 1.5, b.Plane(origin=(hx, hy, Z1 - 1.5 + 1e-3), z_dir=(0, 0, -1))).moved(b.Location((0, 0, 1.5)))
                    + b.Solid.make_cone(hd / 2 + 1.5, hd / 2, 1.5, b.Plane(origin=(hx, hy, Z0 - 1e-3), z_dir=(0, 0, 1))))
        drill(parts, decks, lead_cut, every=True)
    # service stand: a socket for the stand's peg in each pad (from the underside, along the print axis)
    for x, y in g['pads']:
        drill(parts, decks, W.cyl(STAND['socket_d'] / 2, STAND['socket_h'] + 1.0, (x, y, Z0 + STAND['socket_h'] / 2)))
    acc = accessory_holes(g, fp)                                       # zip-tie pairs and spare M3 pilots on a grid
    for n, cutters in acc['cutters'].items():
        if cutters:
            parts[f'deck_{n}'] = parts[f'deck_{n}'] - b.Compound(cutters)
    decks_valid(parts, 'battery holes and the accessory grid')
    g['accessory'] = acc['count']
    g['accessory_pts'] = acc['points']                                 # Nov 18: where electrical.py's cradles screw / tie down
    for k, (x, y) in enumerate(F.pedestal_screws()):                   # v17: the pedestal's screws, on the 10 mm grid (drilled above)
        if abs(x / ACC_PITCH - round(x / ACC_PITCH)) > 1e-6 or abs(y / ACC_PITCH - round(y / ACC_PITCH)) > 1e-6:
            raise SystemExit(f'the pedestal screw at ({x}, {y}) is not on the deck grid')
        hw[f'bolt_pedestal_{k}'] = H.pan_screw((x, y, Z1 + F.PED_FLANGE_T), (0, 0, -1), 14.0)
    rb = bumper_rb(g['r_deck'])
    g['bumper_pockets'] = bumper_pockets(rb)
    for n in B.NAMES:                                                  # bumper quarters hung on the deck's rim (one per quarter)
        parts[f'bumper_{n}'] = bumper_quarter(n, g['btabs'], rb, g['bumper_pockets'])
    parts['pedestal'] = F.build_pedestal()
    hw.update(F.lidar_screw_solids())                                   # Nov 30: the A2's M3 x 8 up through the pedestal's top plate
    parts.update(g['fins'])
    parts['support_spine'] = F.spine_cable_relief(parts['support_spine'])   # v18: clear of the lidar's cable (fins.LIDAR_CABLE)
    bp, bb, bh = battery_top_parts([p for v in g['accessory_pts'].values() for p in v['pilots']])   # v18: on the deck's top
    parts.update(bp)
    hw.update(bh)
    bb['lead_lidar'] = F.lidar_cable()                                  # v18: the A2's cable out of its back
    # Dec 4 (Fernando: no more than 10 mm of thread, the rest Ø3.2): the relief in every printed base part from the screw records (the base's
    # own and the pods' screws up into the deck), measured on the solids (the pods' own parts get theirs in pod_mid.build)
    recs = [dict(r, name=k) for k, r in ((k, H.from_solid(s, k)) for k, s in hw.items()) if r is not None] + pod_screw_recs()
    up = H.bed_up_of()
    parts, g['thread_relief'] = H.relieve(parts, recs, printed=lambda n: up(n) is not None)
    decks_valid(parts, 'thread relief')
    g.update(rb=rb, info=info, bought=bb)
    return parts, hw, g


# ---- checks --------------------------------------------------------------------------------------------------------------------------------
def deck_dovetail_check(parts, g):
    """Dec 6 (Fernando: "there is a large hole next to dovetail, check integrity of all dovetails"): on the built solids, for every lap: the
    tab (lower piece, mid tab layer), the cover over it (upper piece, mid cover layer) and the socket's walls (upper piece, mid tab layer, a 3
    mm band round the socket): plastic missing against the plain shapes less the lap's own two screw holes (mm2); and every hole through the
    deck wholly inside one piece (its wall to the seams)"""
    zt, zc = (Z0 + ZL) / 2, (ZL + Z1) / 2
    sec = {}
    for n in B.NAMES:
        sec[n] = (B.proj(parts[f'deck_{n}'], True, zt - 0.05, zt + 0.05), B.proj(parts[f'deck_{n}'], True, zc - 0.05, zc + 0.05))
    rows, bad = [], []
    for lap in g['laps']:
        lo, hi, t = lap['lower'], lap['upper'], lap['tab']
        own = union_all([Point(p).buffer(M3_CLR / 2 + 0.05, 32) for p in lap['screws']])
        want_t = t.difference(own)
        sock = t.buffer(TAB['clr'], join_style=2)
        want_s = sock.buffer(3.0, join_style=2).difference(sock).intersection(g['lower'][hi]).difference(own)
        want_c = want_t.intersection(g['decks'][hi])                    # the cover: the tab less its root (that 1 mm lies in the lower piece)
        miss = dict(tab=round(want_t.difference(sec[lo][0]).area, 1), cover=round(want_c.difference(sec[hi][1]).area, 1),
                    socket_walls=round(want_s.difference(sec[hi][0]).area, 1))
        c = t.centroid
        row = dict(seam_deg=lap['seam'], lower=lo, upper=hi, r=lap['u'], at=[round(c.x, 1), round(c.y, 1)], missing_mm2=miss)
        rows.append(row)
        if max(miss.values()) > 1.0:
            bad.append(row)
    holes = {}
    for nm, (hx, hy, hd) in (('LEAD_HOLE', LEAD_HOLE), ('LEAD_HOLE_19', LEAD_HOLE_19)):
        circ = Point(hx, hy).buffer(hd / 2, 64)
        inside = [n for n in B.NAMES if g['decks'][n].buffer(0.01).contains(circ)]
        seam_wall = min(abs(hx - SEAM_O[0]), abs(hy - SEAM_O[1])) - hd / 2
        tab_gap = min(circ.distance(l_['tab']) for l_ in g['laps'])
        holes[nm] = dict(xy=[hx, hy], d=hd, in_piece=inside[0] if inside else None, wall_to_seam_mm=round(seam_wall, 1), gap_to_nearest_tab_mm=round(tab_gap, 1))
        if not inside or seam_wall < 3.0 or tab_gap < LAP_HOLE_KEEP:
            bad.append(dict(hole=nm, **holes[nm]))
    return dict(laps=rows, holes=holes, damaged=bad,
                note='missing: the plain tab (less its two screw holes) not plastic in the tab layer of the lower piece / the cover layer of the '
                     'upper piece; socket_walls: a 3 mm band round the socket in the upper piece\'s tab layer. > 1 mm2 (or a hole across a seam, '
                     'or nearer a tab than LAP_HOLE_KEEP) is listed as damaged')


def compound(d, skip=()):
    return b.Compound([v for k, v in d.items() if not k.startswith(skip)])


def stand_report(g, fp):
    """how high the stand must hold the deck for a pod to drop out and slide out under the bumper: the dropping part of a pod (everything but
    its towers, plungers, springs and their bolts) at droop, robot z"""
    st, mv = pods_placed(R.A_DROOP)['FL']
    drop = {k: v for k, v in {**st, **mv}.items() if not k.startswith(STAYS + ('plunger', 'spring') + WHEEL_PARTS)}
    bb = compound(drop).bounding_box()                                  # the wheel: its revolved envelope (padded boxes of turned rollers)
    env = R.wheel_envelope(None)
    ya, za = (float(v) for v in R.P.rot_pt((0.0, 0.0), R.A_DROOP))
    top = max(bb.max.Z, za + env.bounds[3] + R_WHEEL)
    bot = min(bb.min.Z, za - env.bounds[3] + R_WHEEL)
    h = top - bot
    lift = h - BUMPER_Z[0] + 5.0                                     # the pod, set down on the bench, passes 5 mm under the bumper
    return dict(pads_xy=[[round(v, 1) for v in p] for p in g['pads']], n_pads=len(g['pads']), pad_d=2 * STAND['pad_r'],
                socket=f"Ø{STAND['socket_d']:g} through the deck (a Ø8 peg from below)",
                pod_drop_part_height_mm=round(h, 1), lift_over_floor_mm=round(lift, 1), pad_height_over_bench_mm=round(Z0 + lift, 1),
                note='the robot on four pegs, its normal floor lifted by lift_over_floor_mm: a pod (or the battery) lowered onto the bench '
                     'slides out radially under the bumper between two pegs')


def check(parts, hw, g, fp):
    decks = g['decks']
    mv_plan = [B.place2d(fp['moving'], i) for i in range(4)]
    st_plan = [B.place2d(union_all([fp['pod_static'], fp['towers']]), i) for i in range(4)]
    r_m = max(rmax(q) for q in mv_plan)
    rep = dict(layout=dict(D=B.D_WHEEL, slide=B.SLIDE, deck_z=[Z0, Z1], deck_z_v14=[40.0, 62.0], r_deck=g['r_deck'], r_hold=g['r_hold'],
                           r_opening=g['r_open'], r_moving=round(r_m, 1), bumper_inside_r=g['rb'], robot_diameter=round(2 * (g['rb'] + BUMPER_T), 1),
                           robot_diameter_v14=450.3, bumper_to_moving_mm=round(g['rb'] - r_m, 1), opening_clearance_mm=CLR))
    pair = lambda i, j: round(union_all([mv_plan[i], st_plan[i]]).distance(union_all([mv_plan[j], st_plan[j]])), 1)   # noqa: E731
    rep['pods_plan_gaps_mm'] = dict(side_FL_RL=pair(0, 1), side_FR_RR=pair(3, 2), front_FL_FR=pair(0, 3), back_RL_RR=pair(1, 2))
    q = {}
    for i, n in enumerate(B.NAMES):
        d = decks[n]
        seat_h = B.place2d(fp['seats'], i)
        seat_t = B.place2d(fp['towers'], i)
        mine = lambda pts: [p for p in pts if owner(decks, *p) == n]                                                   # noqa: E731
        margin = lambda pts: round(min(d.exterior.distance(Point(p)) if d.contains(Point(p)) else -d.distance(Point(p)) for p in pts), 2) if pts else None   # noqa: E731
        up_i = [tuple(B.place2d(Point(*p), i).coords[0]) for p in fp['up_screws']]
        tw_i = [tuple(B.place2d(Point(*p), i).coords[0]) for p in fp['tower_screws']]
        # Nov 16: the bed fit of the piece's solid (its dovetail tabs reach past the plan outline `d`: FL measured 234.5 x 238.6 on the plan,
        # 243 x 258.6 as a solid)
        q[n] = dict(volume_cm3=round(parts[f'deck_{n}'].volume / 1000, 1), solids=len(parts[f'deck_{n}'].solids()), valid=bool(parts[f'deck_{n}'].is_valid),
                    bed=PB.bed_fit(parts[f'deck_{n}'], '+z'),
                    hanger_beam_tops_on_deck_pct=round(100 * seat_h.intersection(d).area / seat_h.area, 1),
                    tower_bases_on_deck_pct=round(100 * seat_t.intersection(d).buffer(0).area / max(seat_t.area, 1e-6), 1),
                    pod_up_screws_on_own_piece=f'{len(mine(up_i))} of {len(up_i)}', pod_up_screws_edge_margin_mm=margin(mine(up_i)),
                    tower_screws_edge_margin_mm=margin(mine(tw_i)), plan_gap_to_openings_mm=round(d.distance(g['openings'].buffer(-CLR)), 2),
                    top_edges=g['info'][n])
    rep['deck_pieces'] = q
    rep['cantilever_strips_removed_mm2'] = g['pruned']
    rep['joints'] = dict(kind='dovetail half-laps across the seams (lower piece: bottom half tab; upper piece: socket + its top half over it), '
                              f'2 x M3 x {LAP_SCREW_L:g} each, down from the top into the tab', order='FL and RR first, RL and FR dropped onto them',
                         seams_cross_at=SEAM_O, laps=[dict(seam_deg=l['seam'], lower=l['lower'], upper=l['upper'], r=l['u']) for l in g['laps']],
                         per_seam={str(t): sum(1 for l in g['laps'] if l['seam'] == t) for t, _, _ in SEAMS},
                         socket_clearance_per_face=TAB['clr'], fillet_r=TAB['r'],
                         fillets='the tab\'s far corners and the socket\'s two lips at the seam (vertical edges); the key: R1 outside corners')
    rep['dovetails'] = deck_dovetail_check(parts, g)
    # Nov 15: every pod seat (hanger / beam top) on its own piece only, no tab over it; the alignment pockets inside one piece with walls
    seat_other = {}
    for i, n in enumerate(B.NAMES):
        seat = B.place2d(fp['seats'], i)
        for m_, d_ in g['lower'].items():
            if m_ != n:
                a_ = seat.intersection(d_).area
                if a_ > 0.5:
                    seat_other[f'{n} seats on {m_}'] = round(a_, 1)
    pockets = {}
    for i, n in enumerate(B.NAMES):
        for nm, key, plan_of in (('top', 'align_top', lambda m_: decks[m_]), ('underside', 'align_bottom', lambda m_: g['lower'][m_])):
            pk = B.place2d(fp[key], i).buffer(PM.ALIGN_CLR, 16)
            for pq in getattr(pk, 'geoms', [pk]):
                own = [m_ for m_ in decks if plan_of(m_).intersection(pq).area > 0.5]
                walls = [round(plan_of(m_).exterior.distance(pq) if plan_of(m_).contains(pq) else -1.0, 2) for m_ in own]
                tabs = [round(pq.distance(l_['tab']), 2) for l_ in g['laps'] if l_['tab'].distance(pq) < 6.0]
                pockets.setdefault(n, []).append(dict(face=nm, area_mm2=round(pq.area, 1), pieces=own, wall_to_edge_mm=walls, near_tabs_mm=tabs))
    rep['alignment_pockets'] = dict(depth=PM.ALIGN_DEPTH, per_pod=pockets, seats_on_another_piece_mm2=seat_other,
                                    note='a pocket must be in one piece (wall >= 0 inside it); seats_on_another_piece must be empty (Nov 15: FR\'s beam '
                                         'under RR\'s tab)')
    rep['deck_marks'] = {n: {k: v for k, v in m.items() if k not in ('cut', 'zone')} for n, m in g.get('marks', {}).items()}
    pil = [p for v in g.get('accessory_pts', {}).values() for p in v['pilots']]
    sep = min((math.dist(a, b) for i, a in enumerate(pil) for b in pil[i + 1:]), default=None)
    rep['accessory_holes'] = dict(per_piece=g.get('accessory'), m3_pilots=len(pil), tie_pairs=sum(v['tie_pairs'] for v in (g.get('accessory') or {}).values()),
                                  pitch=ACC_PITCH, tie_lattice=ACC_TIE_LATTICE, tie_slot=ACC_TIE_SLOT, tie_pitch=ACC_TIE_PITCH,
                                  min_pilot_spacing_mm=round(sep, 2) if sep else None,
                                  note='v17: M3 pilots (Ø2.9, through) on a 10 mm square grid on the robot origin wherever the deck is solid and free; '
                                       'tie pairs on a 40 mm lattice (each slot in a grid cell); none over the battery, its straps, the stand pads')
    rep['deck_volume_cm3'] = dict(total=round(sum(v['volume_cm3'] for v in q.values()), 1), v14_frame=1141.3)
    # the fins, pedestal, bumper and battery against the pods (every pose)
    clash, near_ = {}, {}
    items = {k: v for k, v in parts.items() if k.startswith(('support_', 'pedestal', 'bumper_', 'bracket_battery'))}
    items.update({k: v for k, v in g['bought'].items()})
    for pn, a in R.POSES.items():
        for pod, (st, mv) in pods_placed(a).items():
            for nm, sh in items.items():
                for grp, dct in (('static', st), ('moving', mv)):
                    cp = compound(dct, ('roller_core', 'bearing_687', 'bolt_cart'))
                    if not W.near(sh, cp, 6.0):
                        continue
                    v = W.overlap(sh, cp) if W.near(sh, cp, 0.0) else 0.0
                    key = f'{nm} / {pod} {grp}'
                    if v > 0.01:
                        clash[f'{key} ({pn})'] = round(v, 1)
                    near_[key] = min(near_.get(key, 99.0), 0.0 if v > 0.01 else round(sh.distance_to(cp), 2))
    rep['base_items_vs_pods'] = dict(overlap_mm3=clash, min_gap_mm=near_, note='moving: wheel parts at one roller angle; the fins were cut '
                                     'from the wheel\'s revolved envelope + 3')
    rep['fins'] = dict(per_fin=g['fin_rep'], volume_cm3={k: round(v.volume / 1000, 1) for k, v in parts.items() if k.startswith('support_')},
                       feet_screws=len(g['feet']), feet_on=sorted({owner(decks, *xy) or 'NOT ON THE DECK' for xy in g['feet']}),
                       solids={k: (len(v.solids()), bool(v.is_valid)) for k, v in parts.items() if k.startswith('support_')},
                       rule=f'lower edge {F.CLR_MOVING:g} mm off the moving parts, {F.CLR_STATIC:g} off the static ones, + R{F.R_EDGE:g} rounding; '
                            f'feet on solid deck; M3 x {F.FIN_SCREW_L:g} up from below')
    fins_in = {k: v for k, v in parts.items() if k.startswith('support_')}
    ov = {}
    for a_, sa in fins_in.items():
        for c_, sc in parts.items():
            if c_ == a_ or c_.startswith('support_'):
                continue
            if W.near(sa, sc, 0.0) and W.overlap(sa, sc) > 0.05:
                ov[f'{a_} / {c_}'] = round(W.overlap(sa, sc), 2)
    rep['fins']['overlap_with_base_parts_mm3'] = ov
    rep['bumper'] = dict(z=BUMPER_Z, tabs=[dict(quarter=q_, deg=round(a, 1), screw_xy=[round(v, 1) for v in xy], into=f'deck_{pc}') for q_, a, xy, pc in g['btabs']],
                         per_quarter={n: sum(1 for q_, *_ in g['btabs'] if q_ == n) for n in B.NAMES},
                         solids={k: (len(v.solids()), bool(v.is_valid)) for k, v in parts.items() if k.startswith('bumper_')},
                         screw=f"M3 x {BTAB['screw_L']:g} pan up through the tab (counterbored) into a Ø2.9 pilot through the deck: {BTAB['screw_L'] - BTAB['t'] + 2.9:.1f} mm of thread",
                         screw_r=BTAB['screw_r'], tab_r_in=BTAB['r_in'], bracket_fillets=dict(BUMPER_FILLETS),
                         driver_from_below=bumper_driver_report(parts, g['btabs']),   # Dec 1 (Fernando: the screws were not reachable)
                         flush=bumper_seam_report(parts, g['rb'], g.get('bumper_pockets')))   # Dec 1 later: flush, shiplapped, pocketed
    (l, w, h), (cx, cy) = BATTERY_TOP['size'], BATTERY_TOP['xy']
    pods_plan = union_all([B.place2d(union_all([fp['moving'], fp['pod_static']]), i) for i in range(4)])
    rep['battery'] = dict(at=dict(x=[cx - l / 2, cx + l / 2], y=[cy - w / 2, cy + w / 2], z=[Z1, Z1 + h]), stops=2,
                          stop_screws=f"M3 x {BATTERY_TOP['stop']['screw_l']:g} down into deck grid pilots", straps=len(BATTERY_TOP['strap_u']),
                          plan_gap_to_pods_mm=round(battery_top_plan().distance(pods_plan), 1),
                          out='straps open, the XT90 unplugged, the pack slides out sideways (+y) under floor 2',
                          v17_pockets_kept="v17's strap slots and clip pilots stay (unused, Fernando's Dec 5 request); its lead hole (-128, -17) takes the 12 V converter's leads up",
                          under_deck=dict(converters=[n for n, blk in __import__('electrical').BLOCKS.items() if blk[0] == 0],
                                          plan_gap_to_pods_mm=round(under_zone().distance(pods_plan), 1)))
    rep['printed'] = printed_report(parts)
    rep['bed_fit_failures'] = PB.bed_failures(rep['printed'])          # must be empty (cad/solidworks.md 18)
    rep['hole_audit'] = hole_audit(parts, hw, fp)
    rep['thread_relief'] = dict(g.get('thread_relief', {}), note='Dec 4: per screw / part [thread before, Ø3.2 relief cut, thread kept] '
                                '(no M3 threads more than 10 mm); the grid pilots: top 10 Ø2.9, bottom 10 Ø3.2 (grid_pilot)')
    rep['lidar'] = lidar_shadows(g)
    (VAL / 'lidar_shadows.json').write_text(json.dumps(dict(source='chassis_mid.py check: the generated fins at the scan plane', supports=rep['lidar']['supports']), indent=1))
    rep['computer_on_the_deck'] = computer_fit(fp)
    rep['stand'] = stand_report(g, fp)
    rep['lidar_pedestal'] = dict(height_mm=round(F.LIDAR_BASE_Z - Z1, 1), height_v14_mm=round(F.LIDAR_BASE_Z - 62.0, 1),
                                 front_wheels=pedestal_wheel_gap(parts['pedestal']),     # Dec 1: was 2.2 mm (droop), want PED_WHEEL_CLR
                                 wheel_cut_mm3=F.PED_KEEPOUT.get('cut_mm3'), wheel_cut_dropped_mm3=F.PED_KEEPOUT.get('dropped_mm3'),
                                 note=f'Dec 1: the front wheels\' swept envelope + {PED_WHEEL_CLR:g} mm cut out of the pedestal (its foot and '
                                      'flange); the key kept 1.5 off their deck openings')
    top = max(compound(st).bounding_box().max.Z for st, _ in pods_placed(0.0).values())
    rep['heights'] = dict(pod_and_tower_top_z=round(top, 1), wheel_top_bump_z=round(R_WHEEL + float(R.P.rot_pt((0, 0), R.A_BUMP)[1]) + R_WHEEL, 1),
                          scan_plane_z=F.LIDAR['plane'], floor2_under=F.FLOOR2_UNDER, lowest_chassis_z=dict(deck=Z0, bumper=BUMPER_Z[0]))
    return rep


def printed_report(parts):
    """every printed base part: one valid solid, its print orientation (print_beds.py), overhang area as printed, bed fit (cad/solidworks.md 17-18)"""
    out = {}
    for k, s in parts.items():
        bd = PB.bed(k)
        if bd is None:
            out[k] = dict(solids=len(s.solids()), valid=bool(s.is_valid), bed='NO PRINT_BED ENTRY')
            continue
        up = H.up_axis(bd[0]) * (1.0 if bd[0][0] == '+' else -1.0)
        out[k] = dict(solids=len(s.solids()), valid=bool(s.is_valid), up=bd[0], supports=bd[1], overhang_mm2=R.overhang_mm2(s, up),
                      bed=PB.bed_fit(s, bd[0]))                         # best rotation (covers the diagonal), 2 mm margin
    for line in PB.bed_failures(out):
        print('BED FIT FAIL', line, flush=True)
    return out


def pod_screw_recs():
    """each pod's own screws into the deck (pod_mid.static_recs), in the robot frame (base.place3d's placement, mirror included)"""
    out = []
    for i, n in enumerate(B.NAMES):
        A, xh, yh, m = B.frame(i)
        sg = -1.0 if m else 1.0
        for r in PM.static_recs():
            p, d = np.asarray(r['p'], float), np.asarray(r['d'], float)
            pr = (A[0] + xh[0] * p[0] + yh[0] * sg * p[1], A[1] + xh[1] * p[0] + yh[1] * sg * p[1], p[2] + R_WHEEL)
            dr = (xh[0] * d[0] + yh[0] * sg * d[1], xh[1] * d[0] + yh[1] * sg * d[1], d[2])
            out.append(dict(r, p=tuple(float(v) for v in pr), d=tuple(float(v) for v in dr), name=f"{n}/{r['name']}"))
    return out


def hole_audit(parts, hw, fp):
    """hardware.audit over every base screw (fin feet, laps, pedestal, bumper tabs, battery clips) and each pod's screws into the deck, against
    the base's printed parts and the pods' static parts: thread per screw (>= 6 mm), half holes, pilots across layers, heads in parts, no hole;
    and the screws whose hole stops inside its printed part (cad/solidworks.md 18: every hole through)"""
    recs = [dict(r, name=k) for k, r in ((k, H.from_solid(s, k)) for k, s in hw.items()) if r is not None] + pod_screw_recs()
    st = {}
    for n, (s_, _) in pods_placed(0.0).items():
        st.update({f'{n}/{k}': v for k, v in s_.items() if k.startswith(('rx_hanger', 'rx_beam', 'rx_tower', 'rx_lug', 'rx_pin'))})
    pool = dict({k: v for k, v in parts.items()}, **st)
    base_up = H.bed_up_of()

    def up_of(name):
        """print axis in the robot frame: a pod part's (pod-frame) axis turned with its pod (Nov 15: the hangers and beam print along x)"""
        u = base_up(name)
        if u is None or '/' not in name:
            return u
        i = B.NAMES.index(name.split('/')[0])
        A, xh, yh, m = B.frame(i)
        sg = -1.0 if m else 1.0
        return np.array([xh[0] * u[0] + yh[0] * sg * u[1], xh[1] * u[0] + yh[1] * sg * u[1], u[2]])
    au = H.audit(recs, pool, up_of)
    th = {k: round(sum(v.values()), 1) for k, v in au['thread'].items()}
    nutted = ('bolt_tower_', 'bolt_lidar_')                            # the long tower bolts end in hex nuts in the tabs' tops; the lidar's
                                                                       # M3s thread into the A2's own holes (3 of their 4 mm)
    short = {k: v for k, v in th.items() if v < 5.9 and not k.split('/')[-1].startswith(nutted)}
    blind = {k: v['solid'] for k, v in H.blind_holes(recs, pool, up_of).items()}
    return dict(screws=len(recs), thread_min_mm=min(th.values()) if th else None, short_of_6mm=short, partial=au['partial'],
                across_layers=au['across_layers'], soft_across_layers=au['soft_across_layers'], heads_in_parts=au['head'], no_hole=au['no_hole'],
                blind_holes_mm_of_plastic=blind, pilot_rule=au['pilot_rule'], pilot_except=au['pilot_except'], pilots=au['pilots'],
                thread_over_max=au['thread_over_max'],
                note='partial: a hole that is not a full circle in a part (a seam, an edge); across layers: a thread-forming pilot > 45 deg off '
                     'the part\'s print axis; blind: the hole stops inside its printed part, mm of plastic left on its axis; pilots: '
                     '[thread mm, printed sideways, measured Ø, the rule\'s Ø] per screw / part (Fernando Dec 3: Ø2.9 for every M3 thread, '
                     'the roller axles excepted); pilot_rule: the ones off the rule; thread_over_max: threads over 10 mm (Dec 4, was 20: '
                     'a Ø3.2 relief must take the rest, hardware.relieve)')


def lidar_shadows(g):
    """each fin's shadow at the scan plane as the lidar sees it (its section there: bearing span from the lidar's axis), and the total"""
    out = []
    for name, sec in g['sections']:
        pts = np.array([c for q in getattr(sec, 'geoms', [sec]) for c in q.exterior.coords])
        d = pts - np.array([F.LIDAR_X, 0.0])
        brg = np.degrees(np.arctan2(d[:, 1], d[:, 0]))
        mid = math.degrees(math.atan2(np.sin(np.radians(brg)).mean(), np.cos(np.radians(brg)).mean()))
        off = ((brg - mid + 180) % 360) - 180
        out.append(dict(support=name, nearest=round(float(np.hypot(d[:, 0], d[:, 1]).min()), 1), bearing=round(mid, 1),
                        shadow_deg=round(float(off.max() - off.min()), 1)))
    return dict(scan_z=F.LIDAR['plane'], supports=out, blind_total_deg=round(sum(s['shadow_deg'] for s in out), 1),
                v14_blind_total_deg=round(5.3 + 2 * 3.7 + 2 * 4.1, 1))


def computer_fit(fp):
    """Nov 14 review (Fernando: can the computer move down too?): where the BMAX B8A Pro (126 x 112 x 52, its plugs' 12 mm on one face) fits on
    the deck's top: 3 mm off everything of the pods above the deck (every pose) and the towers, the pedestal; under the scan plane"""
    above = union_all([B.place2d(union_all([fp['above'], fp['towers']]), i) for i in range(4)]).buffer(3.0)
    occ = union_all([above, F.pedestal_plan().buffer(2.0)])
    disc = Point(0, 0).buffer(229 - 8)
    hits = []
    for ang in (0, 90):
        r = affinity.rotate(sbox(-63.0, -56.0, 63.0 + 12.0, 56.0), ang, origin=(0, 0))
        for x in range(-150, 151, 5):
            for y in range(-150, 151, 5):
                qq = affinity.translate(r, x, y)
                if disc.contains(qq) and not qq.intersects(occ):
                    hits.append((x, y, ang))
    best = min(hits, key=lambda t: math.hypot(t[0], t[1])) if hits else None
    return dict(fits=bool(hits), positions=len(hits), nearest_centre=best, top_z=round(Z1 + 3.0 + 52.0, 1), scan_plane=F.LIDAR['plane'],
                note='not moved (Nov 14): the spine fin runs through that spot and the bin deck over the second floor would come down with it; '
                     'see README')


# ---- outputs ---------------------------------------------------------------------------------------------------------------------------------
def render(parts, hw, g, fp):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    VAL.mkdir(parents=True, exist_ok=True)
    fig, axs = plt.subplots(1, 2, figsize=(20, 10))
    for ax, show in ((axs[0], False), (axs[1], True)):
        for n, d in g['decks'].items():
            for qq in getattr(d, 'geoms', [d]):
                ax.fill(*qq.exterior.xy, color=COLOURS['deck'], ec='k', lw=0.6)
                for hole in qq.interiors:
                    ax.fill(*hole.xy, color='w', ec='k', lw=0.4)
            c = d.representative_point()
            ax.annotate(f'deck_{n}', (c.x, c.y), fontsize=9, ha='center')
        if show:
            for i in range(4):
                for key, col, al in (('moving', (0.95, 0.85, 0.5), 0.5), ('pod_static', (0.40, 0.60, 0.70), 0.8), ('towers', (0.25, 0.45, 0.60), 0.9)):
                    p = B.place2d(fp[key], i)
                    for qq in getattr(p, 'geoms', [p]):
                        ax.fill(*qq.exterior.xy, color=col, alpha=al)
        bz = union_all([battery_top_zone(), under_zone()])
        for qq in getattr(bz, 'geoms', [bz]):
            ax.plot(*qq.exterior.xy, color=(0.85, 0.2, 0.2), lw=1.2, ls='--')
        for lap in g['laps']:
            ax.plot(*lap['tab'].exterior.xy, color='r', lw=0.8)
            for x, y in lap['screws']:
                ax.plot(x, y, 'r.', ms=4)
        for pts, sty in ((g['up'], 'm.'), (g['tw'], 'c.'), (g['feet'], 'b.')):
            for x, y in pts:
                ax.plot(x, y, sty, ms=4)
        for x, y in g['pads']:
            ax.add_patch(plt.Circle((x, y), STAND['pad_r'], fill=False, color='g', lw=1.5))
        for _, sec in g['sections']:
            for qq in getattr(sec, 'geoms', [sec]):
                ax.fill(*qq.exterior.xy, color='k')
        ax.add_patch(plt.Circle((0, 0), g['rb'] + BUMPER_T, fill=False, color=COLOURS['bumper'], lw=3))
        ax.add_patch(plt.Circle((0, 0), 225.15, fill=False, color='grey', ls='--', lw=0.8))
        ax.axhline(0, lw=0.4, color='k')
        ax.axvline(0, lw=0.4, color='k')
        ax.set_aspect('equal')
        lim = g['rb'] + 20
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.grid(lw=0.3)
    axs[0].set_title(f'v15 mid deck (z {Z0:.0f}-{Z1:.0f}): four pieces, bumper Ø{2 * (g["rb"] + BUMPER_T):.0f} (dashed: v14 Ø450); magenta: pod screws, '
                     'cyan: tower bolts, blue: fin feet, green: stand pads, red dashed: the battery under the deck', fontsize=9)
    axs[1].set_title('with the pods: yellow moving (swept), teal hangers + beam (under the deck), dark: towers (on it)', fontsize=9)
    fig.tight_layout()
    fig.savefig(VAL / 'plan.png', dpi=80)
    plt.close(fig)
    pods = pods_placed(0.0)
    hide = ('roller_core', 'roller_sleeve', 'bearing_687', 'bolt_1', 'bolt_2', 'bolt_cartridge')
    allpods = {f'{n}/{k}': v for n, (st, mv) in pods.items() for k, v in {**st, **mv}.items() if not k.startswith(hide)}
    base = {k: v for k, v in dict(parts, **g['bought']).items() if not k.startswith('support_')}
    R.iso(dict(base, **allpods), VAL / 'iso_base.png', 215, 30, 'v15 mid deck with the pods (fins and second floor hidden)', size=(14, 10))
    R.iso(dict(parts, **g['bought'], **allpods), VAL / 'iso_with_fins.png', 215, 25, 'v15 mid deck, pods, pedestal and the generated fins', size=(14, 10))
    R.iso({k: v for k, v in parts.items() if k.startswith(('support_', 'deck_', 'pedestal'))}, VAL / 'iso_fins.png', 150, 25,
          'the fins on the deck (pods hidden): feet where the deck is free, arches over the pods', size=(14, 10))
    R.iso(dict(base, **allpods), VAL / 'iso_below.png', 200, -30, 'from below: pods, the battery under the centre, the stand pads', size=(14, 10))
    one = {k: v for k, v in parts.items() if k in ('deck_FL', 'bumper_FL')}
    st, mv = pods['FL']
    one.update({f'FL/{k}': v for k, v in {**st, **mv}.items() if not k.startswith(hide)})
    R.iso(one, VAL / 'iso_FL.png', 200, 30, 'deck_FL with its pod, towers and bumper quarter', size=(12, 9))
    mod = {f'FL/{k}': v for k, v in {**st, **mv}.items() if not k.startswith(hide + STAYS + ('plunger', 'spring'))}
    R.iso(dict(mod, deck_FL=parts['deck_FL'].moved(b.Location((0, 0, 60)))), VAL / 'iso_FL_drop_out.png', 200, 20,
          'FL pod dropped out under its deck piece (the towers and springs stay on the deck: hidden here)', size=(12, 9))


def export(parts, hw, g):
    OUT.mkdir(parents=True, exist_ok=True)
    for f in OUT.glob('*.step'):
        unlink_retry(f)
    for k, s in parts.items():
        write_part(s, colour(k), OUT / f'{k}.step', k)
    items = {k: (v, colour(k)) for k, v in dict(parts, **g['bought']).items()}
    items.update({k: (v, H.MAGENTA) for k, v in hw.items()})
    for n, (st, mv) in pods_placed(0.0, labelled=True).items():
        for k, v in {**st, **mv}.items():
            items[f'{n}_{k}'] = (H.step_model(k, v), H.MAGENTA if k.startswith(H.STEP_HARDWARE) or k.startswith('plunger') else R.colour(k))
    write_step(items, OUT / 'v18_mid_base_assembly.step')
    return len(items)


_BUILT = None


def built():
    """(parts, hw, g) of the base, built once per process (world.py, robot_step.py, the harness)"""
    global _BUILT
    if _BUILT is None:
        _BUILT = build(pod_build()[4])
    return _BUILT


def main(stage):
    fp = pod_build()[4]
    if stage == 'study':
        o = outline(fp)
        print({k: o[k] for k in ('r_deck', 'r_hold', 'r_open')}, 'stand pads', stand_pads(o, fp))
        return
    parts, hw, g = build(fp)
    for k, v in parts.items():
        if k.startswith(('deck_', 'support_')):
            print(k, len(v.solids()), v.is_valid, round(v.volume / 1000, 1), 'cm3', flush=True)
    print(json.dumps(g['fin_rep'], default=str), flush=True)
    VAL.mkdir(parents=True, exist_ok=True)
    if stage in ('check', 'all'):
        rep = check(parts, hw, g, fp)
        (VAL / 'checks.json').write_text(json.dumps(rep, indent=1, default=str))
        print(json.dumps(rep['layout']), json.dumps(rep['stand']), flush=True)
    if stage in ('render', 'all'):
        render(parts, hw, g, fp)
        print('rendered', flush=True)
    if stage in ('export', 'all'):
        print('exported', export(parts, hw, g), flush=True)


if __name__ == '__main__':
    main(sys.argv[1] if sys.argv[1:] else 'study')
