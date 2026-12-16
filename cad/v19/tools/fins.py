"""v15 second-floor fins, lidar and pedestal (Nov 14 2026, PROPOSAL; replaces v14's chassis.py fins, which were patched onto the mid deck).

Library: chassis_mid.py builds the fins (build_fins) once it knows the deck's free plan and the heights of everything that stands on the deck;
upper.py reads the fins' top interface (FINS, FIN_DIMS, fin_xy, floor_pts, FIN_FLANGE).

What stays from v14 (the second floor's interface and the lidar's view, unchanged):
 * five fins, each in a vertical plane through the lidar's axis (x LIDAR_X): the spine behind it (bearing 180), two side fins (+-136.7, the
   rays under the arm riser's rear corners), two front fins (+-36). At the scan plane the lidar sees only a web edge-on: only a 5 mm web
   (a wedge as wide as its own shadow) crosses SUPPORT_PLANE_BAND; a 16 mm flange the fin's whole length under the second floor (z 176.5);
   the floor's M3 x 12 come down into it at the same points (floor_pts).
 * the fins print upside down on their flange, without supports.
What is new (Fernando's review, Nov 14: "redesign the fins"):
 * the lower edge is GENERATED, not drawn: a height map of everything above the deck (the pods' moving parts in five poses from droop to
   bump with the wheel's revolved envelope, plungers and springs; the towers, their bolts and nuts; the pedestal and the lidar; the battery
   straps over the deck) gives, along each fin, the lowest z its lower edge may come down to (+3 mm to moving parts, +2 to static, then
   R_EDGE all round). Where nothing stands and the deck is solid underneath, the fin stands on the deck (a foot); where the deck is open,
   its edge stays NOFOOT over the deck plane; long feet get lightening arches. Change the pods, the deck or what stands on it and the fins
   follow on the next build.
 * every foot is held by M3 x 25 pan heads up from under the deck (counterbored) into Ø2.8 pilots along the fin's print axis, placed where
   screw_ok (chassis_mid: off the seams, other screws, the battery, the stand pads, the bumper tabs) allows. No long bolts (v14's front fins
   had an M3 x 130, then x 90, from the floor's top: longer than any M3 Fernando has), no studs on the pods' columns (v14's side fins sat
   on pod_lean's spring column, which v15's pods no longer have).
 * the front fins get one floor screw (at the old long bolt's place, so the floor's hole is where it was).
"""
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
import pod as P                                                        # noqa: E402
import wheel_motor as W                                                # noqa: E402
from dims import R_WHEEL, M3_PILOT, M3_CLR, M3_SHORT_PILOT     # noqa: E402

U_ = lambda a: np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])   # noqa: E731
cyl, box = W.cyl, P.box

# ---- the deck's height (pod_mid.DECK_Z + R_WHEEL; repeated here so upper.py need not build the pod) ---------------------------------------
Z0, Z1 = 80.0, 100.0                       # the deck's underside and top (robot z)

# ---- lidar (RPLIDAR A2M8) and its pedestal ---------------------------------------------------------------------------------------------------
# Nov 30 (Fernando: "update cad/v18 with components/lidar/RPLIDAR A2.STEP, change mount too, the current mount doesn't fit the lidar"): the
# numbers below are read off that STEP (reference/parts/RPLIDAR A2.STEP; part frame Y up, base at Y -9.3, the front (+Z) robot +x):
# base Ø76 x 18.6, the turning head Ø72.5 over it, 41 tall in all; 4 x M3 threaded holes in the base's underside (Fernando; Ø2.5 in the
# STEP, the tap drill), 4 deep (0.75 countersunk), on a 41.72 mm square (r 29.5, at 45 deg); a Ø3 x 2 locating hole at the front on r 29.5
# (not used: no pins). Its lead leaves from one of the base's side edges (Fernando): no cut-outs for it. v15's pedestal had the holes on
# r 26 (a placeholder) and a Ø73 top.
LIDAR = dict(d=76.0, h=41.0, plane=163.0, plane_above_base=31.3)        # Nov 4: 31.3 from the vendor RPLIDAR model's Laser_link; VERIFY on the unit
LIDAR_BASE_Z = LIDAR['plane'] - LIDAR['plane_above_base']               # 131.7
LIDAR_X = 120.0                            # forward, where the scans matter
LIDAR_HOLE_XY = 20.86                      # the A2's M3 holes at (+-20.86, +-20.86) from its axis (r 29.5), 4 deep
LIDAR_HOLES_R = LIDAR_HOLE_XY * math.sqrt(2.0)
LIDAR_SCREW_L = 8.0                        # M3 x 8 pan heads up through the 5 mm top plate: 3 mm into the A2's 4 mm holes
# The pedestal (Nov 30): the lidar is screwed to it on the bench (a driver up through the open tube), then the pedestal goes on the deck
# with four M3 x 14 down through ears outside the lidar's footprint (a straight driver from above clears the lidar's base by 1.5 mm)
PED_TOP_R = LIDAR['d'] / 2                 # the top plate: flush with the A2's base
PED_TOP_T = 5.0
PED_TOP_IN = 24.0                          # the top plate is a ring (the screws' heads, Ø6.5, on r 26.25..32.75 under it)
PED_R = 34.0                               # the tube: the front wheels' rollers come up through their deck openings to r ~37.4 at
                                           # +-55..75 deg (at r 36.5 they came within 1.47 mm, at 34.5 2.93; the A2's own base keeps 5.9)
PED_BORE_R = 30.0                          # its bore, open below; plus a Ø7.2 lobe up the whole tube to each M3 head (Ø6.5) for the
PED_LOBE_R = 3.6                           # head and a driver from below, in a boss r 5.2 (1.6 wall) that stands out of the tube to r 34.7
PED_BOSS_R = 5.2                           # at +-45 / +-135 deg (the wall is 4.0 elsewhere)
PED_FLANGE_T = 4.0                         # the flange on the deck: the tube's outline plus an arm out to an ear round each deck screw
PED_EAR_R = 6.5
# v17 (Fernando, Nov 30: "assume we can reprint parts"): the four M3 x 14 go down into pilots on the deck's 10 mm grid (chassis_mid.ACC_PITCH),
# symmetric about the robot's x axis again (v16 Nov 30: asymmetric, on the printed decks' existing pilots), outside the lidar's footprint for a
# straight driver from above, clear of the front wheels' openings (+-45..105 deg round the lidar) and the fins
PED_EARS = ((170.0, 20.0), (170.0, -20.0), (80.0, 40.0), (80.0, -40.0))   # r 53.9 at +-21.8 deg, r 56.6 at +-135 deg round the lidar's axis
                                           # (the first try, (160, +-30), broke into the front wheels' wider openings)
# v17 (Fernando: "add forward mark/arrow note to pedestal for easy ID. Add lego or mounting shallow feature to pedestal for easy alignment"):
# Dec 7 (Fernando: "remove mounting features from lidar pedestal, on mount and on decks keep the outline"): the v17 key under the flange and
# its pocket in the deck are gone; the flange's outline is engraved in the deck's top instead (chassis_mid.build), the four screws locate it
PED_FLAT = 1.0                             # a flat on the tube's front (x), PED_FLAT deep, engraved FRONT; arrows on the front arms point forward


# ---- the second floor (upper.py) ------------------------------------------------------------------------------------------------------------
FLOOR2_UNDER = 176.5                       # second floor underside (layout F; v14's height, kept)
FLOOR2_T = 10.0                            # Dec 3 (Fernando): a plain 10 mm plate (was 5 + bosses, lips and ribs); it grows up (the lidar's top
                                           # is 3.8 under it and the fins' flanges fill the band below), the arm stays put (the riser 5 shorter)
FLOOR2_TOP = FLOOR2_UNDER + FLOOR2_T       # its top (upper.Z_TOP): 186.5

# ---- fins ------------------------------------------------------------------------------------------------------------------------------------
SUPPORT_PLANE_BAND = (148.0, 170.0)        # only the web crosses this band (robot z); the scan plane is 163
# Dec 3 (Fernando: "the fins seem to thin out towards the bottom, why? they should be able to be the same thickness throughout"): one
# thickness FIN_T from the deck to the floor. Before: a 16 mm flange under the floor, 8 mm below the scan band, flaring to 9 (14 the spine)
# at the deck, a 5 mm web in the band (the legs were v14's, drawn between its pods). Kept: in the scan band the fin is no wider than the cone
# of its own lidar shadow (wedge(): the 5 mm web's shadow at the fin's near end), so the blind angle does not grow; the cone is narrower
# than FIN_T only near the lidar (u < u_full), and there the fin widens again under the band on a 45 deg chamfer (it prints upside down)
FIN_T = 10.0                               # Dec 3: the fins' one thickness (room for an Ø6 harness channel with 2 mm walls)
FIN_WEB, FIN_FLANGE = 5.0, FIN_T           # web at the fin's near end in the scan band (sets its shadow); the flange is the fin itself now
FIN_LEG = dict(spine=(FIN_T / 2, FIN_T / 2), side=(FIN_T / 2, FIN_T / 2), front=(FIN_T / 2, FIN_T / 2))   # half widths from z 120 up / at
                                           # the deck: one thickness (the height map's lower edge reads them)
# Dec 3 (Fernando: "keep the arches under them, can you add channels or large diameter holes at the top of the arches where we could route
# thinner harnesses thru the top deck?"): an Ø ARCH_CHANNEL['d'] hole up from each arch's crown through the fin's top (along the print axis:
# no support), where the fin is full width through the scan band and clear of its pilots; upper.py cuts the floor over it (Ø 'floor_d')
ARCH_CHANNEL = dict(d=6.0, floor_d=7.0, pilot_wall=2.0)
# Dec 3 (Fernando: "add holes on the edge of the fins to help us zip tie harnesses to the back of them when they run up to the upper deck"):
# tie slots by each fin's tail (its far end from the lidar, where the leads climb in its shadow to the floor's harness slots): a tunnel
# across the fin, w along it, h tall, with a 45 deg gable under it (the fins print upside down: the roof as printed), `bar` of fin between
# it and the tail; the strap goes through and round the tail's edge. One every `pitch` from the deck to the flange
TIE_EDGE = dict(w=3.0, h=5.0, bar=3.0, pitch=25.0, wall=1.5, z_margin=6.0)
TIE_SIDE = dict(bar_max=12.0, pitch=10.5, z_margin=3.0)   # v18: the side fins' tail column: up to 12 mm of bar round its tail (inboard of the
                                           # floor screw), slots every 10.5 mm, 3 mm margins (over the pack's arch the tail is z 148-174: two slots)
# Dec 3 (Fernando: "add lego like features, shallow recesses / pegs between fins and lower + upper deck, for easy alignment"): the lower deck
# already has them (FOOT_KEY, v17); the floor gets shallow keys on its underside (it prints top down, so they grow up) into pockets in each
# fin's top (FLANGE_KEY: the fin's top less `inset` each side, `end` short of each floor screw's keep, `h` tall, pockets `depth`, `clr` a side)
# Dec 9 (Fernando): floor 2 prints top up, so the keys left it: glue-in keys (upper.GLUE_KEY, key_fin_*) in these pockets, pockets in the
# floor. The fins are printed (Dec 7) and frozen: these pockets stay as they are
FLANGE_KEY = dict(h=2.0, inset=2.0, screw_keep=5.0, clr=0.15, depth=2.2, min_len=10.0)
SPINE = dict(bearing=180.0, top=(44.0, 336.0),   # Nov 15 evening: from u 44 (was 50; the lidar's body is at u 38), so its nose reaches the deck as a foot
 web_from=54.3)   # web_from: no web in the
# Dec 3: the last floor screw u 328 -> 320: v17's whole-height pilots merged it with the tail foot screw's (u 326.9) into one slot (upper
# check: 4.6 mm of thread); 320 is 6.9 mm clear
                                           # band nearer the lidar than this (v14's nose cove: the spine's shadow 5.3 deg, not 5.7)
SIDE = dict(bearing=136.7, top=(78.0, 230.0))   # the nose (u 78) under the arm riser's rear corner.
# Dec 6 (Fernando: the side fins should complete, not hang over the pack as cantilevers): tail u 238 -> 230, its last floor screw 232 -> 225;
# the pack moved 8 mm out (chassis_mid.BATTERY_TOP), so the tail ends on a foot on the deck inboard of it. Dec 6, later (Fernando: "side fins
# need zip tie slots on their back end ... SIDE FINS HAVE 3 HOLES AND 2 RECEIVING HOLES"): the last floor screw 225 -> 215, out of the tail's
# tie column (u 225.5), on the axis of the tail foot's one screw (one through pilot, the deck's screw from below, the floor's from above)
FRONT = dict(bearing=36.0, top=(84.0, 109.0), web=6.0, shift=4.0)   # floor screw at u 98 (Dec 6, later; was 105, v14's long
# bolt's place: through the arm riser's ear it sat 1.6 mm from the ear's edge and broke out of it; Fernando: "arm riser has screws with very
# little margin on the edges"): on the axis of the foot's outer screw, as the side fins' tail
# Dec 6 (Fernando: "front supports a little wider, maybe just move them a little inward ... awkward that they are so thin at the bottom"):
# shift: the fin's line moved this far toward the centreline (square to it). At v17's place its inner end rose to z 108 over FL's wheel
# (a 12 mm foot of 25); 4 mm in, the whole fin stands on the deck, still 2 mm off the D435's body (the floor's notch) at its top
FINS = (('support_spine', 'spine', 1), ('support_side_L', 'side', 1), ('support_side_R', 'side', -1),
        ('support_front_L', 'front', 1), ('support_front_R', 'front', -1))
FIN_DIMS = dict(spine=SPINE, side=SIDE, front=FRONT)
TIE_FIN_U = dict(side=(150.0, 185.0, 215.0), spine=(110.0, 140.0, 200.0, 230.0, 260.0, 290.0), front=(97.0,))   # zip-tie slots (u, nominal)
# v17 (Fernando, Nov 30: "zip ties holes make them larger and in such a way as to not need support - triangular top"): each slot is a tunnel
# across the fin, TIE_FIN_SLOT[0] along it, TIE_FIN_SLOT[1] tall, with a 45 deg gable on its lower side (the fins print upside down: that side
# is the roof as printed); v16: a 4.6 x 2.0 rectangle. A slot goes only where the fin's lower edge is clear of the deck (the tie goes round
# that edge), within TIE_FIN_SEARCH of its nominal u
TIE_FIN_SLOT = (5.4, 3.0)                  # (along the fin, height of the square part); the gable adds TIE_FIN_SLOT[0] / 2 under it
TIE_FIN_BAR = 3.5                          # fin left between the gable's point and the lower edge (the bar the tie goes round)
TIE_FIN_SEARCH = 12.0
TIE_SCREW_KEEP = 7.0                       # no tie slot within this (along the fin) of a pilot (v17: every pilot runs the fin's full height)
# v17 (Fernando: "make holes all the way thru, blind holes are really hard to remove support from"): every pilot in a fin (the feet's, the
# second floor's) runs the fin's whole height, from its lower edge or foot to the flange's top, along the print axis (no roof to support)
# v17 (Fernando: "add lego or helper features to align and snap onto decks"; his pick: locating keys): under each foot a shallow, wide key
# (cad/solidworks.md 18) that drops into a pocket in the deck's top, so the fin stands located while its screws go in from below
FOOT_KEY = dict(h=2.0, inset=1.5, end=2.0, clr=0.15, depth=2.2, min_len=7.0, seam_keep=2.5, ring=3.2)   # height; inset from the foot's sides
                                           # and ends; the deck's pocket: per side, depth; a key shorter than min_len is left out; none within seam_keep
                                           # of a seam; ring: a key's end stays this far from a screw's axis (the hole audit's wall ring, r 3.0) or covers it
# the generated lower edge
CLR_MOVING, CLR_STATIC = 3.0, 2.0          # to the pods' moving parts (every pose) / to what stands still; in plan and in z
R_EDGE = 3.0                               # the cut-out round the forbidden region is rounded this much (and adds this much clearance)
NOFOOT = 8.0                               # over open deck the edge stays this far over the deck plane
FOOT_MIN = 12.0                            # a contact run shorter than this is not a foot
ARCH = dict(foot=18.0, span_max=64.0, span_min=26.0, h=22.0)   # lightening arches in long feet: feet this long, arches this wide and high
FIN_SCREW_L, FIN_PILOT_DEPTH = 25.0, 10.0  # feet: M3 x 25 up through the 20 mm deck (head counterbored 2.9): 7.9 of thread, a short
                                           # regular thread for a Ø2.8 pilot (cad/solidworks.md 18); the pilot runs on 2 mm past the tip
FLOOR_PILOT_DEPTH = 7.0                    # the floor's M3 x 12 down into the flange
FIN_PILOT = M3_PILOT                       # Dec 3 (Fernando): Ø2.9 (both threads in a fin are under 20 mm: the feet's 7.9-9.9, the floor's 8),
                                           # along the print axis; Dec 1 Ø2.85
SCREW_PITCH = 34.0                         # feet longer than 2 x this get a screw near each end and more between
FOOT_TWO = 22.0                            # Nov 15 evening: feet at least this long get two screws (one near each end), shorter ones one
FOOT_SCREW_SEP = 8.0                       # Dec 6, later: feet's screws at least this far apart (the deck's Ø7.2 counterbores stay apart: the side
                                           # fins' tail foot had two 4.3 mm apart, one merged hole in the deck for two in the fin)
PILOT_GAP = 6.0                            # two whole-height pilots in a fin at least this far apart, or on one axis (the floor's and a foot's)
FOOT_END = 4.5                             # a foot screw at least this far in from its foot's ends
# Dec 6, later (Fernando: "every fastener needs to make sense ... use the same holes on fins to mount on each deck"): a fin's floor screws
# are no longer a list of their own: every foot screw's pilot also takes a floor screw from above (one through hole, the deck's M3 x 25 up into
# its bottom, the floor's M3 x 18 down into its top); floor-only screws are added only where the fin's top would otherwise go FLOOR_SPAN
# without one or its ends FLOOR_END without one (over the arches and the side fins' raised nose)
FLOOR_SPAN = 70.0                          # the longest run of a fin's top without a floor screw (the spine's feet are ~68 apart: none added,
                                           # its arch crowns keep the harness channels)
FLOOR_END = 10.0                           # a floor screw this near each end of the top, unless a shared one is within FLOOR_END_NEAR
FLOOR_END_NEAR = 22.0


def fin_axis(kind, side=1):
    """(origin, unit direction, bearing) of a fin's line: from the lidar's axis at side x its bearing, moved FIN_DIMS[kind]['shift'] square to
    itself toward the robot's centreline (Dec 6: the front fins)"""
    bearing = side * FIN_DIMS[kind]['bearing']
    d = U_(bearing)
    n = -side * np.array([-d[1], d[0]])                                # square to the fin, toward the centreline (y 0)
    return np.array([LIDAR_X, 0.0]) + n * FIN_DIMS[kind].get('shift', 0.0), d, bearing


def fin_xy(kind, u, side=1):
    lc, d, _ = fin_axis(kind, side)
    return lc + d * u


def floor_pts(kind, side=1):
    """the second floor's screws down into a fin's flange (plan): the stations chassis_mid chose (fin_top.json 'floor_u'; Dec 6, later:
    the feet's own pilots plus floor-only ones, floor_stations)"""
    name = next(n for n, k, s_ in FINS if k == kind and s_ == side)
    return [tuple(fin_xy(kind, u, side)) for u in fin_top()['floor_u'].get(name, [])]


def fin_cross_section(kind):
    """across the fin against z: Dec 3, one thickness FIN_T from under the deck's top to over the floor's underside (the scan band's limit
    is the shadow cone, cut in build_fin)"""
    t = FIN_T / 2
    return Polygon([(-t, Z1 - 2.0 - FOOT_KEY['h']), (t, Z1 - 2.0 - FOOT_KEY['h']), (t, FLOOR2_UNDER + 1.0), (-t, FLOOR2_UNDER + 1.0)])


def band_cut(cone, u0, u1):
    """Dec 3: what the shadow cone takes from the full-thickness fin in the scan band (fin frame, u along, v across, z up; before turning
    into the robot): the fin's strip less the cone, over the band, and under the band the same widening back to FIN_T on a 45 deg chamfer
    (as printed, upside down, that face is a 45 deg overhang). None where the cone is FIN_T wide over the whole fin"""
    (b0, b1), t = SUPPORT_PLANE_BAND, FIN_T / 2
    strip = sbox(u0 - 2.0, -t - 1.0, u1 + 2.0, t + 1.0)
    out = strip.difference(cone)
    if out.is_empty or out.area < 0.01:
        return None
    s = B.solid_of(out, b0, b1 + 0.01)
    for k in range(1, int(math.ceil(t * 2)) + 1):                        # the chamfer under the band: the cone grown 0.5 mm per 0.5 mm down
        g = strip.difference(cone.buffer(0.5 * k, 8))
        if g.is_empty or not any(q.area > 1.0 for q in getattr(g, 'geoms', [g])):   # (solid_of drops pieces under 1 mm2)
            break
        s = s + B.solid_of(g, b0 - 0.5 * k, b0 - 0.5 * (k - 1) + 0.01)
    return s


def wedge(u_near, web, u_far, v0=0.0):
    """the fin's plan in the scan band (fin frame: u along the fin, v across): the cone of its own lidar shadow (web wide at u_near,
    so no wider a shadow than the plain web's), capped at the flange's width. v0: the lidar's axis across the fin's line (Dec 6: a shifted
    fin, fin_axis; 0 for a fin through the axis)"""
    e = [v0 + (s * web / 2 - v0) * u_far / u_near for s in (-1, 1)]
    return Polygon([(0.0, v0), (u_far, e[0]), (u_far, e[1])]).intersection(sbox(0.0, -FIN_FLANGE / 2, u_far, FIN_FLANGE / 2))


def lidar_env():
    return cyl(LIDAR['d'] / 2, LIDAR['h'], (LIDAR_X, 0, LIDAR_BASE_Z + LIDAR['h'] / 2))


_LIDAR_MODEL = []


def lidar_model():
    """Dec 3 (Fernando: "use this step file for lidar: components/lidar/RPLIDAR A2.STEP"): the vendor A2 (reference/parts, the same file)
    as one solid in the robot frame, for the assembly STEPs; the cylinder envelope stays for the height map, keep-outs and harness.
    Part frame: Y up (base -9.3), X -> robot y, Z -> robot x (sw_robot_parts.PERM)."""
    if not _LIDAR_MODEL:
        s = b.import_step(str(W.ROOT / 'reference' / 'parts' / 'RPLIDAR A2.STEP'))
        pl = b.Plane(origin=(LIDAR_X, 0.0, LIDAR_BASE_Z + 9.3), x_dir=(0, -1, 0), z_dir=(-1, 0, 0))   # part Y -> z x x = robot z
        _LIDAR_MODEL.append(s.moved(b.Location(pl)))                   # v18: turned 180 deg (part X -> robot -y, Z -> -x): the base's
    return _LIDAR_MODEL[0]                                             # cable notch (two R1.5 lobes on its rim) now faces the robot's back


# v18 (Fernando, Dec 5: "model the cable coming out directly behind the rplidar to make sure fin doesnt collide with it", with a photo of the
# A2: a round cable straight out of the base's side): the cable leaves the base's rim at the back (-x, y 0) 2.3 mm over the base's bottom,
# runs LIDAR_CABLE['straight'] straight back, turns toward -y (the right slot, where its lead goes on to the USB adapter on floor 2) on its
# tightest bend and runs on along -y, all under the scan plane (z 163) and over the pedestal's top plate. Ø and bend ESTIMATED (a thin
# PVC lead; VERIFY on the unit). The spine fin's nose, 6 mm behind the base, is relieved round it (spine_cable_relief)
LIDAR_CABLE = dict(d=4.0, z=LIDAR_BASE_Z + 2.3, straight=2.0, bend_r=8.0, run=30.0, clr=1.5)


def lidar_cable_path():
    """the cable's centreline (robot frame): a list of points (the bend as short chords)"""
    K = LIDAR_CABLE
    x0 = LIDAR_X - LIDAR['d'] / 2
    xa = x0 - K['straight']
    pts = [(x0 + 1.0, 0.0, K['z']), (xa, 0.0, K['z'])]
    cx, cy = xa, -K['bend_r']                                          # the bend's centre: heading -x, turning to -y
    for t in np.linspace(0.0, math.pi / 2, 9)[1:]:
        pts.append((cx - K['bend_r'] * math.sin(t), cy + K['bend_r'] * math.cos(t), K['z']))
    pts.append((cx - K['bend_r'], cy - K['run'], K['z']))
    return pts


def lidar_cable(grow=0.0):
    """the cable as a chain of cylinders and spheres, radius d / 2 + grow"""
    r = LIDAR_CABLE['d'] / 2 + grow
    pts = [np.array(p, float) for p in lidar_cable_path()]
    segs = []
    for a, c in zip(pts[:-1], pts[1:]):
        L = float(np.linalg.norm(c - a))
        segs.append(b.Solid.make_cylinder(r, L, b.Plane(origin=tuple(a), z_dir=tuple((c - a) / L))))
    segs += [b.Solid.make_sphere(r).moved(b.Location(tuple(q))) for q in pts[1:-1]]
    return b.Compound(segs)                                            # a compound (as harness.tube: fusing the chain dropped segments)


def spine_cable_relief(spine):
    """v18: the spine fin less the cable + LIDAR_CABLE['clr'] (its nose's -y corner at the cable's height). Dec 6: a plain prism (the cable's
    plan buffered by r + clr, from its bottom to its top + clr), not the tube itself: the chain of cylinders and spheres left small curved
    faces that SolidWorks imported as 0 solid bodies"""
    from shapely.geometry import LineString
    K = LIDAR_CABLE
    r = K['d'] / 2 + K['clr']
    plan = LineString([(x, y) for x, y, _ in lidar_cable_path()]).buffer(r, quad_segs=3, join_style=2, mitre_limit=2.0)
    cut = B.prism(plan, K['z'] - r, K['z'] + r)
    out = spine - cut
    if len(out.solids()) > 1:                                          # keep the fin, drop any sliver the cut leaves
        out = max(out.solids(), key=lambda q: q.volume)
    return out


def pedestal_screws():
    """the pedestal's four M3 x 14 down into the deck's existing accessory pilots (plan)"""
    return [tuple(map(float, p)) for p in PED_EARS]


def lidar_screws():
    """the A2's four M3 holes (plan, robot frame: the STEP's part X is robot y, its Z robot x; the square is symmetric either way)"""
    return [(LIDAR_X + sx * LIDAR_HOLE_XY, sy * LIDAR_HOLE_XY) for sx in (1, -1) for sy in (1, -1)]


PED_KEEPOUT = dict(solid=None, plan=None)   # Dec 1 (Fernando: "does the pedestal collide with wheels? its bottom surface can be smaller"): set by
                                           # chassis_mid.pedestal_keepout(): the front wheels' swept envelope + 4 mm (robot frame), cut out of the
                                           # pedestal (it came within 2.2 mm of them at droop, at the tube's foot), and its plan at deck level


def pedestal_plan():
    """the pedestal's footprint on the deck (the flange with its four arms and ears; the top plate is inside it), shapely"""
    c = Point(LIDAR_X, 0.0)
    ears = []
    for x, y in pedestal_screws():                                     # each ear joined to the tube by an arm (the hull with a circle inside it)
        u = (np.array([x, y]) - (LIDAR_X, 0.0)) / math.hypot(x - LIDAR_X, y)
        e = Point(x, y).buffer(PED_EAR_R, 64)
        i = Point(*(np.array([LIDAR_X, 0.0]) + u * (PED_R - 4.0))).buffer(4.0, 64)
        ears.append(union_all([e, i]).convex_hull)
    bosses = [Point(x, y).buffer(PED_BOSS_R, 64) for x, y in lidar_screws()]
    return union_all([c.buffer(PED_R, 128)] + ears + bosses).buffer(2.0, 64).buffer(-2.0, 64)   # rounded where the ears join


def build_pedestal():
    """Nov 30, for the RPLIDAR A2 (fit to its STEP): a flange with four arms out to ears on the deck (4 x M3 x 14 down from above into
    accessory pilots the printed decks already have, PED_EARS: outside the lidar's footprint, clear of the front wheels and the fins), a tube (r 34, bore r 30 with a Ø7.2
    lobe up to each M3 head, in a boss), a ring top plate flush with the A2's Ø76 base (4 x Ø3.4 for the M3 x 8 that come up into the A2; a
    45 deg cone carries the ring over the bore, a 45 deg chamfer out to the plate's rim). No cut-outs for the lead: it leaves the A2 from a
    side edge of its base (Fernando). Prints on its flange, no supports"""
    z0, z1 = Z1, LIDAR_BASE_Z
    c = (LIDAR_X, 0.0)
    zt = z1 - PED_TOP_T                                                # the top plate's underside
    p = B.prism(pedestal_plan(), z0, z0 + PED_FLANGE_T)
    p = p + cyl(PED_R, zt - z0, (*c, (z0 + zt) / 2)) + cyl(PED_TOP_R, PED_TOP_T, (*c, z1 - PED_TOP_T / 2))
    for x, y in lidar_screws():                                        # the bosses round the head lobes
        p = p + cyl(PED_BOSS_R, zt - z0, (x, y, (z0 + zt) / 2))
    h = PED_TOP_R - PED_R                                              # the plate's 4 mm overhang outside the tube: a 45 deg chamfer
    p = p + b.Solid.make_cone(PED_R, PED_TOP_R, h, b.Plane(origin=(*c, zt - h), z_dir=(0, 0, 1)))
    hc = PED_BORE_R - PED_TOP_IN                                       # the ring over the bore: a 45 deg cone under it (Nov 14 audit rule)
    p = p - cyl(PED_BORE_R, zt - hc - z0 + 0.2, (*c, (z0 + zt - hc) / 2))   # the bore (open below)
    p = p - b.Solid.make_cone(PED_BORE_R, PED_TOP_IN, hc, b.Plane(origin=(*c, zt - hc), z_dir=(0, 0, 1)))
    p = p - cyl(PED_TOP_IN, PED_TOP_T + 0.2, (*c, z1 - PED_TOP_T / 2))  # the ring's middle
    for x, y in pedestal_screws():
        p = p - cyl(M3_CLR / 2, PED_FLANGE_T + 0.2, (x, y, z0 + PED_FLANGE_T / 2))
    for x, y in lidar_screws():                                        # M3 clearance + the head's lobe, open below
        p = p - cyl(M3_CLR / 2, PED_TOP_T + 0.2, (x, y, z1 - PED_TOP_T / 2)) - cyl(PED_LOBE_R, zt - z0 + 0.2, (x, y, (z0 + zt) / 2))
    zf0, zf1 = z0 + PED_FLANGE_T + 1.0, zt - h - 1.0                    # v17: the flat on the tube's front, between the flange and the chamfer
    p = p - box(LIDAR_X + PED_R - PED_FLAT, LIDAR_X + PED_R + 5.0, -20.0, 20.0, zf0, zf1)
    import labels as LB
    xf = LIDAR_X + PED_R - PED_FLAT
    arms = [dict(text='', size=6.0, arrow_to=(1, 0, 0), origin=(LIDAR_X + 44.0 * math.cos(math.radians(a)), 44.0 * math.sin(math.radians(a)),
                 z0 + PED_FLANGE_T), normal=(0, 0, 1), up=(1, 0, 0)) for a in (21.8, -21.8)]
    p, PED_MARKS[:] = LB.engrave(p, [dict(text='FRONT', size=4.5, origin=(xf, 0.0, (zf0 + zf1) / 2), normal=(1, 0, 0), up=(0, 0, 1))] + arms)
    if PED_KEEPOUT['solid'] is not None:                               # Dec 1: 4 mm off the front wheels (the tube's foot and the flange)
        v0 = p.volume
        for k in (PED_KEEPOUT.get('cuts') or [PED_KEEPOUT['solid']]):   # Dec 3: one pose at a time (the fused union's cut could run away
            p = p - k                                                  # to 30 GB of memory); the same shape
        sols = sorted(p.solids(), key=lambda s: -s.volume) if hasattr(p, 'solids') else [p]
        p = sols[0]
        PED_KEEPOUT['cut_mm3'] = round(v0 - p.volume, 1)
        PED_KEEPOUT['dropped_mm3'] = [round(s.volume, 2) for s in sols[1:]]
    return p


PED_MARKS = []                             # the engraving report (chassis_mid's checks)


def lidar_screw_solids():
    """{name: solid}: the M3 x 8 pan heads up through the top plate into the A2's threaded holes"""
    import hardware as H
    return {f'bolt_lidar_{k}': H.solid(H.pan((x, y, LIDAR_BASE_Z - PED_TOP_T), (0, 0, 1), LIDAR_SCREW_L, f'bolt_lidar_{k}'))
            for k, (x, y) in enumerate(lidar_screws())}


# ---- height map: the top of everything that stands on the deck, on a 1 mm grid ------------------------------------------------------------
class HeightMap:
    """two layers (moving, static) of the highest z per 1 mm plan cell over the robot; cells at or under the deck's top are empty"""
    ORG, N = -245.0, 490

    def __init__(self):
        self.h = dict(moving=np.full((self.N, self.N), -np.inf), static=np.full((self.N, self.N), -np.inf))

    def cells(self, xy):
        ij = np.floor((np.asarray(xy, float) - self.ORG)).astype(int)
        ok = np.all((ij >= 0) & (ij < self.N), axis=1)
        return ij[ok], ok

    def add_points(self, pts, layer):
        pts = np.asarray(pts, float)
        ij, ok = self.cells(pts[:, :2])
        np.maximum.at(self.h[layer], (ij[:, 0], ij[:, 1]), pts[ok, 2])

    def add_shape(self, s, layer, density=2.0, rng=np.random.default_rng(1)):
        vs, ts = s.tessellate(0.3, 0.3)
        if not ts:
            return
        V = np.array([[q.X, q.Y, q.Z] for q in vs])
        T = np.array(ts, dtype=int).reshape(-1, 3)
        A, Bv, Cv = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
        area = 0.5 * np.linalg.norm(np.cross(Bv - A, Cv - A), axis=1)
        idx = np.repeat(np.arange(len(T)), np.maximum(1, np.ceil(area * density)).astype(int))
        r1, r2 = rng.random(len(idx)), rng.random(len(idx))
        sq = np.sqrt(r1)
        pts = (1 - sq)[:, None] * A[idx] + (sq * (1 - r2))[:, None] * Bv[idx] + (sq * r2)[:, None] * Cv[idx]
        self.add_points(np.vstack([V, pts]), layer)

    def add_box(self, x0, x1, y0, y1, z, layer):
        xs, ys = np.arange(x0, x1 + 0.5, 0.5), np.arange(y0, y1 + 0.5, 0.5)
        X, Y = np.meshgrid(xs, ys)
        self.add_points(np.stack([X.ravel(), Y.ravel(), np.full(X.size, z)], 1), layer)

    def add_wheel(self, i, a, env):
        """the wheel's revolved envelope (pod_rx.wheel_envelope: (x, r) about the axle) of pod i at fork angle a: its top over every cell"""
        from shapely.geometry import LineString
        x0, _, x1, _ = env.bounds
        xg = np.arange(x0, x1 + 0.25, 0.25)
        rg = np.array([(lambda c: c.bounds[3] if not c.is_empty else -1.0)(env.intersection(LineString([(x, -1.0), (x, 500.0)]))) for x in xg])
        ya, za = (float(v) for v in P.rot_pt((0.0, 0.0), a))
        A, xh, yh, m = B.frame(i)
        s = -1.0 if m else 1.0
        g = self.ORG + 0.5 + np.arange(self.N)
        X, Y = np.meshgrid(g, g, indexing='ij')
        dX, dY = X - A[0], Y - A[1]
        xp, yp = dX * xh[0] + dY * xh[1], s * (dX * yh[0] + dY * yh[1])
        r = np.interp(xp, xg, rg, left=-1.0, right=-1.0)
        dy = yp - ya
        inside = (r > 0) & (np.abs(dy) < r)
        z = np.where(inside, za + np.sqrt(np.maximum(r * r - dy * dy, 0.0)) + R_WHEEL, -np.inf)
        self.h['moving'] = np.maximum(self.h['moving'], z)

    def finish(self):
        """empty the cells at or under the deck's top; dilate each layer by its clearance in plan; one 'required lower edge' map"""
        from scipy.ndimage import maximum_filter
        out = np.full((self.N, self.N), -np.inf)
        for layer, c in (('moving', CLR_MOVING), ('static', CLR_STATIC)):
            h = np.where(self.h[layer] > Z1 + 0.01, self.h[layer], -np.inf)
            r = int(math.ceil(c))
            yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
            h = maximum_filter(h, footprint=(xx * xx + yy * yy) <= c * c + 0.25, mode='constant', cval=-np.inf)
            out = np.maximum(out, h + c)
        self.req = out
        return self

    def required(self, pts):
        """the lowest z a fin's edge may take over these plan points"""
        ij, ok = self.cells(pts)
        return float(self.req[ij[:, 0], ij[:, 1]].max()) if len(ij) else -np.inf


# ---- the fins --------------------------------------------------------------------------------------------------------------------------------
def lower_edge(kind, side, hmap, deck_free):
    """per u (1 mm steps over the fin's length): the z its lower edge may come down to, and whether the deck can carry a foot there"""
    u0, u1 = FIN_DIMS[kind]['top']
    w_up, w_deck = FIN_LEG[kind]
    hw = max(w_up, w_deck)
    lc, d, _ = fin_axis(kind, side)
    nv = np.array([-d[1], d[0]])
    us = np.arange(u0, u1 + 1e-6, 1.0)
    vs = np.arange(-hw, hw + 1e-6, 0.5)
    req, ok = [], []
    free = deck_free.buffer(-0.5)
    for u in us:
        pts = [lc + d * (u + du) + nv * v for du in (-0.5, 0.0, 0.5) for v in vs]
        req.append(hmap.required(pts))
        strip = Polygon([tuple(lc + d * uu + nv * vv) for uu, vv in ((u - 0.5, -w_deck - 1), (u + 0.5, -w_deck - 1), (u + 0.5, w_deck + 1), (u - 0.5, w_deck + 1))])
        ok.append(free.contains(strip))
    req = np.array(req)
    zl = np.where(req > Z1, req, np.where(ok, Z1, Z1 + NOFOOT))
    return us, zl, np.array(ok)


def fin_profile(kind, side, hmap, deck_free):
    """the fin's outline in its plane (u, z): flange to deck, less the forbidden region under the generated lower edge (rounded R_EDGE), less
    the lightening arches in long feet. Returns (profile, report)"""
    u0, u1 = FIN_DIMS[kind]['top']
    us, zl, ok = lower_edge(kind, side, hmap, deck_free)
    outline = sbox(u0, Z1, u1, FLOOR2_UNDER)
    forbid = union_all([sbox(u - 0.5, Z1 - 5.0, u + 0.5, z) for u, z in zip(us, zl) if z > Z1 + 1e-6] or [Polygon()])
    prof = outline.difference(forbid.buffer(R_EDGE, 16)) if not forbid.is_empty else outline
    feet = contact_runs(prof)
    arches, crowns = [], []
    for a, c in feet:                                  # lightening arches in the long feet
        L_ = c - a
        if L_ < 2 * ARCH['foot'] + ARCH['span_min']:
            continue
        n = max(1, int(round((L_ - ARCH['foot']) / (ARCH['span_max'] + ARCH['foot']))))
        span = (L_ - (n + 1) * ARCH['foot']) / n
        while span > ARCH['span_max'] and n < 20:
            n += 1
            span = (L_ - (n + 1) * ARCH['foot']) / n
        if span < ARCH['span_min']:
            continue
        for k in range(n):
            s0 = a + ARCH['foot'] + k * (span + ARCH['foot'])
            h = min(ARCH['h'], 0.6 * span)
            pts = [(s0 + span / 2 + span / 2 * math.cos(t), Z1 + h * math.sin(t)) for t in np.linspace(0, math.pi, 25)]
            arches.append(Polygon(pts + [(s0, Z1 - 1.0), (s0 + span, Z1 - 1.0)]).buffer(0))
            crowns.append((s0 + span / 2, Z1 + h))
    if arches:
        prof = prof.difference(union_all(arches))
    if 'web_from' in FIN_DIMS[kind]:                  # no web in the scan band nearer the lidar than web_from (the flange stays)
        prof = prof.difference(sbox(u0 - 1.0, SUPPORT_PLANE_BAND[0] - 8.0, FIN_DIMS[kind]['web_from'], SUPPORT_PLANE_BAND[1] + 2.5))
    prof = prof.buffer(-1.5, 16).buffer(1.5, 16)       # nothing thinner than 3 mm in the plane, outside corners R1.5
    if prof.geom_type == 'MultiPolygon':
        prof = max(prof.geoms, key=lambda q: q.area)
    rep = dict(edge_min_z=round(float(zl.min()), 1), edge_max_z=round(float(zl.max()), 1), deck_ok_mm=int(ok.sum()), length_mm=int(len(us)),
               feet=[[round(a, 1), round(c, 1)] for a, c in contact_runs(prof)], arches=len(arches),
               arch_crowns=[[round(u, 1), round(z, 1)] for u, z in crowns])
    return prof, rep


def contact_runs(prof):
    """the u intervals where the profile stands on the deck (z Z1)"""
    band = prof.intersection(sbox(-1e3, Z1 - 0.1, 1e3, Z1 + 0.3))
    runs = sorted((g.bounds[0], g.bounds[2]) for g in getattr(band, 'geoms', [band]) if not g.is_empty and g.area > 0.01)
    return [(a, c) for a, c in runs if c - a >= FOOT_MIN]


def floor_solid(prof, u, margin=1.5):
    """the fin solid FLOOR_SOLID under its top around a pilot at u (margin beyond the pilot each side)"""
    return prof.contains(sbox(u - FIN_PILOT / 2 - margin, FLOOR2_UNDER - FLOOR_SOLID, u + FIN_PILOT / 2 + margin, FLOOR2_UNDER - 0.5))


SHARED_MARGIN = 1.6                        # Dec 6: a shared station's solid margin: the hole audit's full ring (clearance r 1.7 + 1.3) about
                                           # a r 1.45 pilot (at 0.5 the spine's nose hole had a 77 % ring beside the lidar cutout)
FOOT_END_SHARED = 3.9                      # ... and such a station may come this near its foot's end (the nose foot ends at u 61.5)


def foot_screws(kind, side, prof, screw_ok, keep=()):
    """screw stations along the feet: one in a short foot, one near each end of a longer one and every SCREW_PITCH between; each moved along
    the foot (up to +-6) to the nearest place screw_ok allows, at least FOOT_SCREW_SEP from the others and clear of keep ([(u, half width)]:
    the tail's tie column); [(u, plan (x, y))]. Each also takes a floor screw from above (floor_stations)"""
    out = []

    def ok(uu, a, c, end=FOOT_END):
        if uu < a + end or uu > c - end or any(abs(uu - u_) < FOOT_SCREW_SEP for u_, _ in out):
            return None
        if any(abs(uu - k) < w for k, w in keep):
            return None
        xy = fin_xy(kind, uu, side)
        return (float(xy[0]), float(xy[1])) if screw_ok(float(xy[0]), float(xy[1])) else None

    for a, c in contact_runs(prof):
        L_ = c - a
        if L_ < FOOT_TWO:
            want = [(a + c) / 2]
        elif L_ < 2 * SCREW_PITCH:                     # Nov 15 evening (Fernando: two per front fin, for its alignment with the lidar): a
            want = [a + FOOT_END, c - FOOT_END]        # foot this long gets a screw near each end (Dec 6, later: from the ends inward, so
                                                       # the pair keeps FOOT_SCREW_SEP)
        else:
            n = int(L_ // SCREW_PITCH)
            want = list(np.linspace(a + 9.0, c - 9.0, n))
        for u in want:                                 # Dec 6: first where the floor's screw from above also finds solid fin (the
            dus = sorted(np.arange(-6.0, 6.01, 0.5), key=abs)   # spine's nose: its web starts at web_from), then anywhere on the foot
            pick = next(((u + du, xy) for du in dus if floor_solid(prof, u + du, SHARED_MARGIN)
                         for xy in [ok(u + du, a, c, FOOT_END_SHARED)] if xy), None)
            if pick is None:
                pick = next(((u + du, xy) for du in dus for xy in [ok(u + du, a, c)] if xy), None)
            if pick:
                out.append((float(pick[0]), pick[1]))
    return sorted(out)


def floor_stations(kind, side, prof, screws, floor_ok, keep=()):
    """Dec 6, later: the floor's screws into this fin: one on every foot screw's axis (the same through pilot), then floor-only ones near
    the top's ends (FLOOR_END, unless a shared one is within FLOOR_END_NEAR) and in every run longer than FLOOR_SPAN, each where the fin is
    solid FLOOR_SOLID under its top, PILOT_GAP from the other pilots, clear of keep, and floor_ok(x, y) (off the floor's seams)"""
    u0, u1 = FIN_DIMS[kind]['top']
    st = sorted(u for u, _ in screws if floor_solid(prof, u, SHARED_MARGIN))   # Dec 6: a foot screw's axis takes the floor's screw only
    extra = []                                                                  # where the fin is solid under its top

    def good(u):
        if u < u0 + 5.0 or u > u1 - 5.0 or any(abs(u - v) < PILOT_GAP for v in st + extra) or any(abs(u - k) < w for k, w in keep):
            return False
        if not floor_solid(prof, u):
            return False
        x, y = fin_xy(kind, u, side)
        return floor_ok(float(x), float(y))

    def place(u):
        for du in (0, 1.5, -1.5, 3, -3, 4.5, -4.5, 6, -6, 7.5, -7.5, 9, -9):
            if good(u + du):
                extra.append(float(u + du))
                return True
        return False

    for end in (u0 + FLOOR_END, u1 - FLOOR_END):
        if not any(abs(v - end) < FLOOR_END_NEAR for v in st):
            place(end)
    for _ in range(20):                                # split the longest run until none is over FLOOR_SPAN
        a = sorted(st + extra)
        gaps = [(b_ - a_, a_, b_) for a_, b_ in zip(a[:-1], a[1:]) if b_ - a_ > FLOOR_SPAN]
        if not gaps:
            break
        g, a_, b_ = max(gaps)
        n = int(math.ceil(g / FLOOR_SPAN))
        if not any(place(a_ + g * k / n) for k in range(1, n)):
            break
    return sorted(st + extra), sorted(extra)


FLOOR_SOLID = 12.0                         # a floor screw's fin solid this far under its top (8 mm of thread + the tip's 2 + margin)


def build_fin(kind, side, hmap, deck_free, screw_ok, seam_ok=lambda g: g, floor_ok=lambda x, y: True):
    """the fin solid (robot frame), its foot screws' plan points, its section at the scan plane (the lidar's shadow) and a report"""
    prof, rep = fin_profile(kind, side, hmap, deck_free)
    S = FIN_DIMS[kind]
    w = FIN_FLANGE / 2 + 1.0
    s = B.solid_of(prof, -w, w).rotate(b.Axis.X, 90)                                   # (u, z, across) -> (u, -across, z)
    u0, u1 = S['top']
    zp, (b0, b1) = LIDAR['plane'], SUPPORT_PLANE_BAND
    band = prof.intersection(sbox(-1e3, zp - 0.5, 1e3, zp + 0.5)).bounds
    cone = wedge(band[0], S.get('web', FIN_WEB), u1 + 2.0, side * S.get('shift', 0.0))   # Dec 6: from the lidar's axis (a shifted fin)
    s = s & B.solid_of(fin_cross_section(kind), u0 - 2.0, u1 + 2.0).rotate(b.Axis.X, 90).rotate(b.Axis.Z, 90)   # Dec 3: one thickness
    bc = band_cut(cone, u0, u1)                                                        # ... less what the shadow cone takes in the band
    if bc is not None:
        s = s - bc
    lc, d, bearing = fin_axis(kind, side)
    s = s.rotate(b.Axis.Z, bearing).moved(b.Location((*lc, 0)))
    E = TIE_EDGE                                                                       # Dec 6, later: the side fins' tail tie column
    tail_keep = [(u1 - E['bar'] - E['w'] / 2, E['w'] / 2 + FIN_PILOT / 2 + E['wall'])] if kind == 'side' else []   # kept off the feet's screws
    screws = foot_screws(kind, side, prof, screw_ok, tail_keep)
    floor_u, floor_only = floor_stations(kind, side, prof, screws, floor_ok, tail_keep)
    keys = foot_keys(kind, side, prof, seam_ok, [u for u, _ in screws])
    for k in keys:                                                                     # v17: the feet's locating keys
        s = s + B.prism(k, Z1 - FOOT_KEY['h'], Z1 + 0.01)
    pilots = sorted(set(floor_u) | {u for u, _ in screws})                             # Dec 6, later: one set of through pilots
    for x, y in [tuple(fin_xy(kind, u, side)) for u in pilots]:                      # v17: every pilot the fin's whole height (the feet's M3 x 25
        s = s - cyl(FIN_PILOT / 2, FLOOR2_UNDER - Z1 + 2 * FOOT_KEY['h'] + 2.0, (x, y, (Z1 + FLOOR2_UNDER) / 2))   # from below, the floor's from above)
    # Dec 3: harness channels up from the arches' crowns (fin full width through the band there, clear of every pilot)
    u_full = (FIN_T / 2) / (S.get('web', FIN_WEB) / 2 / band[0])
    cd, chan_u = ARCH_CHANNEL['d'], []
    for uc, zc in rep.get('arch_crowns', []):
        for du in sorted(np.arange(-6.0, 6.1, 1.0), key=abs):            # (arches are >= 26 wide: the channel stays over the void)
            u = float(uc + du)
            if u < u_full + cd / 2 or any(abs(u - up) < cd / 2 + FIN_PILOT / 2 + ARCH_CHANNEL['pilot_wall'] for up in pilots):
                continue
            if not prof.contains(sbox(u - cd / 2 - ARCH_CHANNEL['pilot_wall'], zc + 1.0, u + cd / 2 + ARCH_CHANNEL['pilot_wall'], FLOOR2_UNDER - 0.5)):
                continue
            x, y = fin_xy(kind, u, side)
            s = s - cyl(cd / 2, FLOOR2_UNDER - Z1 + 2.0, (float(x), float(y), (Z1 + FLOOR2_UNDER) / 2))
            chan_u.append(u)
            break
    ties, tie_u = 0, []
    for u0 in TIE_FIN_U.get(kind, ()):                                                 # zip-tie slots through the plate over its free edge
        for du in sorted(np.arange(-TIE_FIN_SEARCH, TIE_FIN_SEARCH + 0.1, 1.0), key=abs):
            u = float(u0 + du)
            hw = TIE_FIN_SLOT[0] / 2
            if any(abs(u - up) < TIE_SCREW_KEEP for up in pilots + chan_u) or any(abs(u - ut) < 4 * hw for ut in tie_u):
                continue                                                               # Nov 14 audit: a slot across a pilot halved it
            cols = [prof.intersection(sbox(uu - 0.01, -1e3, uu + 0.01, 1e3)) for uu in (u - hw - 1.0, u, u + hw + 1.0)]
            if any(c.is_empty for c in cols):
                continue
            z_edge = max(c.bounds[1] for c in cols)
            if z_edge < Z1 + 4.0:                                                      # the edge stands on (or just over) the deck: no tie round it
                continue
            zb = z_edge + TIE_FIN_BAR                                                  # the gable's point
            zt = zb + hw + TIE_FIN_SLOT[1]                                             # the slot's top
            if zt > b0 - 8.0 or not prof.contains(sbox(u - hw - 1.5, zb, u + hw + 1.5, zt + 1.5)):
                continue
            cx, cy = fin_xy(kind, u, side)
            pent = [(-hw, zt), (hw, zt), (hw, zb + hw), (0.0, zb), (-hw, zb + hw)]
            cut = b.extrude(b.Plane.XZ * b.Polygon(*pent, align=None), amount=FIN_FLANGE, both=True)
            s = s - cut.rotate(b.Axis.Z, bearing).moved(b.Location((float(cx), float(cy), 0.0)))
            ties += 1
            tie_u.append(u)
            break
    # Dec 3: tie slots by the tail, for the leads climbing behind the fin (the strap through the slot and round the tail's edge)
    E = TIE_EDGE
    ew = E['w'] / 2
    ue = u1 - E['bar'] - ew
    clash = lambda uu: any(abs(uu - up) < ew + FIN_PILOT / 2 + E['wall'] for up in pilots + chan_u)   # noqa: E731
    pitch, zm = E['pitch'], E['z_margin']
    if kind == 'side':                                                 # v18 (Fernando, Dec 5: "to the side fins, on their back surface away
        while clash(ue) and ue > u1 - TIE_SIDE['bar_max'] - ew:        # from lidar, add slots for zip ties to run harness up and down in the
            ue -= 0.5                                                  # shadow of the lidar"): v17 gave them none (the floor screw at u 232
        pitch, zm = TIE_SIDE['pitch'], TIE_SIDE['z_margin']            # sat where the slot goes): the column moves inboard past it (the tie
                                                                       # round a wider bar), and over the pack's arch the column is short:
                                                                       # a tighter pitch
    edge_z = []
    if not clash(ue):
        col = prof.intersection(sbox(ue - ew - E['wall'], -1e3, u1, 1e3))
        z_lo = (col.bounds[1] if not col.is_empty else Z1) + zm
        zb = z_lo
        while zb + ew + E['h'] < FLOOR2_UNDER - FLANGE_KEY['depth'] - zm:
            zt = zb + ew + E['h']
            if prof.contains(sbox(ue - ew - E['wall'], zb - E['wall'], u1 - 0.5, zt + E['wall'])):
                cx, cy = fin_xy(kind, ue, side)
                pent = [(-ew, zt), (ew, zt), (ew, zb + ew), (0.0, zb), (-ew, zb + ew)]
                cut = b.extrude(b.Plane.XZ * b.Polygon(*pent, align=None), amount=FIN_T, both=True)
                s = s - cut.rotate(b.Axis.Z, bearing).moved(b.Location((float(cx), float(cy), 0.0)))
                edge_z.append(round(zb, 1))
                zb += pitch
            else:
                zb += 2.0
    # Dec 3: the pockets in the fin's top for the floor's keys (upper.py puts the keys under the floor)
    fkeys = flange_key_plans(kind, side, chan_u, floor_u)
    for k in fkeys:
        s = s - B.prism(k.buffer(FLANGE_KEY['clr'], 16), FLOOR2_UNDER - FLANGE_KEY['depth'], FLOOR2_UNDER + 1.0)
    sec = cone.intersection(sbox(band[0], -FIN_FLANGE, band[2], FIN_FLANGE))           # the wedge at the scan plane
    sec = affinity.translate(affinity.rotate(sec, bearing, origin=(0, 0)), *lc)
    rep.update(screws=len(screws), screw_u=[round(u, 1) for u, _ in screws], floor_u=[round(u, 2) for u in floor_u],
               floor_only_u=[round(u, 1) for u in floor_only], tie_slots=ties, tie_u=[round(u, 1) for u in tie_u],
               keys=len(keys), key_area_mm2=round(sum(k.area for k in keys), 1), thickness=FIN_T, u_full_width_in_band=round(u_full, 1),
               channels_u=[round(u, 1) for u in chan_u], channels_xy=[[round(float(v), 2) for v in fin_xy(kind, u, side)] for u in chan_u],
               tail_tie_u=round(ue, 1), tail_tie_z=edge_z,
               flange_keys=[[[round(x, 2), round(y, 2)] for x, y in k.exterior.coords] for k in fkeys])
    return s, [xy for _, xy in screws], sec, rep, keys


def flange_key_plans(kind, side, chan_u=(), floor_u=()):
    """Dec 3: the floor's locating keys over a fin (robot plan): its top strip less FLANGE_KEY['inset'] each side, broken round each floor
    screw (screw_keep) and harness channel; pieces shorter than min_len dropped. upper.py trims them to the floor's quadrants"""
    S = FIN_DIMS[kind]
    u0, u1 = S['top']
    hw = FIN_T / 2 - FLANGE_KEY['inset']
    keep = [(u, FLANGE_KEY['screw_keep']) for u in floor_u] + [(u, ARCH_CHANNEL['d'] / 2 + 2.0) for u in chan_u]
    edges = sorted([(u0 + 2.0, u0 + 2.0)] + [(u - k, u + k) for u, k in keep] + [(u1 - 2.0, u1 - 2.0)])
    lc, d, _ = fin_axis(kind, side)
    nv = np.array([-d[1], d[0]])
    out = []
    for (_, a), (c, _) in zip(edges[:-1], edges[1:]):
        if c - a >= FLANGE_KEY['min_len']:
            q = Polygon([tuple(lc + d * u + nv * v) for u, v in ((a, -hw), (c, -hw), (c, hw), (a, hw))])
            out.append(q.buffer(-1.0, 16).buffer(1.0, 16))
    return out


def fin_top():
    """Dec 3: the fins' top interface chassis_mid wrote (validation/chassis_mid/fin_top.json): {'channels': [(x, y)], 'keys': [Polygon]};
    empty when chassis_mid has not run since"""
    import json
    f = TOOLS.parent / 'validation' / 'chassis_mid' / 'fin_top.json'
    if not f.exists():
        return dict(channels=[], keys=[], floor_u={})
    j = json.loads(f.read_text(encoding='utf-8'))
    return dict(channels=[tuple(p) for p in j['channels']], keys=[Polygon(k) for k in j['keys']], floor_u=j.get('floor_u', {}))


def foot_keys(kind, side, prof, seam_ok, screws_u=()):
    """v17: the locating keys under the fin's feet (robot plan polygons): each foot's contact run less FOOT_KEY['end'] at its ends, its width
    at the deck less FOOT_KEY['inset'] each side, cut back from the deck's seams (seam_ok(polygon) -> the parts of it each on one piece).
    Dec 7: a key ending inside a screw's wall ring (FOOT_KEY['ring']) stops short of the ring instead, so no pilot breaks out of its end
    (the spine's nose screw at u 57.6 sat 2 mm inside its key's end: a 60 deg sector of the pilot open over the key's 2 mm)"""
    _, w_deck = FIN_LEG[kind]
    hw = w_deck - FOOT_KEY['inset']
    lc, d, _ = fin_axis(kind, side)
    nv = np.array([-d[1], d[0]])
    out = []
    ring = FOOT_KEY['ring']
    for a, c in contact_runs(prof):
        u0, u1 = a + FOOT_KEY['end'], c - FOOT_KEY['end']
        for u in screws_u:
            if u0 < u < u1 and u1 - u < ring:
                u1 = u - ring
            if u0 < u < u1 and u - u0 < ring:
                u0 = u + ring
        if u1 - u0 < FOOT_KEY['min_len']:
            continue
        g = seam_ok(Polygon([tuple(lc + d * u + nv * v) for u, v in ((u0, -hw), (u1, -hw), (u1, hw), (u0, hw))]))
        for q in getattr(g, 'geoms', [g]):
            if q.area > FOOT_KEY['min_len'] * hw:
                out.append(q.buffer(-1.0, 16).buffer(1.0, 16))                # rounded corners
    return out


def build_fins(hmap, deck_free, screw_ok, seam_ok=lambda g: g, floor_ok=lambda x, y: True):
    """{name: solid}, the feet's screw points, the scan-plane sections, the report, the feet's keys (robot plan)"""
    parts, feet, sections, rep, keys = {}, [], [], {}, []
    for name, kind, side in FINS:
        s, pts, sec, r, k = build_fin(kind, side, hmap, deck_free, screw_ok, seam_ok, floor_ok)
        parts[name] = s
        feet += pts
        sections.append((name, sec))
        rep[name] = r
        keys += k
    return parts, feet, sections, rep, keys


def flange_plans():
    """plan polygons of the fins' flanges under the floor (upper.py)"""
    out = []
    for _, kind, side in FINS:
        u0, u1 = FIN_DIMS[kind]['top']
        a, d = fin_xy(kind, u0, side), fin_xy(kind, u1, side)
        n = np.array([-(d - a)[1], (d - a)[0]]) / np.linalg.norm(d - a) * FIN_FLANGE / 2
        out.append(Polygon([a + n, d + n, d - n, a - n]))
    return union_all(out)
