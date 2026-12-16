"""v15 upper robot: the second floor and everything on it (cad/v11-v14's, unchanged in place: the floor stays at z 176.5). build123d,
STEP review only.

    python -B upper.py [build|check|export|render|all]        (omni-robot-sim interpreter)

v15 (Nov 14 2026): it stands on fins.py's fins (their flanges and floor screws: fins.FINS / floor_pts, the same points as v14's) on the mid
deck (chassis_mid.py); its check runs against world.py's base. The battery is no longer here: it hangs under the deck (chassis_mid.BATTERY);
the bin deck now holds only the computer down, and the battery's old place under it is free. The front fins' long M3s through the floor are
gone (one floor screw at the same point instead). The history below is v11-v14's.

What it adds over the base (first floor, pods, fins):
 * SECOND FLOOR: a 5 mm PETG plate (z 176.5..181.5, r 218) in four quadrant pieces (each fits the 256 bed). Under it, 6 x 6 lips: round
   the rim and along the two side seams (x = 0), where the quadrants bolt together through the lips (horizontal M3 x 12) on the bench
   before the floor goes on. The rear seam (y = 0) lies on the spine fin's flange: its five floor screws straddle the seam, each head
   clamping both quadrants. The front seam is tied by the arm riser and the screen housing. No lip crosses the fins' flanges or the
   lidar's top. 13 M3 x 12 down into the fins' flanges (chassis.py's floor pilots). Bosses under the floor give every device screw 6 mm.
 * ARM: cad/v10's reconciled riser and adapter (REC_arm_riser, REC_arm_adapter: they were drawn for the same 181.5 floor top and the sim's
   arm height), its 12 V buck on the riser's side, and the SO-101's official parts placed by omni_arm's kinematics at the stow pose.
 * ELECTRONICS BLOCK (layout_study.py's F): computer (GMKtec M5 Ultra, Dec 3; was the BMAX B8A Pro envelope) in four corner clips, battery (OVONIC 6S 5200) in a tray with
   two strap slots, power board and Teensy carrier stacked on one hole pattern (40 mm posts, one M3 x 60 per corner into the floor), servo
   bus adapter by the arm. Labelled (raised text), with the plugs and leads of layout_study.py.
 * BIN DECK over the block on four posts: the v10 bin (120 x 120 x 70) on it, the arm drops into it from above (arm_sweep.py); the deck
   holds the computer and the battery down (3 mm over the computer). (Nov 18: the e-stop pod on its rear corner is gone; Dec 4: the
   IDEC e-stop stands on floor 2's rear, estop_stand(), and the power rocker is on floor 1 by the INA226, electrical.rocker().)
 * FACE: the 5 in 800 x 480 panel upright on a frame behind the bin (screen_study.py: in front of the arm the SO-101's own shoulder takes
   the room); its crown carries the USB mic array (on standoffs) and the speaker (in a cup under a grille cover).
Round 12 (Nov 4, after the review): the battery slides out to the left (+y) under the deck (tray open at both ends; strap opened and XT90
unplugged first); the SO-101's base is held by four printed L-clamps (its model has no screw holes); the riser's two floor screws over the
lidar moved off it (they had 5 mm of thread); ribs under the rear quadrants from the spine to the rear deck posts, the rim and the side fins.
Round 15 (Nov 4, Fernando): the arm riser runs on forward under the whole adapter (RISER_EXT; the SO-101's base stood on a 75 mm
cantilever); the floor follows chassis.py's five fins (the spine on to x 70 under the front seam: its tab there at x 40, the seam screw at
x 50 gone) and takes the front fins' two long M3 through it.
Dec 3 2026 (v17, Fernando: "10 mm mounting holes on the 2nd floor + trays for components; few zip ties, more holes than zip ties"): the
floor gets the deck's rule (floor_layout): M3 pilots on a 10 mm square grid on the robot's origin (the deck's grid: the two floors' holes line
up), each with a boss under the plate (5 + 4 = 9 mm of thread, FLOOR_GRID_PILOT by the Dec 1 rule), wherever the plate is plain and a boss
fits under it; the 54 hand-placed tie pairs become a few on a 60 mm lattice plus two beside each harness slot, their slots in grid cells. Every
holder on the floor (the 19 V, INA3221 and hub trays, the carrier's tray, the computer's clips, the IMU holder, the switch housing) screws
into grid pilots, so a device that turns out another size takes a reprinted holder, never a new hole. The old 30 mm GRID_PILOTS and the
device-specific floor pilots are gone.
Dec 3, later (Fernando: "zip ties are for future proofness, they should be everywhere, including under devices"; "make the upper floor 10 mm
thick and a simple plate"): the floor is a plain 10 mm plate (z 176.5..186.5: it grows up, the lidar's top is 3.8 under it), no bosses, rim
lips or ribs; every grid pilot has the full 10 mm of thread (Ø2.9). The side and front seams are half-laps inside the plate (the lip
quadrant's lower 6 mm under the other's upper 4; M3 x 10 down through both, heads on top), the dovetails as before. The arm riser is 5 mm
shorter (its foot plate drops into place over the plate's new top), so the arm, the D435, the bin deck and the face stay where they were;
the computer stands on the plate (its clips' floors are outside it). Tie pairs on a 20 mm lattice over the whole floor, under the devices
too, each slot in a grid cell, so they cost no pilots.
Nothing here is printed, wired or load-tested. Purchased parts are envelopes unless a vendor model is named.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
import build123d as b
from shapely import affinity, union_all
from shapely.geometry import LineString, Point, Polygon, box as sbox

sys.path.insert(0, str(Path(__file__).resolve().parent))
import base as B                                                       # noqa: E402
import fins as F                                                       # noqa: E402
import hardware as H                                                   # noqa: E402
import devices as LS                                              # noqa: E402
import pod as P                                                        # noqa: E402
import wheel_motor as W                                                # noqa: E402
import palette as PAL                                                  # noqa: E402
from dims import M3_PILOT, M3_CLR, DOVETAIL_CLR, HARNESS_SLOT_U, HARNESS_SLOT_R, TIE_SLOT_L, TIE_SLOT_W, m3_pilot   # noqa: E402
from step_colour import write_part, write_step, unlink_retry   # noqa: E402

OUT = W.ROOT / 'step_export' / 'upper'
VAL = W.ROOT / 'validation' / 'upper'
REF = W.REF                                                            # every reused / vendor file is read from this version's reference/ (cad/solidworks.md 17)
REF_PARTS = REF / 'parts'                                              # the SO-101, buck, bin, display, mic, speaker, riser + adapter STEPs
box, cyl = P.box, W.cyl

Z_UNDER, Z_TOP = F.FLOOR2_UNDER, F.FLOOR2_TOP                  # 176.5 / 186.5 (Dec 3: the 10 mm plate; 181.5 before)
Z_V10 = 181.5                                                          # the floor top v10's riser, bin and screws were drawn on
DZ_RISER = Z_TOP - Z_V10                                               # Dec 3: the riser's foot plate rises this much, its top stays (z 212)
FLOOR_KEY_SEAM = 1.5                                                   # Dec 3: a floor key keeps this far inside its quadrant and off the laps
LAP_TAB_KEEP = 2.5                                                     # ... the plate stays whole this far round a dovetail (a hole by its neck
                                                                       # straddled the lap)
R_FLOOR = 218.0                                                        # bumper inside r 222.2
LIP_W, LIP_D = 6.0, 6.0                                                # the 5 mm plate's lips (gone Dec 3); harness.py's floor tables still read them
SEAM = 0.1                                                             # each quadrant stops this far off its seam line
FLOOR_O = (6.0, -10.0)                                                 # Dec 6, later: the seams cross here, as the deck's (chassis_mid.SEAM_O;
                                                                       # Fernando: "fastener holes in the middle of two decks, 2 semi circular
                                                                       # holes": on x = 0 / y = 0 the rear seam ran down the spine's flange and
                                                                       # split its floor screws; on the deck's lines every fin screw is already
                                                                       # off them, and the fins' floor screws share the deck's holes)
BOSS_D, BOSS_H = 8.0, 4.0                                              # the 5 mm plate's bosses (gone Dec 3); harness.py's grid check still reads them
CB = (7.2, 2.9)
LID_Z = (239.5, 245.5)                                                 # bin deck: 3 mm over the computer (top 236.5)
LID_X, LID_Y = (-200.0, 20.0), 100.0                                   # round 12: front edge 16 (was 12) to carry the front posts; round 13: 18;
                                                                       # Dec 7: 20, for the front posts at x 12
POSTS = ((12.0, 84.0), (12.0, -84.0), (-150.0, 97.0), (-150.0, -97.0))  # clear of the battery's XT90 end and the computer's plugs; round 12:
                                                                       # Dec 7: front pair x 10 -> 12, so their keys (POST_KEY, off the x 6 seam)
                                                                       # keep a full wall round the pilot;
                                                                       # front posts 3 mm forward, off the battery's way out (+y); round 13:
                                                                       # (8, 92) -> (10, 84): its floor screw's head sat in the side fin's
                                                                       # flange and the seam lip, with no boss under it
# Nov 18 (Fernando): the main button is his Switch.SLDPRT (reference/electronics/switch.step: a round snap-in rocker for a Ø20 hole, Ø23
# bezel, three 4.8 mm tabs). Its model's frame: +y out of the panel (bezel's back at y 23.1), the rocker tilting about x, the key rib at -x.
# Dec 3, later (Fernando: "the on/off switch should be rotated 90 deg, so it is parallel with the deck, therefore a sturdier stand with 4
# legs"): the rocker points UP from a flat top plate on four legs over a base frame screwed to the floor. The bin deck covers the old rear-rim
# place (y +-100), so the stand moves to the open rear-right corner, outside the bin deck, reached from above; the INA3221 moved 12 mm for it.
ESTOP = dict(at=(-120.0, -140.0), top=Z_TOP + 72.0, t=4.0, hole_r=11.15 + 0.2, notch=(3.2 + 0.2, 24.1 + 0.2), plate=(24.0, 31.0),
             plate_r=6.0, wall=(23.0, 28.0), base=(40.0, 31.0), base_r=8.0, base_t=3.0, opening=(18.0, 17.0), screw_at=(32.0, 14.0),
             screw_l=10.0)
# Dec 4 (Fernando): the real e-stop (IDEC HW1B-V4F11-R, estop_model.py) on floor 2 where the rocker was (the rocker went to floor 1 by the
# INA226, electrical.rocker). A signal only: its NC block on a 2-wire lead to the carrier (J19), the Teensy stops the drives over CAN.
# at: centre (plan); top: the panel's top face (the nameplate sits on it; the mushroom's top 32 over it, its blocks 53.4 under it); t: the
# panel (0.8-6 allowed); hole_r / notch: IDEC's Ø22.3 cutout and its 3.2 wide anti-rotation notch to 24.1 (both +0.2 printed); plate: the
# panel's half sizes x, y (the Ø60 nameplate overhangs it in x); wall: the two side walls' inner / outer y (the blocks are 41.4 long in y),
# the +-x sides open (the terminals' screws face +-x, the lead leaves there); base: the frame's half sizes, its middle opening (half x, y);
# screw_at: the four floor screws' wanted offset (outside the plate in x, so a driver reaches them from above)
POST_W = 14.0
# Dec 7 (Fernando: "add mounting features to the columns that support the 3rd deck ... on 2nd deck for easy alignment and no rotation"): a
# square key under each bin-deck post (its section less `inset` a side, rounded r) drops into a pocket in floor 2's top (clr a side, depth),
# so the post stands located and square while its one screw goes in from below; the key keeps seam_keep off floor 2's seams (the front
# posts stand 4 mm from the x 6 seam: their keys are the part of the square on the post's side of it)
POST_KEY = dict(h=2.0, inset=1.5, r=1.0, clr=0.15, depth=2.2, seam_keep=2.5)


def post_key_plan(x, y):
    """Dec 7: the locating key under the bin-deck post at (x, y) (robot plan): the post's square less POST_KEY['inset'], off the seams"""
    h = POST_W / 2 - POST_KEY['inset']
    k = sbox(x - h, y - h, x + h, y + h)
    band = union_all([sbox(FLOOR_O[0] - POST_KEY['seam_keep'], -500, FLOOR_O[0] + POST_KEY['seam_keep'], 500),
                      sbox(-500, FLOOR_O[1] - POST_KEY['seam_keep'], 500, FLOOR_O[1] + POST_KEY['seam_keep'])])
    k = k.difference(band)
    k = max(getattr(k, 'geoms', [k]), key=lambda q: q.area)
    return k.buffer(-POST_KEY['r'], 16).buffer(POST_KEY['r'], 16)


def post_pockets():
    """Dec 7: the posts' pockets in floor 2's top (plan)"""
    return union_all([post_key_plan(x, y).buffer(POST_KEY['clr'], 16) for x, y in POSTS])
DZ_BIN = LID_Z[1] - Z_V10                                              # the v10 bin (drawn on the 181.5 plate) raised onto the deck
STOW = 'stow'

# Nov 13: the printed parts take their filament (palette.py; README "Filament colours"); the rest keep role colours for review
COL = dict(floor=PAL.WHITE, riser=PAL.ORANGE, deck=PAL.WHITE, post=PAL.WHITE, bracket=PAL.WHITE,
           housing=PAL.WHITE, display=(0.05, 0.05, 0.08), computer=(0.35, 0.45, 0.85), battery=(0.85, 0.25, 0.25),
           power=(0.95, 0.60, 0.10), mcu=(0.20, 0.65, 0.30), servo_adapter=(0.60, 0.30, 0.75), plug=(0.12, 0.12, 0.12),
           label=(0.97, 0.97, 0.97), arm=PAL.WHITE, servo=(0.10, 0.10, 0.12), bin=PAL.ORANGE, audio=(0.30, 0.30, 0.34),
           estop=(0.85, 0.10, 0.10), switch=(0.15, 0.15, 0.15), buck=(0.10, 0.40, 0.70),
           conv=(0.78, 0.80, 0.83), grommet=(0.08, 0.08, 0.08), wire_red=(0.80, 0.10, 0.10), wire_black=(0.10, 0.10, 0.10),
           wire_yellow=(0.90, 0.80, 0.10))                            # Dec 3: the converters' aluminium cases and their leads


def colour(name):
    n = name.split('/')[-1]
    if PAL.colour(n):                                                  # printed parts (and the SO-101's): their filament
        return PAL.colour(n)
    for k in sorted(COL, key=len, reverse=True):
        if n.startswith(k) or n.startswith('floor2') and k == 'floor':
            return COL[k]
    if n.startswith(('bolt', 'm3', 'dowel', 'nut')):
        return H.MAGENTA
    return (0.7, 0.7, 0.7)


def prism(g, z0, z1):
    return B.prism(g, z0, z1)


def label(text, at, size=5.0, up=0.6, yaw=0.0):
    """raised text on a top face at `at` (x, y, z), reading along robot x turned by yaw"""
    t = b.Text(text, font_size=size, align=(b.Align.CENTER, b.Align.CENTER))
    s = b.extrude(t, amount=up)
    return s.rotate(b.Axis.Z, yaw).moved(b.Location(at))


def step(path, loc=None):
    s = b.import_step(str(path))
    s = s if isinstance(s, b.Shape) and not isinstance(s, b.Compound) or len(s.solids()) != 1 else s.solids()[0]
    return s if loc is None else s.moved(loc)


def mat_loc(M):
    return W.loc(np.asarray(M, float)[:3, :])


# ---- the fins' flanges and screws (from chassis.py) -------------------------------------------------------------------------------------
def fin_flanges():
    """plan polygons of the fins' flanges under the floor, their floor-screw points and (round 15) the front fins' long bolts (through the
    floor, heads on its top: chassis.py's records)"""
    out, pts, long_ = [], [], []
    for _, kind, side in F.FINS:
        S = F.FIN_DIMS[kind]
        u0, u1 = S['top']
        a, d = F.fin_xy(kind, u0, side), F.fin_xy(kind, u1, side)
        n = np.array([-(d - a)[1], (d - a)[0]]) / np.linalg.norm(d - a) * F.FIN_FLANGE / 2
        out.append(Polygon([a + n, d + n, d - n, a - n]))
        pts += F.floor_pts(kind, side)
        if 'bolt' in S:
            long_.append(tuple(F.fin_xy(kind, S['bolt'], side)))
    return union_all(out), pts, long_


# ---- second floor ----------------------------------------------------------------------------------------------------------------------
QUADS = dict(FL=(1, 1), RL=(-1, 1), RR=(-1, -1), FR=(1, -1))


def quad_region(sx, sy):
    q = affinity.translate(sbox(min(0, sx * 400), min(0, sy * 400), max(0, sx * 400), max(0, sy * 400)), FLOOR_O[0] + sx * SEAM, FLOOR_O[1] + sy * SEAM)
    return Point(0, 0).buffer(R_FLOOR, 360).intersection(q)


def lidar_keepout():
    return Point(F.LIDAR_X, 0).buffer(F.LIDAR['d'] / 2 + 4.0, 64)


# Dec 3, later (Fernando: "why are the dovetails on the 2nd floor so fancy, wouldn't regular dovetails like in the first floor work?"): the
# deck's joint (chassis_mid.SEAMS / TAB): dovetail half-laps. On every seam FL and RR are the lower quadrants: a lower quadrant's bottom
# layer runs across the seam as a dovetail tab into a socket in the other's bottom layer, whose top layer covers it; 2 x M3 x 10 down from
# the top through the cover into the tab (heads on the top: the 3.5 mm cover leaves no room for a counterbore; 6.5 mm of thread, the tip
# flush with the underside). RL and FR drop onto FL and RR. Where a lap's screws would sit under a device (the computer covers most of the
# rear seam) the lap stays a plain dovetail lap. Replaces round 13-Dec 3's full-depth dovetails + separate half-lap lips + screws up from
# below (a 5 mm plate's workaround). The riser's foot ties the front seam past x 97.
LAP_Z = Z_UNDER + 6.5                                                   # the lap line: tab below, cover above
LAP_TAB = dict(neck=8.0, flare=11.0, depth=13.0, root=1.0, clr=0.05, r=0.5)   # the deck's TAB (clr: the dovetail coupon's best fit)
LAP_SCREW = dict(du=4.5, dv=6.5, l=10.0)                                # two screws at u +- du, dv into the tab; M3 x 10
LAP_FIX_KEEP = 4.5                                                      # a fixed screw (fin, post, riser) this far outside a tab
LAP_DEV_KEEP = 4.5                                                      # a lap screw this far outside a device / holder outline
FIN_SCREW_L = 18.0                                                      # Dec 3: the fins' floor screws, M3 x 12 -> 18 through the 10 mm plate (8 in the fin)
# seams: (lower quadrant, upper quadrant, the seam's direction ('y': the seam x = FLOOR_O[0]; 'x': y = FLOOR_O[1]), nominal lap positions
# along it). Dec 6, later (Fernando: "why dovetails with no holes on upper deck, how do the decks join together? ... look at the lower deck"):
# every lap is screwed, as the deck's (2 x M3 each; flat heads countersunk flush in the cover where a device stands over them), 3-4 per seam
SEAMS = (('FL', 'RL', 'y', (40.0, 95.0, 150.0, 195.0)),
         ('RR', 'FR', 'y', (-45.0, -95.0, -150.0, -195.0)),
         ('FL', 'FR', 'x', (25.0, 70.0)),                               # past x 102 the arm tower's floor screws tie the seam
         ('RL', 'RR', 'x', (-30.0, -90.0, -150.0, -200.0)))            # Dec 6: RL's tabs into RR (-y): RR's reached +y over the spine
                                                                       # (y 0: its floor screws, its Ø7 channel holes) and none fitted


def seam_pt(axis, along, across):
    """a point `along` the seam and `across` it (the seams: x = FLOOR_O[0] ('y'), y = FLOOR_O[1] ('x'))"""
    return (FLOOR_O[0] + across, along) if axis == 'y' else (along, FLOOR_O[1] + across)


def across_sign(axis, quad):
    return QUADS[quad][0] if axis == 'y' else QUADS[quad][1]


def lap_tab(axis, u, into, grow=0.0):
    """the tab at `along` u reaching across the seam toward the side whose across sign is `into` (narrow at the seam, flaring away)"""
    T = LAP_TAB
    loc = Polygon([(u - T['neck'], -T['root']), (u + T['neck'], -T['root']), (u + T['flare'], T['depth']), (u - T['flare'], T['depth'])])
    loc = loc.buffer(-T['r'], 16, join_style=1).buffer(T['r'] + grow, 16, join_style=1)
    return Polygon([seam_pt(axis, x_, into * y_) for x_, y_ in loc.exterior.coords])


def no_lip_region(flange):
    """where nothing may hang under the plate: the fins' flanges (the floor sits on them) and the lidar's top"""
    return union_all([flange.buffer(1.0), lidar_keepout(), Point(0, 0).buffer(1)])


_SEAMS_CACHE = {}


def seam_layout(flange=None):
    """the laps: tabs (per lower quadrant), sockets (per upper quadrant), screws [(x, y, upper, lower)]; lips: none (kept for callers).
    Each lap takes the first offset from its nominal (0, +-5 .. +-30) whose tab keeps LAP_FIX_KEEP off every fixed screw (the fins', the
    posts', the riser's) and stays inside the plate; its screws only where both keep LAP_DEV_KEEP off every device and holder outline"""
    if 'v' in _SEAMS_CACHE:
        return _SEAMS_CACHE['v']
    _, fin_pts, long_pts = fin_flanges()
    fixed = [tuple(p) for p in fin_pts + long_pts] + list(POSTS) + list(RISER_FLOOR_SCREWS)
    fixed_g = union_all([Point(p).buffer(M3_CLR / 2 + LAP_FIX_KEEP) for p in fixed]
                        # Dec 6 (Fernando: "check integrity of all dovetails"): + the Ø7 holes over the fins' harness channels (two on the rear
                        # seam cut 23-26 mm2 out of the tabs at x -30 and -170)
                        + [Point(p).buffer(F.ARCH_CHANNEL['floor_d'] / 2 + LAP_FIX_KEEP) for p in F.fin_top()['channels']])
    devices = union_all(holder_plans() + [riser_foot_plan()])
    disc = Point(0, 0).buffer(R_FLOOR - 3.0, 360)
    tabs, sockets, screws, laps = {k: [] for k in QUADS}, {k: [] for k in QUADS}, [], []
    for low, up, axis, nominal in SEAMS:
        into = across_sign(axis, up)
        for u0 in nominal:
            for du in (0, 5, -5, 10, -10, 15, -15, 20, -20, 25, -25, 30, -30, 35, -35, 40, -40):
                u = u0 + du
                t = lap_tab(axis, u, into)
                if not disc.contains(t.buffer(LAP_TAB['clr'] + 2.6)) or t.buffer(LAP_TAB['clr']).intersects(fixed_g):
                    continue
                if any(t.distance(o) < 6.0 for o in tabs[low]):
                    continue
                sc = [seam_pt(axis, u + k * LAP_SCREW['du'], into * LAP_SCREW['dv']) for k in (-1, 1)]
                flat = any(devices.distance(Point(p)) <= LAP_DEV_KEEP or devices.contains(Point(p)) for p in sc)   # under a device: flush
                tabs[low].append(t)
                sockets[up].append(t.buffer(LAP_TAB['clr'], join_style=2))
                screws += [(x, y, up, low, flat) for x, y in sc]
                laps.append(dict(seam=f'{low}/{up}', along=u, screws=2, heads='flat, countersunk' if flat else 'pan'))
                break
            else:
                laps.append(dict(seam=f'{low}/{up}', along=u0, placed=False))
    out = dict(lips={k: Polygon() for k in QUADS}, tabs=tabs, sockets=sockets, screws=screws, laps=laps)
    _SEAMS_CACHE['v'] = out
    return out


def build_floor(holes_thru, pilots, flange, fin_pts, notch=None, ties=(), pilot_d=None, driver=()):
    """four quadrants of a plain 10 mm plate (Dec 3, Fernando: "a simple plate"; no bosses, rim lips or ribs); holes_thru: [(x, y)] Ø3.4
    (screws down through the floor into something below); pilots: [(x, y)] thread-forming pilots (Ø pilot_d, FLOOR_GRID_PILOT) through the
    plate; the seams are dovetail half-laps (seam_layout; Dec 3, later: the deck's joint); notch (v13): a plan region cut from the front edge for the D435; ties: the floor's tie pairs [(x, y, deg)] (floor_layout)"""
    pilot_d = pilot_d or FLOOR_GRID_PILOT
    parts, hw, info = {}, [], {}
    fin_top = F.fin_top()                                                 # Dec 3: the fins' channels and key plans (chassis_mid writes them)
    info['fin_channels'] = [[round(x, 1), round(y, 1)] for x, y in fin_top['channels']]
    pocket_cuts, bosses = [], {}                                          # Dec 9: floor pockets; key index -> its bosses' plans
    S = seam_layout(flange)
    tabs, sockets, screws, lip_all = S['tabs'], S['sockets'], S['screws'], S['lips']
    info['laps'] = S['laps']
    pilots = list(dict.fromkeys((round(float(x), 2), round(float(y), 2)) for x, y in pilots))   # one hole per place
    tie_g = tie_cutters(ties)
    keep = union_all([g for v in list(tabs.values()) + list(sockets.values()) for g in v] or [Polygon()]).buffer(LAP_TAB_KEEP)
    for nm, (sx, sy) in QUADS.items():
        reg = quad_region(sx, sy)
        plate = reg
        s = prism(plate, Z_UNDER, Z_TOP)
        if tabs[nm]:                                                      # Dec 3, later: its tabs, the bottom layer across the seams
            s = s + prism(union_all(tabs[nm]), Z_UNDER, LAP_Z)
        if sockets[nm]:                                                   # ... the sockets for the others' tabs under its top layer
            s = s - prism(union_all(sockets[nm]), Z_UNDER - 1.0, LAP_Z)
        # Dec 3 (Fernando: lego-like features between the fins and the floor): keys under the plate into the fins' top pockets, each whole
        # inside this quadrant's own plate, off the seams' laps and the dovetails (the spine lies on the rear and front seams: it gets none)
        own = reg.buffer(-FLOOR_KEY_SEAM).difference(union_all([g for g in lip_all.values() if not g.is_empty] or [Polygon()]).buffer(FLOOR_KEY_SEAM))
        own = own.difference(keep.buffer(1.0))
        for ki, k in enumerate(fin_top['keys']):
            g = k.intersection(own)
            for q in getattr(g, 'geoms', [g]):
                if q.geom_type == 'Polygon' and not q.is_empty and q.area >= F.FLANGE_KEY['min_len'] * 2.0:
                    qr = q.buffer(-0.5, 8).buffer(0.5, 8)
                    # Dec 9 (Fernando): no key under the plate, so the quadrant prints top up (its underside on the bed, its top matte).
                    # A pocket instead, for the glue-in key's boss (GLUE_KEY)
                    pocket_cuts.append(prism(qr.buffer(GLUE_KEY['clr'], 16), Z_UNDER - 1.0, Z_UNDER + GLUE_KEY['boss_h'] + GLUE_KEY['top_gap']))
                    bosses.setdefault(ki, []).append(qr)
                    info.setdefault('fin_keys', {}).setdefault(nm, []).append(round(q.area, 1))
        if pocket_cuts:
            s = s.cut(*pocket_cuts)
            pocket_cuts.clear()
        near = reg.buffer(FLOOR_PITCH)
        cuts = [cyl(pilot_d / 2, Z_TOP - Z_UNDER + 1.0, (x, y, (Z_TOP + Z_UNDER) / 2)) for x, y in pilots if near.contains(Point(x, y))]
        cuts += [cyl(M3_CLR / 2, Z_TOP - Z_UNDER + 1.0, (x, y, (Z_TOP + Z_UNDER) / 2)) for x, y in holes_thru if near.contains(Point(x, y))]
        cuts += [cyl(DRIVER_HOLE['d'] / 2, Z_TOP - Z_UNDER + 1.0, (x, y, (Z_TOP + Z_UNDER) / 2)) for x, y in driver if near.contains(Point(x, y))]   # v18
        for x, y, up, low, flat in screws:                                # Dec 3, later: down through the cover (clearance), a pilot in the tab
            if near.contains(Point(x, y)):
                cuts.append(cyl(M3_CLR / 2, Z_TOP - LAP_Z + 0.2, (x, y, (Z_TOP + LAP_Z) / 2)))
                cuts.append(cyl(M3_PILOT / 2, LAP_Z - Z_UNDER + 0.2, (x, y, (LAP_Z + Z_UNDER) / 2)))
                if flat:                                                  # Dec 6, later: under a device, a flat head flush in a countersink
                    r0, r1 = H.FLAT_HEAD[3.0] / 2 + 0.25, M3_CLR / 2
                    cuts.append(b.Solid.make_cone(r0, r1, r0 - r1, b.Plane(origin=(x, y, Z_TOP), z_dir=(0, 0, -1))))
                    cuts.append(cyl(r0, 0.5, (x, y, Z_TOP + 0.24)))
        cuts += [prism(g, Z_UNDER - 1.0, Z_TOP + 1.0) for g in list(SLOTS.values()) + tie_g if near.intersects(g)]
        cuts += [cyl(F.ARCH_CHANNEL['floor_d'] / 2, Z_TOP - Z_UNDER + 2.0 + F.FLANGE_KEY['h'], (x, y, (Z_TOP + Z_UNDER) / 2))   # Dec 3: over
                 for x, y in fin_top['channels'] if near.contains(Point(x, y))]   # the fins' harness channels (on a seam: a notch in each)
        if cuts:                                                          # Dec 3: hundreds of holes: one cut, not one each
            s = s.cut(*cuts)
        info.setdefault('pilots_per_quadrant', {})[nm] = sum(1 for x, y in pilots if plate.contains(Point(x, y)))
        if notch is not None and reg.intersects(notch):
            v0 = s.volume
            s = s - prism(notch, Z_UNDER - 1.0, Z_TOP + 1.0)
            info.setdefault('notch_removed_mm3', {})[nm] = round(v0 - s.volume, 0)
        parts[f'floor2_{nm}'] = s
        info[nm] = dict(bbox=[round(v, 1) for v in tuple(s.bounding_box().size)], tabs=len(tabs[nm]), sockets=len(sockets[nm]))
    for x, y, up, _, flat in screws:
        if flat:
            hw.append(dict(kind='flat', size=3.0, L=LAP_SCREW['l'], p=(x, y, Z_TOP), d=(0.0, 0.0, -1.0), name=f'bolt_seam_{up}'))
        else:
            hw.append(H.pan((x, y, Z_TOP), (0, 0, -1), LAP_SCREW['l'], f'bolt_seam_{up}'))
    for x, y in fin_pts:                                                  # down into the fins' flanges (chassis.py's floor pilots)
        hw.append(H.pan((x, y, Z_TOP), (0, 0, -1), FIN_SCREW_L, 'bolt_floor_fin'))
    parts.update(glue_keys(fin_top['keys'], bosses, info))
    return parts, hw, info


# Dec 9 (Fernando: "the top deck parts have protrusions that match the support fins. These protrusions force me to print the part upside
# down ... shiny. I want to print the decks upside up. Create additional parts that act as those protrusions that I can glue to the already
# printed fins. On the upper decks make those protrusions cavities instead"). One glue-in key per fin pocket that had a floor key over it
# (key_fin_<n>): a base that fills the fin's printed pocket (the pocket's plan less F.FLANGE_KEY['clr'], i.e. the key's own plan: 0.15 a side
# for the glue; base_h, 0.05 under the fin's top so floor 2 still bears on the fin) and on it the old floor key(s) as bosses, boss_h tall
# (as the old keys), the last `lead` mm stepped in by `lead` a side (a lead-in). Floor 2 has a pocket over each boss: + clr a side, boss_h +
# top_gap deep. The fins are printed and not changed. Print: on the base, bosses up (no support)
GLUE_KEY = dict(base_h=F.FLANGE_KEY['depth'] - 0.05, boss_h=F.FLANGE_KEY['h'], lead=0.4, clr=0.15, top_gap=0.2)


def glue_keys(keys, bosses, info):
    """{key_fin_<n>: solid}: the glue-in keys (GLUE_KEY) for the fin pockets that have bosses, numbered along `keys` (fin_top's order)"""
    G = GLUE_KEY
    out = {}
    for n, ki in enumerate(sorted(bosses)):
        s = prism(keys[ki], Z_UNDER - G['base_h'] - 0.05, Z_UNDER - 0.05)
        for q in bosses[ki]:
            s = s + prism(q, Z_UNDER - 0.06, Z_UNDER + G['boss_h'] - G['lead'])
            s = s + prism(q.buffer(-G['lead'], 8), Z_UNDER + G['boss_h'] - G['lead'] - 0.01, Z_UNDER + G['boss_h'])
        s = s - key_label(n, keys[ki], bosses[ki])
        out[f'key_fin_{n}'] = s
        info.setdefault('glue_keys', {})[f'key_fin_{n}'] = dict(fin_key=ki, bosses=len(bosses[ki]),
                                                                plan=[round(v, 1) for v in keys[ki].bounds])
    return out


KEY_LABEL = dict(size=3.5, depth=0.4, min_len=10.0)


def key_label(n, k, qs):
    """Dec 9: the key's number engraved on its top (the boss's, or the base's free top where the boss is short), reading toward the
    robot's centre: it says which fin pocket the key goes in and which way round (three keys' bosses are off-centre: key_fin_0, 8, 11)"""
    G, L = GLUE_KEY, KEY_LABEL
    c = np.array(k.minimum_rotated_rectangle.exterior.coords)[:3]
    e = [c[1] - c[0], c[2] - c[1]]
    d = max(e, key=np.linalg.norm)
    d = d / np.linalg.norm(d)
    boss = max(qs, key=lambda q: q.area).buffer(-G['lead'] - 0.3, 8)
    span = np.ptp([np.dot(np.array(p), d) for p in boss.exterior.coords]) if not boss.is_empty else 0.0
    if span >= L['min_len']:
        region, z_top = boss, Z_UNDER + G['boss_h']
    else:
        region = k.difference(union_all([q.buffer(0.5, 8) for q in qs])).buffer(-0.3, 8)
        region = max(getattr(region, 'geoms', [region]), key=lambda g: g.area)
        z_top = Z_UNDER - 0.05
    cxy = np.array(region.centroid.coords[0])
    if np.dot(d, -cxy) < 0:                                            # read toward the robot's centre
        d = -d
    t = b.Text(str(n), L['size'], align=(b.Align.CENTER, b.Align.CENTER)).rotate(b.Axis.Z, math.degrees(math.atan2(d[1], d[0])))
    return b.extrude(t, L['depth'] + 0.1).moved(b.Location((float(cxy[0]), float(cxy[1]), z_top - L['depth'])))


# Nov 11 (harness, Fernando: "slots behind the fins ... all cables climb via the fins' shadow"): the three round grommet holes G0 (-105, -150)
# r 11, G1 (100, -128) r 11, G2 (-105, 150) r 9 added 10.5 deg of lidar blind angle (cable_route.py); they are replaced by one stadium slot past
# each side fin's tail on its lidar ray (dims.HARNESS_SLOT_*), inside the fin's shadow: 0 deg added. Right (-y): the four motor leads and the
# lidar's lead (harness_route.py); left (+y): spare. Bare PLA, no grommet; the leads are zip-tied through tie slots beside it (TIE_*).
SIDE_RAY = (math.cos(math.radians(F.SIDE['bearing'])), math.sin(math.radians(F.SIDE['bearing'])))


def slot_centreline(side):
    """the slot's two end centres (robot x, y) on the side fin's ray; side +1 = left (+y), -1 = right"""
    return [(F.LIDAR_X + SIDE_RAY[0] * u, side * SIDE_RAY[1] * u) for u in HARNESS_SLOT_U]


def slot_region(side, grow=0.0):
    return LineString(slot_centreline(side)).buffer(HARNESS_SLOT_R + grow, 32)


SLOTS = {'R': slot_region(-1), 'L': slot_region(1)}
GROMMETS = tuple((round(x, 1), round(y, 1), HARNESS_SLOT_R) for s in (-1, 1)                # circles along each slot (2 mm apart), for
                 for x, y in [tuple(np.array(slot_centreline(s)[0]) + t * (np.array(slot_centreline(s)[1]) - np.array(slot_centreline(s)[0])))
                              for t in np.linspace(0.0, 1.0, 14)])                         # cable_route.py's columns
# bin deck pass-throughs (x, y, r): the face's leads beside each of its legs
# (display HDMI + 5 V on the -y side, the mic array's USB on the +y side), and two spares over the gap between the computer and the battery
DECK_HOLES = ((-128.0, -82.0, 8.0), (-128.0, 82.0, 8.0), (-60.0, 88.0, 6.0), (-60.0, -88.0, 6.0))   # Nov 18: the switch's and the e-stop's gone


# ---- Dec 3 (Fernando): the floor's mounting grid and its few tie pairs -------------------------------------------------------------------
# "10 mm mounting holes on the 2nd floor + trays for components. Few zip ties, more holes than zip ties." The deck's v17 rule
# (chassis_mid.accessory_holes) on the floor: pilots on a 10 mm square grid on the robot's origin, so the floor's holes stand over the deck's;
# tie pairs with each slot in a grid cell (so no slot meets a pilot). The floor is only 5 mm thick, so every grid pilot has a boss under it
# (5 + 4 = 9 mm of thread); a grid point is kept only where the plate round it is plain and its boss fits under the plate.
# Replaces the Nov 11 tables (54 tie pairs from harness.py `ties`, 57 pilots on a 30 mm grid from harness.py `grid`) and every
# device-specific floor pilot: the holders now pick grid pilots.
FLOOR_PITCH = 10.0                     # the deck's ACC_PITCH
FLOOR_GRID_THREAD = Z_TOP - Z_UNDER     # Dec 3, later: the plain 10 mm plate: every grid pilot threads its full depth
FLOOR_GRID_PILOT = m3_pilot(FLOOR_GRID_THREAD)   # Ø2.9 by the Dec 1 rule (10..30 mm of thread). Fernando is testing the M3 coupon (Dec 3):
                                       # change the rule in dims.py and every floor pilot follows (their places stay)
FLOOR_WALL = 2.6                       # plate from a pilot's edge to an edge, seam, socket or tab (the deck's ACC_WALL)
DRIVER_HOLE = dict(d=8.0, wall=2.6, device_clr=2.0)   # v18 (Fernando, Dec 5: "to the top deck, when possible add holes to
                                       # insert a hex driver and unscrew the only top facing fastener of the wheels, the one in the tower that
                                       # is looking up"): an Ø8 hole through floor 2 straight over each tower's short M3 (pod_mid.TOWER_FIX_L,
                                       # counterbored in the tower's top), where the plate round it is plain (wall to edges, seams, laps,
                                       # slots, the notch, fin flanges) and no floor-2 device or holder stands over it (device_clr)
FLOOR_SCREW_KEEP = 7.0                 # a grid pilot's centre this far from another screw's (fin floor screws, seam screws, the riser's)
FLOOR_POST_KEEP = 8.0                  # ... from a bin-deck post's screw (its head is under the floor)
FLOOR_TIE_LATTICE = (50.0, 20.0, 20.0)  # (x pitch, y pitch, odd rows' x offset): a tie pair per lattice point wherever one fits, the cable
                                       # direction alternating (x, y). Dec 3, later (Fernando: "add 50% more zip ties"): 50 x 20 staggered,
                                       # 131 pairs (40 x 40: 83; on the 10 mm grid the nearest steps are +33 % and +58 %). Before: a tie pair per lattice point wherever one fits, the cable direction alternating (x, y) like a
                                       # checkerboard. Dec 3, later (Fernando: "everywhere, including under devices"): 20 mm, 329 pairs; then
                                       # ("reduce number of zip ties in the top deck, way too many"): 40 mm, the deck's spacing, still everywhere
FLOOR_TIE_PITCH = 10.0                 # slot centre to centre across the cable: one grid cell (the deck's ACC_TIE_PITCH)
FLOOR_SLOT_TIES = 2                    # tie pairs beside each harness slot (its two ends): the leads climbing from floor 1 are tied there
FLOOR_SLOT_TIE_REACH = 40.0            # ... within this of the slot's end
FLOOR_TIE_SEP = 3.0                    # tie footprints at least this far apart
FLOOR_TIE_HEAD = 5.0                   # a tie's slots this far from a screw's centre (its head or nut)


def tie_pair(x, y, deg):
    """a zip-tie anchor at (x, y) for a cable running along `deg` (plan): two slots FLOOR_TIE_PITCH apart across it (shapely, plan)"""
    c, s_ = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    out = []
    for k in (-0.5, 0.5):
        cx, cy = x - s_ * k * FLOOR_TIE_PITCH, y + c * k * FLOOR_TIE_PITCH
        r = sbox(-TIE_SLOT_L / 2, -TIE_SLOT_W / 2, TIE_SLOT_L / 2, TIE_SLOT_W / 2)
        out.append(affinity.translate(affinity.rotate(r, deg, origin=(0, 0)), cx, cy))
    return out


def tie_cutters(ties):
    return [g for x, y, deg in ties for g in tie_pair(x, y, deg)]


def tie_footprint(x, y, deg, grow=0.0):
    """the pair and the bridge between its slots (where the tie runs under the plate), + grow"""
    c, s_ = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    r = sbox(-TIE_SLOT_L / 2, -(FLOOR_TIE_PITCH + TIE_SLOT_W) / 2, TIE_SLOT_L / 2, (FLOOR_TIE_PITCH + TIE_SLOT_W) / 2)
    return affinity.translate(affinity.rotate(r, deg, origin=(0, 0)), x, y).buffer(grow, 4)


def _cell_pairs(cx, cy, reach):
    """tie pairs (centre, deg) whose slots sit in grid cells, centres within reach of (cx, cy), nearest first"""
    P = FLOOR_PITCH
    out = []
    for gx in np.arange(math.floor((cx - reach) / P) * P, cx + reach + 1e-6, P):
        for gy in np.arange(math.floor((cy - reach) / P) * P, cy + reach + 1e-6, P):
            for c, deg in (((gx + P / 2, gy), 0.0), ((gx, gy + P / 2), 90.0)):   # cable along x: slots at y +- 5; along y: x +- 5
                d = math.hypot(c[0] - cx, c[1] - cy)
                if d <= reach:
                    out.append((d, (round(float(c[0]), 1), round(float(c[1]), 1)), deg))
    return sorted(out)


def floor_layout(flange, fixed, posts, notch, reserve=()):
    """Dec 3: the floor's tie pairs and grid pilots (plan). fixed: [(x, y)] screws through or into the floor that are not grid pilots (the
    fins' floor screws, the riser's); posts: the bin deck's posts (screws from under the floor); reserve: unused since the ties go under the
    devices too (Dec 3, later). Each tie slot sits in a grid cell, 3 mm of plate from the pilots round it, so a tie costs no pilot.
    Returns (ties [(x, y, deg)], grid [(x, y)], info)"""
    S = seam_layout(flange)
    regs = {nm: quad_region(*q) for nm, q in QUADS.items()}
    tabs = union_all([g for v in S['tabs'].values() for g in v])
    sockets = union_all([g for v in S['sockets'].values() for g in v])
    laps = union_all([g for g in S['lips'].values() if not g.is_empty])
    screws = list(fixed) + [(x, y) for x, y, *_ in S['screws']]
    slots = union_all(list(SLOTS.values()))
    # ties: plain plate (a slot through a half-lap would be blocked by the other layer) and nothing under the tie's bridge: no fin flange (the
    # floor sits on it), not over the lidar (3.8 mm under the plate, spinning)
    plain = union_all([r.buffer(-FLOOR_WALL) for r in regs.values()])
    plain = plain.difference(union_all([tabs.buffer(1.0), sockets.buffer(1.0), laps.buffer(1.0), flange.buffer(1.0), lidar_keepout().buffer(1.0),
                                        slots.buffer(2.0), notch.buffer(2.0)]
                                       + [Point(p).buffer(FLOOR_TIE_HEAD) for p in screws + list(posts)] + [post_pockets().buffer(2.0)]))
    # v18: the driver holes over the towers' short screws, first (the ties and the grid keep off them)
    import chassis_mid as CMx
    rd = DRIVER_HOLE['d'] / 2
    hole_ok = union_all([r.buffer(-(rd + DRIVER_HOLE['wall'])) for r in regs.values()])
    hole_ok = hole_ok.difference(union_all([tabs.buffer(rd + DRIVER_HOLE['wall']), sockets.buffer(rd + DRIVER_HOLE['wall']),
                                            laps.buffer(rd + DRIVER_HOLE['wall']), flange.buffer(rd + 1.0), lidar_keepout(),
                                            slots.buffer(rd + DRIVER_HOLE['wall']), notch.buffer(rd + DRIVER_HOLE['wall'])]
                                           + [g.buffer(rd + DRIVER_HOLE['device_clr']) for g in reserve]
                                           + [Point(p).buffer(rd + 4.0) for p in screws + list(posts)]))
    driver, driver_skip = [], []
    for x, y in CMx.built()[2]['fix']:
        (driver if hole_ok.contains(Point(x, y)) else driver_skip).append((round(float(x), 2), round(float(y), 2)))
    driver_g = union_all([Point(p).buffer(rd) for p in driver] or [Polygon()])
    plain = plain.difference(driver_g.buffer(FLOOR_TIE_HEAD))
    ties, feet, info_t = [], [], []

    def try_add(c, deg, why):
        f = tie_footprint(c[0], c[1], deg)
        if f.within(plain) and all(f.distance(g) >= FLOOR_TIE_SEP for g in feet):
            ties.append((c[0], c[1], deg))
            feet.append(f)
            info_t.append(why)
            return True
        return False
    for side, nm in ((-1, 'R'), (1, 'L')):                                 # beside each harness slot's two ends first
        for k, end in enumerate(slot_centreline(side)[:FLOOR_SLOT_TIES]):
            for _, c, deg in _cell_pairs(end[0], end[1], FLOOR_SLOT_TIE_REACH):
                if try_add(c, deg, f'slot {nm} end {k}'):
                    break
    (Lx, Ly, off), P = FLOOR_TIE_LATTICE, FLOOR_PITCH
    nx, ny = math.ceil(R_FLOOR / Lx) + 1, math.ceil(R_FLOOR / Ly)
    for j in range(-ny, ny + 1):
        for i in range(-nx, nx + 1):
            X, Y = i * Lx + (off if j % 2 else 0.0), j * Ly
            first = 0.0 if (i + j) % 2 == 0 else 90.0
            for dx, dy in ((0, 0), (P, 0), (0, P), (P, P)):                # the lattice point, else a cell over
                done = False
                for deg in (first, 90.0 - first):
                    c = (X + dx + P / 2, Y + dy) if deg == 0.0 else (X + dx, Y + dy + P / 2)
                    if try_add((round(float(c[0]), 1), round(float(c[1]), 1)), deg, f'lattice ({X:g}, {Y:g})'):
                        done = True
                        break
                if done:
                    break
    # grid pilots: the plate plain round the pilot (FLOOR_WALL); not over a fin's flange (a device screw's tip would meet it)
    rp = FLOOR_GRID_PILOT / 2
    ok = union_all([r.buffer(-(rp + FLOOR_WALL)) for r in regs.values()])
    ok = ok.difference(union_all([tabs.buffer(rp + FLOOR_WALL), sockets.buffer(rp + FLOOR_WALL), flange.buffer(rp + 1.0),
                                  slots.buffer(rp + FLOOR_WALL), notch.buffer(rp + FLOOR_WALL), driver_g.buffer(rp + FLOOR_WALL),
                                  post_pockets().buffer(rp + FLOOR_WALL)]   # Dec 7: off the posts' pockets
                                 + [g.buffer(rp + FLOOR_WALL) for g in tie_cutters(ties)]))
    grid, why = [], dict(edge_seam_or_flange=0, near_screw=0, on_fixed=0)
    m = math.ceil(R_FLOOR / P)
    scr, pst = np.array(screws, float).reshape(-1, 2), np.array(list(posts), float).reshape(-1, 2)
    for x in np.arange(-m, m + 1) * P:
        for y in np.arange(-m, m + 1) * P:
            if math.hypot(x, y) > R_FLOOR:
                continue
            if not ok.contains(Point(x, y)):
                why['edge_seam_or_flange'] += 1
                continue
            ds = np.hypot(scr[:, 0] - x, scr[:, 1] - y) if len(scr) else np.array([1e9])
            dp = np.hypot(pst[:, 0] - x, pst[:, 1] - y) if len(pst) else np.array([1e9])
            if ds.min() < 0.05:
                why['on_fixed'] += 1                                       # a fixed screw's own pilot is already this hole
                continue
            if ds.min() < FLOOR_SCREW_KEEP or dp.min() < FLOOR_POST_KEEP:
                why['near_screw'] += 1
                continue
            grid.append((float(x), float(y)))
    return ties, grid, dict(grid_pilots=len(grid), tie_pairs=len(ties), ties_why=info_t, grid_dropped=why,
                            pilot_d=FLOOR_GRID_PILOT, thread_mm=FLOOR_GRID_THREAD, driver_holes=driver, driver_skipped=driver_skip,
                            driver_d=DRIVER_HOLE['d'])


def grid_pick(grid, want, region=None, reach=12.0):
    """the grid pilot nearest `want` (within reach, inside the plan region if given); raises when none"""
    best = None
    for q in grid:
        d = math.hypot(q[0] - want[0], q[1] - want[1])
        if d <= reach and (region is None or region.contains(Point(q))) and (best is None or d < best[0]):
            best = (d, q)
    if best is None:
        raise RuntimeError(f'no floor grid pilot within {reach} mm of {want}')
    return best[1]


# ---- arm ---------------------------------------------------------------------------------------------------------------------------------
def v10_instances():
    return json.loads((REF / 'robot_sim_instances.json').read_text())


def riser_foot_plan():
    """v18 Dec 6: the arm tower's footprint on floor 2 (arm_tower.py; was the riser's foot with its ears and tab)"""
    import arm_tower as AT
    return AT.tower_plan()


# v18, Dec 6 (Fernando: "design a brand new arm riser from scratch ... our current design looks hacky, patched and non ideal"): the riser,
# v10's adapter plate and the D435's cradle are replaced by arm_tower.py's two parts (the tower, still named riser_arm, and the camera's
# bracket, bracket_d435_riser); the SO-101 stands 6.1 mm lower on the tower (arm_pose.MOUNT_DZ). The old arm_kit() is in git (cad/v18
# before this change) and its design history in the README
import arm_tower as AT                                                 # noqa: E402
RISER_PLAN = tuple(AT.tower_plan().bounds)                             # the tower's plan box
RISER_FLOOR_SCREWS = tuple(AT.floor_screws())                          # its six screws into the floor


def arm_parts_at(pose=STOW):
    import arm_pose as SS
    kin = SS.ArmKinematics(SS.ArmConfig())
    q = kin.cfg.poses[pose]
    out = {}
    for n, (prod, T) in enumerate(SS.part_poses(kin, q)):
        out[f'arm_{n:02d}_{prod.replace("SO-101_", "")}'] = (REF_PARTS / f'{prod}.step', T)
    return out, q


# ---- electronics block --------------------------------------------------------------------------------------------------------------
BLOCK = dict(computer=dict(xy=(-70.0, 0.0), yaw=0, z0=Z_TOP))   # on the plate, its front panel toward the arm (Nov 18: under the bin).
                                                                 # Dec 3, later: the servo bus adapter left the riser for floor 2
                                                                 # (v18: it sits on the arm's WaveShare plate, electrical.SERVO_ADAPTER)
# Nov 18 (Fernando: power down): the power stack (box, shelf, posts, the distribution board) and the carrier's envelope are gone; the
# converters, the battery's path, the carrier (pcb/v1) and the rest of the electrics are electrical.py's (both floors)
LABELS = dict(computer=LS.PC['label'])
# Nov 11: the arm's 12 V comes from a converter (Nov 18: electrical.py), not a buck on the riser; the riser keeps the buck's two bosses and
# holes (a spare mount for a module on the arm)


def place(shape, xy, yaw, z0):
    return shape.rotate(b.Axis.Z, yaw).moved(b.Location((xy[0], xy[1], z0)))


def to_robot(local_xy, xy, yaw):
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return (xy[0] + c * local_xy[0] - s * local_xy[1], xy[1] + s * local_xy[0] + c * local_xy[1])


CLIP_TAB_R = 5.0                      # Dec 3: a computer clip's tab: round end round its grid pilot
CLIP_OUT = 4.5                         # the clip's screw this far (at least) outside the device, so its head clears the body
CLIP_REACH = 18.0                      # ... and within this of the clip's outer corner
CLIP_PANEL_ARM = 6.0                   # Dec 3: the clip's wall along a panel (was 14): clear of the ports nearest the corners


def computer_clip(c_local, sx, sy, l, w, at, grid, fin_heads):
    """Dec 3: one corner clip (printed L, 20 tall, 2.5 walls, a 3 mm floor the device sits on) whose tab reaches the nearest floor grid pilot
    outside the device (CLIP_OUT) within CLIP_REACH of its outer corner: the tab is the hull of the clip's corner and a round end at the
    pilot. Returns (solid in the device frame, robot (x, y) of its screw)"""
    clip = box(0.0, 2.5, -CLIP_PANEL_ARM, 2.5, 0, 20.0) + box(-14, 2.5, 0.0, 2.5, 0, 20.0)   # corner: walls outside the device (Dec 3: no floor
                                                                       # under it: the device stands on the plate; the arm along the panel
                                                                       # (x face) short: the M5's power button and DC jack sit 9-11 from it)
    clip = clip.mirror(b.Plane.YZ) if sx < 0 else clip
    clip = clip.mirror(b.Plane.XZ) if sy < 0 else clip
    clip = clip.moved(b.Location((c_local[0], c_local[1], 0)))
    corner = (c_local[0] + sx * 2.5, c_local[1] + sy * 2.5)
    yaw = math.radians(at['yaw'])
    best = None
    for q in grid:
        dx, dy = q[0] - at['xy'][0], q[1] - at['xy'][1]
        u, v = dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)
        if max(abs(u) - l / 2, abs(v) - w / 2) < CLIP_OUT or sx * u < l / 2 - 14.0 or sy * v < w / 2 - 14.0:
            continue
        if any(math.hypot(q[0] - hx, q[1] - hy) < 8.0 for hx, hy in fin_heads):
            continue
        d = math.hypot(u - corner[0], v - corner[1])
        if d <= CLIP_REACH and (best is None or d < best[0]):
            best = (d, (u, v), q)
    if best is None:
        raise RuntimeError(f'computer clip ({sx}, {sy}): no floor grid pilot within {CLIP_REACH} mm of its corner')
    _, (u, v), q = best
    cx0, cx1 = sorted((c_local[0] - sx * 12.0, corner[0]))
    cy0, cy1 = sorted((c_local[1] - sy * 12.0, corner[1]))
    tab = union_all([sbox(cx0, cy0, cx1, cy1), Point(u, v).buffer(CLIP_TAB_R, 32)]).convex_hull.difference(sbox(-l / 2, -w / 2, l / 2, w / 2))
    clip = clip + prism(tab, 0.0, 3.0) - cyl(M3_CLR / 2, 3.2, (u, v, 1.5))
    return clip, q


def electronics(grid, fin_heads=(), flange=None):
    """devices (purchased: envelopes), their plugs, labels; printed holders; screws; floor pilots. Nov 18: + electrical.py's blocks on
    both floors (fin_heads: the fins' floor screws, whose heads the floor-2 cradles clear). Dec 3: every floor-2 holder screws into the
    floor's grid pilots (grid, floor_layout); the pilots returned are the grid pilots the holders use"""
    devs = {d['name']: d for d in LS.devices()}
    # Dec 3: the GMKtec M5 Ultra (devices.computer): its panels' openings, and the plugs + bent leads on the ports in use (harness.py
    # routes on from the leads' ends)
    bought, printed, hw, pilots = {}, {}, [], []
    for name, at in BLOCK.items():
        d = devs[name]
        l, w, h = d['size']
        bought[name] = place(d['body'], at['xy'], at['yaw'], at['z0'])
        for n, (lab, pl) in enumerate(d['plugs']):
            bought[f'plug_{name}_{n}'] = place(pl, at['xy'], at['yaw'], at['z0'])
        bought[f'label_{name}'] = label(LABELS[name], (*at['xy'], at['z0'] + h), size=min(7.0, w / 9), yaw=at['yaw'] + 90)
    # computer: four corner clips, each one M3 x 12 through its tab into a floor grid pilot (Dec 3; a different computer: move the clips to
    # its corners, they find their own pilots)
    d, at = devs['computer'], BLOCK['computer']
    l, w, h = d['size']
    for i, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        clip, sp = computer_clip((sx * l / 2, sy * w / 2), sx, sy, l, w, at, grid, fin_heads)
        printed[f'bracket_computer_{i}'] = place(clip, at['xy'], at['yaw'], Z_TOP)
        pilots.append(sp)
        hw.append(H.pan((*sp, Z_TOP + 3.0), (0, 0, -1), 12.0, 'bolt_clip_computer'))
    # Nov 18: electrical.py's blocks (floor 1 cradles into the deck's accessory pilots; Dec 3: floor 2's into the floor's grid pilots) and
    # the carrier's tray
    import chassis_mid as CM
    import electrical as EL
    ok2 = None
    if flange is not None:                                              # where a floor-2 tray's tab may go: off the computer with its
        comp = affinity.translate(affinity.rotate(sbox(-l / 2 - 18.0, -w / 2 - 18.0, l / 2 + 18.0, w / 2 + 18.0), at['yaw'], origin=(0, 0)),
                                  *at['xy'])                           # clips, the riser and the switch (the grid pilots themselves are
        sw = estop_plan()                                               # already off seams, flanges, slots and the lidar), the IMU's holder
        bad = union_all([comp, sbox(*RISER_PLAN), riser_foot_plan().buffer(EL.TAB_R + 1.0),   # Dec 6: + the foot (its rear tab)
                         sbox(*IMU_TRAY_KEEP).buffer(EL.TAB_R + 1.0),   # Dec 8: the old plate's box, so no other tray moves
                         sw.buffer(EL.TAB_R + 1.0)])                   # and the e-stop's stand
        ok2 = lambda px, py: not bad.contains(Point(px, py))   # noqa: E731
    b3, p3, v3, h3, pl3 = EL.build(CM.built()[2]['accessory_pts'], fin_heads, ok2, grid)
    bought.update(b3)
    printed.update(p3)
    hw += h3
    pilots += pl3
    riser_cuts = []                                                    # Dec 3, later: nothing through the riser's walls from here
    b2, p2, h2, pl2, v2 = imu(grid, fin_heads)
    bought.update(b2)
    printed.update(p2)
    hw += h2
    pilots += pl2
    v2.update(v3)
    p2, b2, v4, h2, pl2 = estop_stand(grid)
    printed.update(p2)
    bought.update(b2)
    v2.update(v4)
    hw += h2
    pilots += pl2
    gs = {(round(x, 2), round(y, 2)) for x, y in grid}
    off = [p for p in pilots if (round(p[0], 2), round(p[1], 2)) not in gs]
    if off:
        raise RuntimeError(f'floor-2 holder screws off the grid: {off}')
    return bought, printed, hw, pilots, v2, riser_cuts


def rsq(c, h, r):
    """a rounded square (plan): centre c, half side h, corner radius r"""
    return sbox(c[0] - h, c[1] - h, c[0] + h, c[1] + h).buffer(-r, join_style=2).buffer(r, 16)


def rrect(c, hx, hy, r):
    """a rounded rectangle (plan): centre c, half sizes, corner radius r"""
    return sbox(c[0] - hx, c[1] - hy, c[0] + hx, c[1] + hy).buffer(-r, join_style=2).buffer(r, 16)


def estop_plan():
    """the e-stop stand's base outline (plan)"""
    S = ESTOP
    return rrect(S['at'], *S['base'], S['base_r'])


def estop_stand(grid):
    """(printed, bought, vendor, hw, floor pilots): Dec 4: the e-stop (ESTOP) pointing up out of housing_estop: a 4 mm panel with IDEC's
    cutout and notch, two 5 mm side walls down to a 3 mm base frame (open at +-x: the terminals' screwdriver and the lead), four M3 x 10
    through the base into floor grid pilots beside the panel (driven from above). Rounded corners everywhere"""
    S = ESTOP
    cx, cy = S['at']
    top, zb = S['top'], Z_TOP + S['base_t']
    h = prism(rrect((cx, cy), *S['plate'], S['plate_r']), top - S['t'], top)
    w0, w1 = S['wall']
    for sy in (1, -1):
        wall = sbox(cx - S['plate'][0], cy + sy * w0 - 0.01 * sy, cx + S['plate'][0], cy + sy * w1).buffer(-2.0, join_style=2).buffer(2.0, 16)
        h = h + prism(wall, zb - 0.01, top - S['t'] + 0.01)
    base = estop_plan().difference(rrect((cx, cy), *S['opening'], 4.0))
    h = h + prism(base, Z_TOP, zb)
    h = h - cyl(S['hole_r'], S['t'] + 0.2, (cx, cy, top - S['t'] / 2))
    nw, nl = S['notch']
    h = h - box(cx - nw / 2, cx + nw / 2, cy, cy - S['hole_r'] + nl, top - S['t'] - 0.1, top + 0.1)   # anti-rotation notch (+y)
    hw, pilots = [], []
    keep = rrect((cx, cy), S['plate'][0] + 3.5, S['plate'][1] + 3.5, S['plate_r'])   # a driver reaches past the panel
    region = estop_plan().buffer(-4.0).difference(keep).difference(rrect((cx, cy), S['opening'][0] + 4.0, S['opening'][1] + 4.0, 4.0))
    left = list(grid)
    for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        q = grid_pick(left, (cx + sx * S['screw_at'][0], cy + sy * S['screw_at'][1]), region, reach=10.0)
        left.remove(q)
        pilots.append(q)
    for px, py in pilots:
        h = h - cyl(M3_CLR / 2, S['base_t'] + 0.2, (px, py, Z_TOP + S['base_t'] / 2))
        hw.append(H.pan((px, py, zb), (0, 0, -1), S['screw_l'], 'bolt_estop_housing'))
    vendor = {'estop': (REF / 'electronics' / 'estop_hw1b_v4f11r.step', W_T(cx, cy, top))}
    return {'housing_estop': h}, {}, vendor, hw, pilots


ESTOP_PORT = (ESTOP['at'][0], ESTOP['at'][1] - 41.4 / 4, ESTOP['top'] - 4.0 - 49.4 - 2.0)   # the ESTOP lead's start: under the NC block
ESTOP_PORT_DIR = (0.0, 0.0, -1.0)                                                         # down, then out of the stand's open side


# round 13 (Fernando): the IMU (BNO085 breakout, the Roomba project's model, IMU BNO085.SLDPRT exported to reference/imu_bno085.step) near
# the robot's centre, 32 mm in front of it and 40 to the right (clear of the servo bus board behind the riser), 100 mm from the Teensy carrier
# (I2C lead not drawn). Board x along robot x,
# component side up. A printed holder: 3 mm base on the floor (2 x M3 x 12 into floor bosses, clear of the board), two Ø6 standoffs 6 mm tall
# under the board's two Ø3.3 holes (M3 x 10 down into their pilots). A 1 x 8 Dupont housing on its header row, lead up (envelope, VERIFY)
IMU_STEP = W.ROOT / 'reference' / 'imu_bno085.step'
IMU_DX = 38.0                                                          # Dec 3, later: 38 mm forward (the computer's straight front plugs' leads
                                                                       # pass where it stood; the riser's back half and the servo board are gone)
IMU_AT = (39.78 + IMU_DX, -50.04)                                      # robot (x, y) of the board frame's origin: the board spans x 62.2..77.8, y -52.8..-27.3
IMU_HOLES = ((-3.1, -20.1), (-3.1, 0.1))                               # board frame (X, Z) of its two Ø3.3 holes
IMU_PINS = (-14.2, (-18.8, -1.3))                                      # its header row: X, Z range
IMU_STANDOFF, IMU_BASE_T = 6.0, 3.0
# (Dec 3: IMU_BASE was a plate x 44..95, y -56..-26.5; Dec 8 it is the hull below, imu_plan())
IMU_BASE_SCREWS = ((70.0, -40.0), (80.0, -40.0))                       # Dec 3: wanted places; each takes the nearest floor grid pilot on the base,
                                                                       # 4 mm in from its edges and clear of the board (+3.5)
# Dec 8 (Fernando: "make a smaller IMU mount"): the base was a 51 x 29.5 plate with its two screws outside the board (x 50 and 90). Now it is
# the hull of the two standoffs (r IMU_RIM) and two screw tabs (r IMU_RIM) on the grid pilots between them, (70, -40) and (80, -40), under
# the board: 20 x 30 (about a third of the plate). Order: holder screwed down first, then the board on its standoffs (the heads are under it,
# 3.5 mm below its underside). The board itself does not move (its frame, IMU_AT, is the TF's)
IMU_RIM = 5.0
IMU_TRAY_KEEP = (44.0, -56.0, 95.0, -26.5)                             # the Dec 3 plate (x0, y0, x1, y1): the other floor-2 trays' tabs still keep
                                                                       # off it, so the smaller holder moves none of them


def imu_holes_xy():
    return [(IMU_AT[0] + hx, IMU_AT[1] - hz) for hx, hz in IMU_HOLES]


def imu_plan():
    """Dec 8: the holder's base in plan: the hull of its standoffs and screw tabs"""
    return union_all([Point(p).buffer(IMU_RIM, 32) for p in imu_holes_xy() + list(IMU_BASE_SCREWS)]).convex_hull


IMU_BASE = tuple(np.array(imu_plan().bounds)[[0, 2, 1, 3]])             # x0, x1, y0, y1 of the hull (the floor's keep-outs use it)


def imu(grid, fin_heads=()):
    z_board = Z_TOP + IMU_BASE_T + IMU_STANDOFF                        # the board's underside
    T = np.eye(4)
    T[:3, :3] = [[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]]               # board X -> x, Y (its normal) -> z, Z -> -y
    T[:3, 3] = (IMU_AT[0], IMU_AT[1], z_board + 1.0)
    vendor = {'imu_bno085': (IMU_STEP, T)}
    x0, x1, y0, y1 = IMU_BASE
    hold = prism(imu_plan(), Z_TOP, Z_TOP + IMU_BASE_T)                 # Dec 8: the hull (imu_plan), was the 51 x 29.5 plate
    try:
        hold, _ = L_round(hold, 1.0)
    except Exception:                                                   # a refused round keeps the plain hull (its plan corners are round)
        pass
    for fx, fy in fin_heads:                                            # Dec 3, later: a fin's floor screw head under the base
        if x0 - 4.0 < fx < x1 + 4.0 and y0 - 4.0 < fy < y1 + 4.0:
            hold = hold - cyl(4.0, IMU_BASE_T + 0.2, (fx, fy, Z_TOP + IMU_BASE_T / 2))
    hw, pilots = [], []
    for x, y in imu_holes_xy():
        hold = hold + cyl(3.0, IMU_STANDOFF - 0.01, (x, y, Z_TOP + IMU_BASE_T + IMU_STANDOFF / 2 - 0.01))   # its top 0.02 under the board
        hold = hold - cyl(M3_PILOT / 2, 8.8, (x, y, z_board - 4.4 + 0.05))
        hw.append(H.pan((x, y, z_board + 2.0), (0, 0, -1), 10.0, 'bolt_imu'))
    region = imu_plan().buffer(-(IMU_RIM - 0.5))                        # Dec 8: the screw tabs' centres (under the board, off the standoffs)
    left, picks = list(grid), []
    for want in IMU_BASE_SCREWS:
        q = grid_pick(left, want, region, reach=1.0)
        left.remove(q)
        picks.append(q)
    for x, y in picks:
        hold = hold - cyl(M3_CLR / 2, IMU_BASE_T + 0.2, (x, y, Z_TOP + IMU_BASE_T / 2))
        hw.append(H.pan((x, y, Z_TOP + IMU_BASE_T), (0, 0, -1), 12.0, 'bolt_imu_base'))
        pilots.append((x, y))
    px, (pz0, pz1) = IMU_PINS
    xp, ya, yb = IMU_AT[0] + px, IMU_AT[1] - pz1, IMU_AT[1] - pz0
    plug = box(xp - 1.3, xp + 1.3, ya - 1.5, yb + 1.5, z_board + 2.0, z_board + 10.5) + box(xp - 1.3, xp + 1.3, ya - 1.5, yb + 1.5, z_board + 10.5, z_board + 20.5)
    return {'plug_imu': plug}, {'bracket_imu': hold}, hw, pilots, vendor


def L_round(s, r):
    """round the edges of a printed block except those on its bed face (its lowest z)"""
    import pod_lean as PL
    z0 = s.bounding_box().min.Z
    return PL.round_edges_each(s, [e for e in s.edges() if not all(abs(e.position_at(t).Z - z0) < 1e-3 for t in (0, 0.5, 1))], r)


# ---- bin deck, bin, audio ------------------------------------------------------------------------------------------------------------------
def deck():
    printed, bought, vendor, hw, floor_pilots = {}, {}, {}, [], []
    reg = sbox(LID_X[0], -LID_Y, LID_X[1], LID_Y).intersection(Point(0, 0).buffer(R_FLOOR - 3.0, 360))
    lid = prism(reg, *LID_Z)
    for i, (x, y) in enumerate(POSTS):                                     # posts: M3 x 16 up from under the floor; M3 x 12 down through the deck
        p = box(x - POST_W / 2, x + POST_W / 2, y - POST_W / 2, y + POST_W / 2, Z_TOP, LID_Z[0])
        p = p + prism(post_key_plan(x, y), Z_TOP - POST_KEY['h'], Z_TOP + 0.01)   # Dec 7: the locating key into floor 2's pocket
        p = p - cyl(M3_PILOT / 2, LID_Z[0] - Z_TOP + POST_KEY['h'] + 0.4, (x, y, (Z_TOP - POST_KEY['h'] + LID_Z[0]) / 2))   # Nov 13: one pilot
                                                                           # through the post (both screws)
        printed[f'post_deck_{i}'] = p
        hw.append(H.pan((x, y, Z_UNDER), (0, 0, 1), 16.0, 'bolt_post_floor'))   # head under the floor (Dec 3: no boss; 6 mm in the post)
        hw.append(H.pan((x, y, LID_Z[1]), (0, 0, -1), 12.0, 'bolt_post_deck'))
        lid = lid - cyl(M3_CLR / 2, 6.4, (x, y, sum(LID_Z) / 2))
        floor_pilots.append((x, y))
    # the v10 bin raised onto the deck: its four M3 x 10 into the deck (6 thick) -- from the v10 table
    vendor['bin'] = (REF_PARTS / 'bin.step', W_T(0, 0, DZ_BIN))
    for r in v10_instances():
        if r['group'].startswith('mounts') and r['product'] == 'M3_x_10_PAN':
            M = np.array(r['matrix'], float)
            if M[0, 3] < 0:
                o = M[:3, 3] + np.array([0, 0, DZ_BIN])
                hw.append(H.pan(tuple(o), (0, 0, -1), 10.0, 'bolt_bin'))
                lid = lid - cyl(M3_PILOT / 2, 6.2, (o[0], o[1], sum(LID_Z) / 2))
    # Nov 18 (Fernando): the e-stop pod is gone from the deck (Dec 4: the e-stop is on floor 2, estop_stand(); the power rocker on floor 1)
    for x, y, r in DECK_HOLES:                                             # Nov 11: cable pass-throughs (harness)
        lid = lid - cyl(r, LID_Z[1] - LID_Z[0] + 0.4, (x, y, sum(LID_Z) / 2))
    printed['deck_bin'] = lid
    return printed, bought, vendor, hw, floor_pilots


def W_T(x, y, z):
    T = np.eye(4)
    T[:3, 3] = (x, y, z)
    return T


# ---- face (behind the bin) -------------------------------------------------------------------------------------------------------------
FACE_X = (-160.0, -148.0)                                              # the panel (12 deep), facing forward over the bin (its back wall x -130)
FACE_Z0 = 322.0                                                        # panel bottom: over the bin's top (315.5)
FRAME_RAIL = 7.0                                                       # side rails (y) beside the panel


def face():
    """the v10 5 in panel (12 x 121 x 77; its frame: x depth, y width, z height from a corner) upright on a printed frame that stands on
    the deck behind the bin: two legs and the panel's surround in one part (prints on its back), the panel drops in from the top, a crown
    cap screws on and carries the USB mic array and the speaker (v10 models). screen_study.py: the 5 in panel does not fit in front of
    the arm (the SO-101's own shoulder stands over x 205..217 at z 241)"""
    x0, x1 = FACE_X
    hw, pilots = [], []
    vendor = dict(display=(REF_PARTS / '5_in_display_800x480.step', W_T(x0, -60.5, FACE_Z0)))
    yi, yo = 60.7, 60.7 + FRAME_RAIL
    zt = FACE_Z0 + 77.0
    xb = x0 - 3.0                                                          # back plate behind the panel
    fr = box(xb, x1 + 1.0, -yo, yo, FACE_Z0 - 4.0, zt) - box(x0, x1 + 1.1, -yi, yi, FACE_Z0, zt + 0.1)   # back + rails + bottom
    fr = fr - box(x1 - 0.1, x1 + 1.1, -yi + 3.0, yi - 3.0, FACE_Z0 + 3.0, zt + 0.1)                      # bezel: a 3 mm lip round the glass
    fr = fr - box(x0 - 0.1, x1 - 2.0, -30.0, 30.0, FACE_Z0 - 4.1, FACE_Z0 + 0.1)                         # the panel's leads out at the bottom
    for s_ in (1, -1):                                                     # legs down to the deck, a foot each with 2 x M3 x 10
        leg = box(xb, xb + 14.0, s_ * yi if s_ > 0 else -yo, yo if s_ > 0 else -yi, LID_Z[1], FACE_Z0 - 4.0)
        foot = box(xb, xb + 31.0, min(s_ * yi, s_ * yo), max(s_ * yi, s_ * yo), LID_Z[1], LID_Z[1] + 4.0)   # forward of the leg (the bin
        fr = fr + leg + foot                                                                                  # wall is at x -130)
        for x in (xb + 18.0, xb + 26.0):
            y = s_ * (yi + yo) / 2
            fr = fr - cyl(M3_CLR / 2, 4.2, (x, y, LID_Z[1] + 2.0))
            hw.append(H.pan((x, y, LID_Z[1] + 4.0), (0, 0, -1), 10.0, 'bolt_face_deck'))
            pilots.append((x, y))
    # crown (round 12: fixings for the mics and the speaker): the mic board on four Ø7 x 3 standoffs, M3 x 10 through its Ø3.2 corner
    # holes (v10 model); the speaker in a cup (2 mm walls) under a grille cover held by two M3 x 10 into Ø8 bosses beside the cup. The
    # crown's two screws into the frame's rails move to x -158 (off the mic's standoffs); the crown grows back to x -204 for the speaker
    xc0, ys = -204.0, 71.0
    crown = box(xc0, x1 + 1.0, -yo, ys, zt, zt + 4.0)
    for y in (-(yi + yo) / 2, (yi + yo) / 2):
        fr = fr - cyl(M3_PILOT / 2, 8.2, (CROWN_SCREW_X, y, zt - 4.0))
        crown = crown - cyl(M3_CLR / 2, 4.2, (CROWN_SCREW_X, y, zt + 2.0))
        hw.append(H.pan((CROWN_SCREW_X, y, zt + 4.0), (0, 0, -1), 10.0, 'bolt_face_crown'))
    mic = step(REF_PARTS / 'USB_mic_array.step')
    mb = mic.bounding_box()
    mx, my, mz = xb - 18.0 - mb.min.X, -64.0 - mb.min.Y, zt + 4.0 + MIC_STANDOFF - mb.min.Z           # front standoffs 1 mm in from the crown's edge
    vendor['mic_array'] = (REF_PARTS / 'USB_mic_array.step', W_T(mx, my, mz))
    for hx, hy in MIC_HOLES:                                               # the model's hole axes (its own frame)
        x, y = mb.min.X + hx + mx, mb.min.Y + hy + my
        crown = crown + cyl(3.5, MIC_STANDOFF + 0.5, (x, y, zt + 3.5 + (MIC_STANDOFF + 0.5) / 2)) - cyl(M3_PILOT / 2, 4.0 + MIC_STANDOFF + 0.2, (x, y, zt + (4.0 + MIC_STANDOFF) / 2))
        hw.append(H.pan((x, y, zt + 4.0 + MIC_STANDOFF + 1.6), (0, 0, -1), 8.0, 'bolt_mic'))   # round 13: 10 -> 8 (its tip ran 1.4 into the frame)
    (sx0, sx1), (sy0, sy1) = SPEAKER_X, SPEAKER_Y
    vendor['speaker'] = (REF_PARTS / 'micro_speaker_4_ohm_3_W.step', W_T(sx0, sy0, zt + 4.0))
    top = zt + 4.0 + 12.0
    crown = crown + (box(sx0 - 2.0, sx1 + 2.0, sy0 - 2.0, sy1 + 2.0, zt + 3.5, top) - box(sx0 - 0.2, sx1 + 0.2, sy0 - 0.2, sy1 + 0.2, zt + 4.0, top + 0.1))
    cover = box(sx0 - 10.0, sx1 + 10.0, sy0 - 2.0, sy1 + 2.0, top, top + 2.0)
    for i in range(5):                                                     # grille slots
        cover = cover - box(sx0 + 3.0, sx1 - 3.0, sy0 + 4.0 + 7.0 * i, sy0 + 7.0 + 7.0 * i, top - 0.1, top + 2.1)
    for x in (sx0 - 5.5, sx1 + 5.5):                                       # 0.5 into the cup's wall (tangent broke the solid in SolidWorks)
        y = (sy0 + sy1) / 2
        crown = crown + cyl(4.0, 12.5, (x, y, zt + 3.5 + 6.25)) - cyl(M3_PILOT / 2, 8.2, (x, y, top - 4.0))
        cover = cover - cyl(M3_CLR / 2, 2.2, (x, y, top + 1.0))
        hw.append(H.pan((x, y, top + 2.0), (0, 0, -1), 10.0, 'bolt_speaker_cover'))
    return dict(housing_face=fr, housing_face_crown=crown, housing_speaker_cover=cover), vendor, hw, pilots


CROWN_SCREW_X = -158.0
MIC_STANDOFF = 3.0
MIC_HOLES = ((2.4, 3.0), (29.4, 3.0), (2.4, 83.0), (29.4, 83.0))       # from the model's min corner (its Ø3.2 holes)
SPEAKER_X, SPEAKER_Y = (-192.0, -164.0), (26.0, 66.0)                 # the 28 x 40 x 12 speaker, behind the frame


# ---- build -------------------------------------------------------------------------------------------------------------------------------
def floor_plan(flange, notch, grid, ties, used, path):
    """Dec 3: the floor's plan for review: quadrants, fin flanges, lidar, slots, notch, tie pairs, grid pilots (filled: a holder screws into
    it) and the holders' plans"""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    def draw(ax, g, **kw):
        for p in getattr(g, 'geoms', [g]):
            if p.is_empty:
                continue
            ax.fill(*p.exterior.xy, **kw)
            for r in p.interiors:
                ax.fill(*r.xy, color='white')
    fig, ax = plt.subplots(figsize=(11, 11))
    for (sx, sy) in QUADS.values():
        draw(ax, quad_region(sx, sy), color='#f2f2f2', ec='#888', lw=0.8)
    draw(ax, flange, color='#9a9a9a', alpha=0.6)
    draw(ax, lidar_keepout(), color='#e8c07a', alpha=0.6)
    for g in SLOTS.values():
        draw(ax, g, color='#5a7bd8', alpha=0.7)
    draw(ax, notch, color='#5a7bd8', alpha=0.4)
    for g in holder_plans():
        ax.plot(*g.exterior.xy, color='#d06a1a', lw=1.0, ls='--')
    for g in tie_cutters(ties):
        draw(ax, g, color='#2a9d55')
    us = {(round(x, 2), round(y, 2)) for x, y in used}
    gx = [x for x, y in grid if (round(x, 2), round(y, 2)) not in us]
    gy = [y for x, y in grid if (round(x, 2), round(y, 2)) not in us]
    ax.scatter(gx, gy, s=9, facecolors='none', edgecolors='#333', lw=0.6)
    ax.scatter([x for x, _ in us], [y for _, y in us], s=16, color='#c0392b')
    ax.set_aspect('equal')
    ax.set_xlim(-225, 225)
    ax.set_ylim(-225, 225)
    ax.set_title(f'floor 2 (v17, Dec 3): {len(grid)} M3 pilots Ø{FLOOR_GRID_PILOT} on the 10 mm grid (red: a holder screws in), {len(ties)} tie pairs '
                 f'(green)\nfront = +x (right); dashed: devices and holders; grey: fin flanges; blue: harness slots and the D435 notch', fontsize=9)
    fig.savefig(path, dpi=130, bbox_inches='tight')
    plt.close(fig)


def holder_marks():
    """Dec 3: [(plan, label)] of the floor-2 devices and their holders: no tie pair goes under them (Dec 3, later: unused), and their
    outlines and names are engraved in the floor's top (Fernando: "so we don't get lost in a sea of holes")"""
    import electrical as EL
    out = [(riser_foot_plan(), 'ARM'), (imu_plan(), 'IMU')]             # Dec 8: the smaller holder's outline
    out.append((estop_plan(), 'STOP'))
    devs = {d['name']: d for d in LS.devices()}
    l, w, _ = devs['computer']['size']
    at = BLOCK['computer']
    out.append((affinity.translate(affinity.rotate(sbox(-l / 2, -w / 2, l / 2, w / 2), at['yaw'], origin=(0, 0)), *at['xy']), 'PC'))
    x0, y0 = EL.CARRIER_AT
    out.append((sbox(x0 - 2.0, y0 - EL.CARRIER_SIZE[1] - 2.0, x0 + EL.CARRIER_SIZE[0] + 2.0, y0 + 2.0), 'PCB'))
    out += EL.holder_marks(2)
    return out


def holder_plans():
    """Dec 3: plan regions of the floor-2 devices and their holders (no tie pair goes under them)"""
    return [g for g, _ in holder_marks()]


def build():
    flange, fin_pts, long_pts = fin_flanges()
    kit, kit_vendor, kit_hw, mount = AT.build()                           # v18 Dec 6: the arm tower and the camera's bracket
    dk_printed, dk_bought, dk_vendor, dk_hw, dk_pilots = deck()
    sc_printed, sc_vendor, sc_hw, sc_pilots = face()
    # v13 (Nov 5, proposal): the D435 on the riser's front (d435_riser.py): its cradle in a pocket in the riser, a notch in the floor's edge
    import d435_riser as D
    notch = D.floor_notch()
    riser_pilots = [tuple(np.asarray(h['p'])[:2]) for h in kit_hw if h['d'][2] < -0.9 and h['p'][2] - h['L'] < Z_TOP - 0.5
                    ]                                                  # Dec 3: every
                                                                       # downward screw whose tip reaches the floor
    # Dec 3: the floor's grid and ties first; every floor-2 holder then picks grid pilots
    ties, grid, layout = floor_layout(flange, fin_pts + long_pts + riser_pilots, dk_pilots, notch, holder_plans())
    el_bought, el_printed, el_hw, el_pilots, el_vendor, riser_cuts = electronics(grid, fin_pts + long_pts, flange)
    for c in riser_cuts:                                                  # round 13: the servo bracket's screws through the riser's back wall
        kit['riser_arm'] = kit['riser_arm'] - c
    floor, fl_hw, fl_info = build_floor(fin_pts + long_pts, grid + dk_pilots + riser_pilots, flange, fin_pts, notch, ties,
                                        driver=layout['driver_holes'])   # v18: + the driver holes over the towers' screws
    fin_glue = {k: floor.pop(k) for k in list(floor) if k.startswith('key_fin')}   # Dec 9: the glue-in keys are not floor quadrants
    import electrical as EL
    k_ = SEAM + 1.5                                                        # Dec 4: no groove on a seam (SolidWorks sliver faces)
    ox, oy = FLOOR_O
    marks = EL.mark_cutter(holder_marks(), Z_TOP, keep_off=union_all([sbox(ox - k_, -500, ox + k_, 500), sbox(-500, oy - k_, 500, oy + k_)]))   # Dec 3: every
                                                                       # holder's outline and name in the top
    for k in floor:
        near = [c for c in marks if W.near(floor[k], c, 0.0)]
        if near:
            floor[k] = floor[k].cut(*near)
    for k in floor:                                                       # Dec 3, later: the notch's R3 rim corners left zero-volume
        ss = floor[k].solids()                                           # slivers (polygonal rim vs the plate's): keep the real solids
        if len(ss) > 1:
            keep = [s for s in ss if s.volume > 1.0]
            floor[k] = keep[0] if len(keep) == 1 else b.Compound(keep)
    pc = [g for g, lab in holder_marks() if lab == 'PC'][0].buffer(H.PAN_HEAD[3.0][0] / 2 + 0.5)   # Dec 4 (SolidWorks interference: the computer
    for h in fl_hw:                                                       # stood on two fin screws' pan heads, 78 mm3 each): under the
        if h['name'] == 'bolt_floor_fin' and pc.contains(Point(*h['p'][:2])):   # computer they are flat heads, flush in a countersink
            h['kind'] = 'flat'
            x, y = h['p'][:2]
            r0, r1 = H.FLAT_HEAD[3.0] / 2 + 0.25, M3_CLR / 2             # countersinks +0.5 on the diameter (printed-hole rule), 90 deg
            sink = b.Solid.make_cone(r0, r1, r0 - r1, b.Plane(origin=(x, y, Z_TOP), z_dir=(0, 0, -1)))
            sink = sink + cyl(r0, 0.5, (x, y, Z_TOP + 0.24))
            for k in floor:
                if W.near(floor[k], sink, 0.0):
                    floor[k] = floor[k] - sink
    layout['used_by_holders'] = len({(round(x, 2), round(y, 2)) for x, y in el_pilots})
    fl_info['layout'] = layout
    VAL.mkdir(parents=True, exist_ok=True)
    (VAL / 'floor_grid.json').write_text(json.dumps(dict(layout, grid=grid, ties=ties, holder_pilots=sorted(set(map(tuple, el_pilots)))), indent=1),
                                         encoding='utf-8')
    floor_plan(flange, notch, grid, ties, el_pilots, VAL / 'floor_plan.png')
    for x, y in sc_pilots:                                                # the face frame's feet: pilots in the deck (6 thick)
        dk_printed['deck_bin'] = dk_printed['deck_bin'] - cyl(M3_PILOT / 2, 6.2, (x, y, sum(LID_Z) / 2))
    # the floor pilots under the deck posts take M3 x 16 from below: a through Ø3.4 there instead of a pilot (the post is the nut)
    for k in floor:
        for x, y in dk_pilots:
            floor[k] = floor[k] - cyl(M3_CLR / 2, Z_TOP - Z_UNDER + 1.0, (x, y, (Z_TOP + Z_UNDER) / 2))
    pk = prism(post_pockets(), Z_TOP - POST_KEY['depth'], Z_TOP + 1.0)      # Dec 7: the posts' locating pockets
    for k in floor:
        floor[k] = floor[k] - pk
    arm, q = arm_parts_at()
    printed = dict(floor, **fin_glue, **kit, **el_printed, **dk_printed, **sc_printed, bracket_d435_riser=mount['cradle'])
    bought = dict(el_bought, **dk_bought, d435=mount['camera'], plug_d435=mount['plug'])
    vendor = dict(kit_vendor, **dk_vendor, **sc_vendor, **el_vendor, **arm)
    hw = fl_hw + kit_hw + el_hw + dk_hw + sc_hw + mount['hw']
    printed, through = H.make_through(printed, hw)                        # Nov 13 (Fernando): every screw's hole through its part
    printed, relief = H.relieve(printed, hw)                              # Dec 4: no M3 threads more than 10 mm (a Ø3.2 relief before it)
    return printed, bought, vendor, hw, dict(through=through, thread_relief=relief, floor=fl_info, arm_pose=[round(float(v), 3) for v in q], fin_screws=len(fin_pts),
                                             d435=dict(pose=dict(centre=list(D.POSE[0]), tilt_down_deg=D.POSE[1], roll_deg=D.POSE[2]),
                                                       notch_bounds=[round(v, 1) for v in notch.bounds],
                                                       cradle_edges_rounded=mount['rounded']))


INTENDED_FITS = {frozenset(('housing_switch', 'switch_main')),        # Nov 18: snap fits (overlap by design), reported apart
                 frozenset(('housing_switch', 'led_power'))}          # Dec 11: the 5 mm LED pressed into its Ø4.9 hole
BOXED_IN_CHECK = ('carrier_pcb',)                                    # Nov 18: its detailed model (hundreds of faces) stalls the pairwise
                                                                       # overlap check (> 50 min): checked as their bounding boxes


def load_vendor(vendor, boxed=()):
    out = {}
    for k, (path, T) in vendor.items():
        s = b.import_step(str(path))
        if k in boxed:                     # Nov 19: each solid's box (the carrier now carries the Teensy, CAN modules and ELRS antenna)
            boxes = []
            for x in s.solids():
                bb = x.bounding_box()
                boxes.append(b.Solid.make_box(max(bb.size.X, 0.01), max(bb.size.Y, 0.01), max(bb.size.Z, 0.01),
                                              b.Plane(origin=(bb.min.X, bb.min.Y, bb.min.Z))))
            s = b.Compound(boxes)
        out[k] = s.moved(mat_loc(T))
    return out


def engagement(hw, solids):
    out = {}
    for n, r in enumerate(hw):
        if r['kind'] not in ('pan', 'flat'):
            continue
        p, d = np.asarray(r['p'], float), np.asarray(r['d'], float)
        rp = {3.0: (1.52, 1.68), 2.5: (1.05, 1.32), 4.0: (1.7, 2.15)}[r['size']]   # Dec 3: M3 inner 1.42 -> 1.52, outside v17's largest pilot
                                                                       # (Ø3.0): at 1.42 a Ø2.9 pilot read 11 % short (6.1 mm as 5.4)
        pl = b.Plane(origin=tuple(p), z_dir=tuple(d))
        tube = b.Solid.make_cylinder(rp[1], r['L'], pl) - b.Solid.make_cylinder(rp[0], r['L'] + 0.1, b.Plane(origin=tuple(p - 0.05 * d), z_dir=tuple(d)))
        v = sum(W.overlap(tube, s) for s in solids.values() if W.near(tube, s, 0.0))
        out[f"{r['name']}#{n}"] = round(v / (math.pi * (rp[1] ** 2 - rp[0] ** 2)), 1)
    return out


# ---- checks ----------------------------------------------------------------------------------------------------------------------------------
def check(printed, bought, vendor, hw, info):
    """every part one valid solid on the bed; overlaps between every pair of upper parts, and against the chassis, the fins and the pods'
    static parts (moving parts swept); fasteners: each screw's shank must end inside a printed part (thread) or a nut"""
    import pod_lean as L
    rep = dict(info=info)
    import print_beds as PB                                            # Nov 16: the shared bed check (best rotation, 2 mm margin)
    rep['printed'] = {k: dict(solids=len(s.solids()), valid=bool(s.is_valid), volume_cm3=round(s.volume / 1000, 1),
                              bbox=[round(v, 1) for v in tuple(s.bounding_box().size)],
                              up=(PB.bed(k) or ('+z (NO PRINT_BED ENTRY)',))[0],
                              bed=PB.bed_fit(s, (PB.bed(k) or ('+z',))[0])) for k, s in printed.items()}
    rep['bed_fit_failures'] = PB.bed_failures(rep['printed'])
    for line in rep['bed_fit_failures']:
        print('BED FIT FAIL', line, flush=True)
    vend = load_vendor(vendor, BOXED_IN_CHECK)
    allp = dict(printed, **bought, **vend)
    # pairwise overlaps (bounding boxes first)
    keys = list(allp)
    ov = {}
    for i, a in enumerate(keys):
        for c in keys[i + 1:]:
            if a.startswith('arm_') and c.startswith('arm_'):
                continue                                                   # the arm's own parts touch at their joints
            if W.near(allp[a], allp[c], 0.0):
                try:
                    v = W.overlap(allp[a], allp[c])
                except Exception:                                          # noqa: BLE001
                    v = -1
                if v > 0.05 or v < 0:
                    ov[f'{a} / {c}'] = round(v, 2)
    boxed = {k: v for k, v in ov.items() if any(p in BOXED_IN_CHECK for p in k.split(' / '))}
    fits = {k: v for k, v in ov.items() if frozenset(k.split(' / ')) in INTENDED_FITS}
    rep['overlaps_mm3'] = {k: v for k, v in ov.items() if k not in boxed and k not in fits}
    rep['intended_fits_mm3'] = dict(fits, note="the rocker's snap fingers, modelled undeflected, ramp out through the panel's Ø20.2 hole "
                                    '(their preload on the panel)')
    rep['overlaps_with_boxed_models_mm3'] = dict(boxed, note='against the bounding boxes of BOXED_IN_CHECK: not clashes by themselves. Nov 18 '
                                                 'with the real models: the D435 lead clears the board; no part under the board reaches a '
                                                 'standoff; the Teensy\'s pins sit in their sockets (the fit)')
    # against the base (deck, fins, pedestal, bumper, battery: world.py), the lidar and the pods' parts that stand on the deck
    import world as WD
    lower = WD.base_items()
    st, _ = WD.pods(0.0, split=True)
    lower.update({k: v for k, v in st.items() if k.split('/')[-1].startswith(('rx_tower', 'plunger', 'spring', 'bolt_tower', 'nut_tower'))})
    ov2 = {}
    for a, sa in allp.items():
        for c, sc in lower.items():
            if W.near(sa, sc, 0.0):
                v = W.overlap(sa, sc)
                if v > 0.05:
                    ov2[f'{a} / {c}'] = round(v, 2)
    rep['overlaps_with_base_mm3'] = ov2
    rep['lidar_top_to_floor_mm'] = round(Z_UNDER - (F.LIDAR_BASE_Z + F.LIDAR['h']), 2)
    # fasteners: thread engagement = shank length that has plastic between the pilot (r 1.4) and the clearance (r 1.7) radius: a tube
    # r 1.42..1.68 along the shank picks up material only where the hole is a pilot (or blind / solid), never in a Ø3.4 clearance hole
    vend = {k: v for k, v in vend.items() if k not in BOXED_IN_CHECK}   # boxes have no holes: kept out of the fastener checks
    rep['thread_engagement_mm'] = engagement(hw, dict(printed, **lower, **vend))
    nutted = ('bolt_servo_bracket', 'bolt_buck_12v_arm', 'bolt_d435_camera')   # round 13: into hex nuts inside the riser; v13: the camera's
                                                                       # own M3 (Dec 6: the cradle's side screws thread into its ears now)
    rep['screws_short_of_6mm'] = {k: v for k, v in rep['thread_engagement_mm'].items() if v < 5.9 and not k.startswith(nutted)}
    # round 13: hole audit (hardware.audit): half holes, and thread-forming pilots across a printed part's layers
    import print_beds as PB
    pr = set(printed)

    def up_of(n):
        bd = PB.bed(n) if n in pr or n in lower and not n.startswith('env') else None
        return H.up_axis(bd[0]) if bd and bd[0] else None
    au = H.audit(hw, dict(printed, **lower, **{k: v for k, v in vend.items() if not k.startswith('arm_') or 'Base_SO101' in k or 'WaveShare' in k}), up_of)
    rep['hole_audit'] = dict(screws=sum(1 for r in hw if r['kind'] in ('pan', 'flat')), partial_holes=au['partial'], threads_across_layers=au['across_layers'],
                             heads_in_parts=au['head'], no_hole=au['no_hole'], pilot_rule=au['pilot_rule'], thread_over_max=au['thread_over_max'],
                             note='thread_over_max: an M3 thread over 10 mm (Dec 4 rule, was 20). partial: a hole that is not a full circle in a part (straddles a seam or runs off an edge); across layers: a '
                                  'thread-forming pilot whose axis is > 45 deg off the printed part\'s print-up axis')
    rep['holes_through (Nov 13)'] = dict(drilled=len(info['through']['drilled']), left_blind_mm_of_plastic=info['through']['left'],
                                         blind_now={k: v['solid'] for k, v in H.blind_holes(hw, dict(printed, **lower), up_of).items()},
                                         note='blind_now includes the chassis parts these screws end in (the fins\' flanges): chassis.py owns those holes')
    rep['fastener_count'] = {}
    for r in hw:
        nm = H.part_name(r)
        rep['fastener_count'][nm] = rep['fastener_count'].get(nm, 0) + 1
    import d435_riser as D                                                # v13: the riser D435
    rep['d435_riser'] = D.check_mount(printed, bought, vend, lower, info, hw)
    rep['arm_module'] = arm_module_check(printed, vend, hw)
    rep['dovetails'] = floor_dovetail_check(printed)
    return rep


def arm_module_check(printed, vend, hw):
    """Dec 6 (Fernando: the arm, riser and D435 assembled on the bench, clamped to a table, then put on the robot): every screw of the module
    threads into the module itself, except the riser's floor screws; each of those has a clear straight driver path up past the adapter and
    the SO-101's base (a Ø6 shaft from the head's top to z 400, the arm at stow)"""
    mod = {k: s for k, s in printed.items() if k in ('riser_arm', 'bracket_d435_riser')}
    names = ('bolt_so101_base', 'bolt_d435_seat', 'bolt_d435_camera')
    eng = engagement([r for r in hw if r['name'].startswith(names)], dict(mod, **{k: v for k, v in vend.items() if k.startswith('arm_')}))
    floor = [r for r in hw if r['name'].startswith('bolt_riser_floor')]
    above = dict(mod, **{k: v for k, v in vend.items() if k.startswith('arm_')})
    paths = {}
    for n, r in enumerate(floor):
        p = np.asarray(r['p'], float)
        z0 = p[2] + H.PAN_HEAD[3.0][1] + 0.5
        shaft = cyl(3.0, 400.0 - z0, (p[0], p[1], (z0 + 400.0) / 2))
        hit = {k: round(W.overlap(shaft, s), 1) for k, s in above.items() if W.near(shaft, s, 0.0)}
        paths[f"{r['name']}#{n} ({p[0]:.1f}, {p[1]:.1f})"] = {k: v for k, v in hit.items() if v > 0.05} or 'clear'
    walls = edge_walls(mod, [r for r in hw if r['name'].startswith(names + ('bolt_riser_floor',))])
    thin = {k: v for k, v in walls.items() if v['wall'] < EDGE_WALL_MIN}
    return dict(thread_mm=eng, short=[k for k, v in eng.items() if v < 5.9 and not k.startswith('bolt_d435_camera')],
                floor_screws=len(floor), driver_paths=paths, edge_wall_mm=walls, thin_walls=thin,
                note='thread: the module\'s own screws in the module\'s parts (the camera\'s two M3 thread into the camera: not counted); '
                     'driver_paths: a Ø6 shaft straight up from each floor screw\'s head (clear = reachable with the module assembled); '
                     f'edge_wall: per screw and part, the least plastic between its hole and the part\'s outside, in sections square to the '
                     f'screw every {EDGE_STEP:g} mm along it (thin: under {EDGE_WALL_MIN:g})')


EDGE_WALL_MIN, EDGE_STEP = 3.0, 1.5


def edge_walls(parts, screws):
    """Dec 6, later (Fernando: "arm riser has screws with very little margin on the edges, barely holding onto part"): for each screw and each
    part its shank passes through, the least wall between the hole and the part's outside: the part turned so the screw's axis is z through
    the origin, sectioned every EDGE_STEP mm along the shank; the hole round the axis is filled, then the distance from the axis to what
    remains of the section's edge, less the hole's radius. {screw#n / part: {'wall', 'at'}}"""
    import base as B
    from shapely.geometry import Polygon as Poly
    out = {}
    for n, r in enumerate(screws):
        p, d = np.asarray(r['p'], float), np.asarray(r['d'], float)
        L = float(r['L'])
        shank = b.Solid.make_cylinder(2.5, L, b.Plane(origin=tuple(p), z_dir=tuple(d)))   # (over the hole: a Ø3 shank in it touches nothing)
        loc = b.Plane(origin=tuple(p), z_dir=tuple(d)).location.inverse()
        for k, s in parts.items():
            if not W.near(shank, s, 0.0) or W.overlap(shank, s) < 0.5:
                continue
            sl = s.moved(loc)
            best = None
            for t in np.arange(0.3, L, EDGE_STEP):
                sec = B.proj(sl & b.Solid.make_cylinder(30.0, 0.1, b.Plane(origin=(0, 0, t - 0.05))), True)
                if sec is None:
                    continue
                o = Point(0, 0)
                gs = getattr(sec, 'geoms', [sec])
                if not any(Poly(h).buffer(0.1).contains(o) for g in gs for h in g.interiors) and sec.distance(o) < 2.0:
                    w_ = sec.distance(o) - 1.7                                  # no hole round the axis but plastic by it: it breaks out
                    if best is None or w_ < best[0]:
                        best = (w_, t)
                for g in gs:
                    holes = [h for h in g.interiors if Poly(h).buffer(0.1).contains(o)]
                    if not holes:
                        continue
                    filled = Poly(g.exterior, [h for h in g.interiors if h not in holes])
                    rh = o.distance(holes[0])
                    edge = filled.exterior.distance(o)
                    inner = min([o.distance(h) for h in filled.interiors] or [1e9])
                    w_ = min(edge, inner) - rh
                    if best is None or w_ < best[0]:
                        best = (w_, t)
            if best is not None:
                out[f"{r['name']}#{n} ({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}) / {k}"] = dict(wall=round(best[0], 2), at=round(float(best[1]), 1))
    return out


def floor_dovetail_check(printed):
    """Dec 6 (Fernando: "check integrity of all dovetails"): for every floor-2 lap, how much of its tab (in the lower quadrant, under the lap
    line) and of the cover over it (the upper quadrant, over the lap line) is missing against the plain tab less its two screw holes, mm2 at
    mid-height of each layer"""
    import base as B
    S = seam_layout()
    out, bad = [], []
    quads = {k: printed.get(f'floor2_{k}') for k in QUADS}
    for low, tabs in S['tabs'].items():
        for t in tabs:
            up = next((u for u, socks in S['sockets'].items() if any(sk.contains(t.representative_point()) for sk in socks)), None)
            holes = union_all([Point(x, y).buffer(M3_CLR / 2 + 0.05) for x, y, u_, l_, *_ in S['screws'] if l_ == low and t.buffer(0.5).contains(Point(x, y))]
                              or [Polygon()])
            want = t.difference(holes)
            want_c = want.intersection(quad_region(*QUADS[up])) if up else want   # the cover: less the tab's root (in the lower quadrant)
            sec_lo = B.proj(quads[low], True, (Z_UNDER + LAP_Z) / 2 - 0.05, (Z_UNDER + LAP_Z) / 2 + 0.05) if quads[low] is not None else None
            sec_up = B.proj(quads[up], True, (LAP_Z + Z_TOP) / 2 - 0.05, (LAP_Z + Z_TOP) / 2 + 0.05) if up and quads[up] is not None else None
            miss_t = round(want.difference(sec_lo).area, 1) if sec_lo is not None else None
            miss_c = round(want_c.difference(sec_up).area, 1) if sec_up is not None else None
            c = t.centroid
            row = dict(lower=low, upper=up, at=[round(c.x, 1), round(c.y, 1)], tab_missing_mm2=miss_t, cover_missing_mm2=miss_c)
            out.append(row)
            if (miss_t or 0) > 1.0 or (miss_c or 0) > 1.0:
                bad.append(row)
    return dict(laps=out, damaged=bad, note='missing: plain tab area less its screw holes that is not plastic in the tab (lower quadrant, '
                                            'mid tab layer) or in the cover (upper quadrant, mid cover layer); > 1 mm2 is listed as damaged')


# ---- export / render ----------------------------------------------------------------------------------------------------------------------
def export(printed, bought, vendor, hw):
    """printed parts only, each alone and as one assembly STEP (no bought parts, vendor models or fasteners: Fernando's STEP rule)"""
    (OUT / 'parts').mkdir(parents=True, exist_ok=True)
    for f in (OUT / 'parts').glob('*.step'):
        unlink_retry(f)
    for k, s in printed.items():
        write_part(s, colour(k), OUT / 'parts' / f'{k}.step', k)
    write_step({k: (s, colour(k)) for k, s in printed.items()}, OUT / 'upper_assembly.step', 'upper')


def render(printed, bought, vendor, hw):
    import pod_lean as L
    vend = load_vendor(vendor)
    items = dict(printed, **bought, **vend)
    for n, r in enumerate(hw):
        items[f'bolt_{n}'] = H.solid(r)
    cf = lambda k: H.MAGENTA if k.startswith('bolt_') else (COL['servo'] if 'STS3215' in k else (COL['arm'] if k.startswith('arm_') else colour(k)))   # noqa: E731
    L.iso(items, VAL / 'iso_upper_front.png', 35, 25, 'upper robot from the rear right: the main switch on the rear rim (left), screen, bin deck, arm kit + SO-101 (stow)', cf, tol=0.6)
    L.iso(items, VAL / 'iso_upper_rear.png', 215, 25, 'upper robot from the front left: arm kit + SO-101 (stow), bin deck, screen', cf, tol=0.6)
    under = {k: v for k, v in items.items() if not k.startswith(('arm_', 'deck', 'bin', 'housing_audio', 'mic', 'speaker', 'estop', 'switch', 'label_estop'))}
    L.iso(under, VAL / 'iso_block.png', 215, 35, 'the electronics block with the bin deck, the bin and the arm hidden', cf, tol=0.6)


def main(stage):
    VAL.mkdir(parents=True, exist_ok=True)
    OUT.mkdir(parents=True, exist_ok=True)
    printed, bought, vendor, hw, info = build()
    for k, s in printed.items():
        print(k, len(s.solids()), s.is_valid, round(s.volume / 1000, 1), flush=True)
    print(len(hw), 'fasteners', json.dumps(info), flush=True)
    if stage in ('check', 'all'):
        rep = check(printed, bought, vendor, hw, info)
        (VAL / 'checks.json').write_text(json.dumps(rep, indent=1), encoding='utf-8')
        print(json.dumps({k: v for k, v in rep.items() if k not in ('printed', 'last_6mm_of_each_screw_in_plastic_mm')}, indent=1), flush=True)
    if stage in ('export', 'all'):
        export(printed, bought, vendor, hw)
    if stage in ('render', 'all'):
        render(printed, bought, vendor, hw)


if __name__ == '__main__':
    main(sys.argv[1] if sys.argv[1:] else 'build')
