"""v15 electrics, Nov 18 2026 (Fernando: "power stuff down there"; PROPOSAL, nothing bought or wired): where every electrical block sits on
both floors, its printed cradle and its screws. Library: upper.py's electronics() takes floor 2's items and both floors' cradles from here;
harness.py takes the ports. Envelopes, not detail CAD; sizes ASSUMED unless a model is named.

Floor 1 (the deck's top, z 100; nothing over z 148, the lidar's band): the deck is not modified (Fernando), so every cradle screws into the
deck's own accessory M3 pilots (chassis_mid.accessory_holes, g['accessory_pts']). The deck's free area (pods in every pose, towers, straps,
fins, openings: validation/electrical/deck_free.png) holds exactly two converter-sized blocks, one in each side lens outside the side fins,
and a few small blocks in the wedges by the spine:
  * 12 V 8 A (the arm) in the left lens, 5 V 5 A (face, hub) in the right lens;
  * the battery's path: the deck's lead hole (-128, -24) -> anti-spark switch (the main button's) -> inline 30 A fuse (on the lead) ->
    INA226 module (its shunt swapped for 2 mOhm: 41 A full scale) -> XT30 distribution block -> four drives, the two converters, the 19 V
    converter's feed (up) and the signal lead (CAN, the INA226's I2C; up). Nov 19: no pack sense lead, the INA226 reads the pack voltage.
Floor 2 (z 181.5): the 19 V 10 A converter (74 x 74: fits nowhere on the deck) by the computer; the computer under the bin; the carrier
(pcb/v1, KiCad STEP) beside the arm riser, plugs up; the INA3221 where the rails arrive; the USB hub. The ELRS receiver is on the carrier
(Nov 18, Fernando: plugged into J5 on headers, in the KiCad STEP with its antenna; no block, cradle or lead of its own).
"""
import math
import sys
from pathlib import Path

import numpy as np
import build123d as b

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hardware as H                                                   # noqa: E402
import pod as P                                                        # noqa: E402
import wheel_motor as W                                                # noqa: E402
from dims import M3_PILOT, M3_CLR                                      # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
REF_E = ROOT / 'reference' / 'electronics'
import fins as _F                                                      # noqa: E402
Z_DECK, Z_FLOOR2 = 100.0, _F.FLOOR2_TOP                                # Dec 3: the floor's top from fins.py (186.5: the 10 mm plate)
PLATE, WALL, LIP = 2.5, 2.0, 7.0                                       # cradle floor, wall, wall height over the plate
PLATE_EARS = 7.5                                                       # Nov 18 (check): a converter's cradle floor: its ear screws (M3 x 10
                                                                       # through the 3 mm ear) get 7 mm of thread, the tip 0.5 over the deck
PLATE_DECK = 5.0                                                       # any other floor-1 cradle: room for its hold-down heads' counterbores
CB_HEAD = (7.0, 3.0)                                                   # floor-1 hold-down counterbore (Ø, depth): the head under the device
TAB, TAB_R = 3.0, 5.0                                                  # floor-2 hold-down tabs outside the walls: thickness, end radius
TAB_OUT = (4.0, 14.0)                                                  # Dec 3: a floor-2 tab's screw (a floor grid pilot) this far outside the
                                                                       # tray's outline: its head clear of the wall, the tab short
GAP = 0.5                                                              # device to cradle wall


def plate_of(blk):
    if blk is BLOCKS.get('usb_hub'):                                   # Dec 3: tied straight onto the floor (TIED)
        return 0.0
    return PLATE_EARS if blk[5] else (PLATE_DECK if blk[0] == 1 else PLATE)


def plate(name):
    """a block's cradle floor thickness (its underside sits this far over the deck / floor)"""
    return plate_of(BLOCKS[name])

# ---- the blocks: (floor, centre x, y, angle of its long axis (deg), body L x W x H, ears (length, width) at both L ends or None, what) ------
# Dec 3 (Fernando): no 5 V converter ("it will live inline with the harness of whatever it powers"); the 12 V and 19 V are the units he
# bought, both 74 x 74 x 32 die-cast with the mounting holes in their base flange (no ears outside it). The deck's height map (+2 / 3 mm
# to everything) leaves a 74-76 mm square in each side lens, not a walled cradle (79): each sits on a FLAT plate (FLANGE_PLATE), screwed
# through its own flange holes into the plate, the plate screwed to the deck's grid pilots under it. The 19 V comes down from floor 2 into
# the right lens, where the 5 V was. Hole positions in the flanges are read off the listings' drawings: ASSUMED, VERIFY on the parts.
FLANGE_PLATE = dict(edge=1.0, flange_t=3.0, screw_l=10.0)              # plate this much past the body each side; the flange's thickness
                                                                       # (ASSUMED); M3 x 10 through it: 7 mm of thread in the 7.5 plate
BLOCKS = {
    # floor 1
    # v18 (Fernando, Dec 5: the pack up on the deck's top for access, the converters "to the bottom surface of the lower deck, where the
    # battery used to be"): floor 0 = hung under the deck, upside down (built as on the deck's top, then mirrored through the deck's mid-plane,
    # FLIP_Z). Both fit there once the pack is gone (74 sq, 4 mm off every pod part, every pose): 12 V at x -57, 19 V at x +57 (5.2 mm off the pods' swept parts in plan; at 60: 3.1), leads out
    # toward -x (the 12 V's to v17's lead hole (-128, -24), the 19 V's into the gap between the two, up a new hole (0, 22)). Was (v17): 12 V in the left lens (17, 181) at -5, 19 V in the right (15, -182) at 185
    # Dec 11 (Fernando, measured): the 12 V is 75 x 75 (x 32, the listing's 1.26 in) with TWO Ø5.4 holes 65 apart, at the middle of the
    # flange's two sides that run along the fins; its leads leave the end the fins run to. "The 19 V matches closer to the current 12 V
    # model": the two models swapped (the 19 V now the old 12 V's: corner holes, fins along the lead face). An M3 pan head (6.5) barely
    # covers a Ø5.4 hole: an M3 washer (7 x 0.5) under each head (`washer`)
    'conv_12v': (0, -57.0, 0.0, -90.0, (75.0, 75.0, 32.0),   # v18: -90: its lead face (-W) toward -x
                 dict(holes=((32.5, 0.0), (-32.5, 0.0)), hole_d=5.4, washer=(7.0, 3.2, 0.5),
                      plate_edge=0.5, lead_l=17.5),   # the plate stays the 76 square engraved under the printed deck, the leads' ends
                                                      # where they were (the deck's under_zone reads both: the frozen deck must not change)
                 '12 V 10 A buck, 16-58 V in (YIPIN HEXHA "10A 120W ... DC 16-58V to 12V"; 75 x 75 x 32 and two Ø5.4 holes 65 apart at the '
                 'middle of the flange\'s two sides along the fins MEASURED by Fernando Dec 11; leads (4: in +/-, out +/-) from the end the fins '
                 'run to, through a grommet block)'),
    'conv_19v': (0, 57.0, 0.0, -90.0, (74.0, 74.0, 32.0),   # v18: -90: its leads toward -x too, into the gap between the two (toward +x
                                                            # they would come up under the lidar's pedestal); up through chassis_mid.LEAD_HOLE_19
                 dict(holes=((32.0, 32.0), (-32.0, 32.0), (32.0, -32.0), (-32.0, -32.0)), hole_d=4.5),
                 '19 V 10 A buck-boost, 9-36 V in (YCWHRCXKUZ "9-36V to 19V 10A"; Dec 11: drawn as the old 12 V model, which Fernando says it '
                 'matches more closely: 74 x 74 x 32, four corner holes 5 in from the edges ASSUMED, VERIFY; 4 leads from one side)'),
    # Dec 4 (Fernando: no anti-spark switch, "that switch does power", the rocker on the bottom floor close to the INA, still easily
    # reached; "pay attention on how the actual power wiring ... will be"): the pack's pair comes up the deck's lead hole (-128, -24), its +
    # through the rocker (ROCKER: a stand in the rear-right pocket between the spine and the RR pod, the rocker facing the robot's back), the
    # 30 A inline fuse (on the lead), the INA226 board (this current sensor, on the anti-spark's old place) and on to the XT30 block; the -
    # runs with it. The board was on the spine's other side (y +40), away from the chain
    'current_sensor': (1, -84.0, -30.0, 0.0,   # Dec 4: was (-84, -38) at 135: over RR's motor plug
                       (38.0, 31.5, 13.0), None,
                       'INA226 current sensor board (Fernando\'s components/current sensor/CurrentSensor.STEP, copied to reference/electronics/'
                       'current_sensor.step): 38 x 31.5 x 2.5 board, a 6-pin header (pins up, ASSUMED), Ø4 current pads (the 12 AWG soldered or '
                       'ring-lugged from above); in the pack\'s + line after the rocker and the fuse (pcb/v1: J21, 0x41, robot total current and '
                       'the pack voltage); terminals VERIFY'),
    # Dec 11 (Fernando: "Remove the XT30 Block ... I will be using WAGO connectors or other ways of connecting, no need to CAD it"): the
    # printed distribution block at (0, -62, 45 deg; 70 x 30 x 16, 7 XT30 out, XT60 in, the CAN junction), its cradle and its two deck
    # screws are gone. The deck keeps the two pilots it had under the cradle (printed, frozen): spare grid holes now
    # floor 2 (Dec 3: the 19 V went down to the deck's right lens)
    'ina3221': (2, -105.0, -88.0, 0.0, (32.0, 25.0, 8.0), None,   # Dec 3, later: y -100 -> -88 (the switch's stand behind it)
                 'INA3221 module, 3 channels (components/ina3221), shunts swapped per pcb/v1 README'),
    'usb_hub': (2, -40.0, 120.0, 0.0, (90.0, 28.0, 14.0), None, 'powered USB 2 hub, 4 ports (ASSUMED 90 x 28 x 14)'),
    # Dec 4 (Fernando: "look online for ... the lidar usb adapter"): Slamtec's A2 kit adapter (A2 kit manual, LM310 v1.0: CP2102, the A2's
    # own XH2.54-5P plug straight into its socket) is now a small black enclosure: micro-USB and the aux DC jack at one end, the lidar's XH
    # lead into the other (kit photo); 52 x 28 x 13 read off the photo against the micro-USB plug: ESTIMATED, VERIFY on Fernando's unit.
    # On floor 2 at the top of the right slot, where the lidar's own ~300 mm lead (measured by a user, VERIFY) reaches
    'lidar_adapter': (2, -5.0, -150.0, 45.0, (52.0, 28.0, 13.0), None,
                      'Slamtec RPLIDAR A2 USB adapter (CP2102) in its enclosure, 52 x 28 x 13 ESTIMATED from the kit photo (VERIFY); the A2\'s XH 5P '
                      'lead in at +L, micro-USB (to the computer) and the unused aux DC jack at -L. Dec 4: x -36 -> -5 (its cradle sat over the right slot top, in C19_OUT and SIG_DOWN)'),
}
# v18 (Fernando, Dec 5: "Remove the servo adapter part. We will mount it directly to the robot onto the waveshare mounting plate"): the
# Waveshare Bus Servo Adapter (A) is no block on floor 2 and has no bracket: it screws flat onto the SO-101 kit's own WaveShare mounting
# plate (reference/parts/SO-101_WaveShare_Mounting_Plate_SO101.step, upright on the back of the arm's base: x 107..116.6 since Dec 11 (was 109..), y -25.7..25.3,
# z 250.9..292.9 in the arm model at any pose: the base does not turn), on its rear face, components toward -x (the computer). Board 42 x 33
# (holes Ø2.5 at 37 x 28, Waveshare wiki), 13 deep over its jack (est); its long side along y: the USB-C at -y, the DC5521 at +y (VERIFY
# which edge is which on the board). Four M2 x 6 into the plate's holes (the kit's; not drawn). Dec 3 - Dec 5: a cradle on floor 2 at (85, 85)
SERVO_ADAPTER = dict(board=(42.0, 33.0, 13.0), plate_face_x=107.0, yc=-0.2, zc=271.9)   # Dec 11: 107 (was 109): the plate's holed part
                                                                       # 2 mm thicker on the board's face (waveshare_plate.py, Fernando)


def servo_adapter_body():
    """v18: the board's envelope on the arm's WaveShare plate (robot frame)"""
    K = SERVO_ADAPTER
    L, Wd, Hh = K['board']
    return P.box(K['plate_face_x'] - Hh, K['plate_face_x'], K['yc'] - L / 2, K['yc'] + L / 2, K['zc'] - Wd / 2, K['zc'] + Wd / 2)


def servo_adapter_ports():
    """v18: {'sa_usb', 'sa_dc'}: (p, d) at the board's two ends, mid-depth of its envelope, pointing out along y"""
    K = SERVO_ADAPTER
    L, Wd, Hh = K['board']
    xm = K['plate_face_x'] - Hh / 2
    return dict(sa_usb=(np.array([xm, K['yc'] - L / 2, K['zc']]), np.array([0.0, -1.0, 0.0])),
                sa_dc=(np.array([xm, K['yc'] + L / 2, K['zc']]), np.array([0.0, 1.0, 0.0])))


TIED = {'usb_hub'}                                                     # Dec 3 (Fernando): zip-tied to floor 2's tie pairs, no holder; its mark
                                                                       # (holder_marks) is its own outline
CARRIER_AT = (45.0, -80.0)                                             # robot (x, y) of the board's top-left corner (board x = robot x,
                                                                       # board y down = robot -y); pcb/v1 placement study. Nov 18: x 30 -> 26
                                                                       # (the wider board: its top-left corner screw 7.9 off the side fin's
                                                                       # flange, was 5.1 at x 30; the 7 mm split 4 back / 3 forward). Dec 4:
                                                                       # (30, -66): J11 and its plug clear the D435's lead (y -58.5..-63), the
                                                                       # Teensy's up-angle plug clears the bin deck's post (x 3..17)
                                                                       # Dec 6, later (Fernando: OK to move the Teensy to the side): (45, -80):
                                                                       # the D435's lead now runs back outside the arm tower at y -72.5
CARRIER_STANDOFF = 3.4                                                 # Dec 3: 6 -> 3.4: on the 10 mm floor (5 higher) the board rose into the
                                                                       # D435's lead (y -63..-58.5, z 195.4..199.9); now 192.9..194.5, 0.9 under
                                                                       # it; the M3 x 8 board screws still thread 6.4 (standoff + tray)
CARRIER_SIZE = (102.0, 62.0)                                           # Nov 18 (Fernando): 102 x 62 (was 95) for the corner holes
CARRIER_HOLES = ((3.5, 3.5), (98.5, 3.5), (3.5, 58.5), (98.5, 58.5))   # board (x, y) of its M3 holes: the corners, 3.5 in (pcb/v1/tools/
                                                                       # gen_pcb.py HOLES, Nov 18; were inside the board)
CARRIER_SCREW_L = 18.0                                                 # one M3 per corner through the board, its standoff and the tray into
                                                                       # a floor pilot: 1.6 + 6 + 3 clamped, 7.4 into the floor (5 + boss 4)
TEENSY_PAD1 = (3.6, 30.0)                                              # board (x, y) of U1's pad 1 (rot 90: pads along +x, row 25-48 at y - 15.24)
SOCKET_H = 8.5                                                         # 0.1 in female header height
TEENSY_HEADER = 3.61                                                   # the Teensy model's male header plastic under its board (pcb/v1, Nov 19)


def deck_z(floor):
    return Z_DECK if floor in (0, 1) else Z_FLOOR2                     # v18: floor 0 is built on the deck's top, then flipped (flip_*)


FLIP_Z = 90.0                                                          # v18: the deck's mid-plane (z 80..100): floor 0's mirror plane
UNDER_CB_DEPTH, UNDER_SCREW_L = 4.5, 20.0                              # v18, floor 0: the plate's screws go UP into the deck, whose grid pilots
                                                                       # are Ø3.2 for their bottom 10 mm and Ø2.9 for the top 10 (chassis_mid.
                                                                       # grid_pilot): an M3 x 20, its head 4.5 deep in the 7.5 plate, threads the
                                                                       # top 7 mm (tip 3 mm under the deck's top)


def under(name):
    return BLOCKS[name][0] == 0


def flip_shape(s):
    """v18: a floor-0 part: mirrored through FLIP_Z (what stood on the deck's top hangs under its underside)"""
    return s.mirror(b.Plane.XY.offset(FLIP_Z))


def flip_pt(p, d=None):
    p = np.array(p, float)
    p[2] = 2 * FLIP_Z - p[2]
    if d is None:
        return p
    d = np.array(d, float)
    d[2] = -d[2]
    return p, d


def flip_hw(rec):
    p, d = flip_pt(rec['p'], rec['d'])
    return dict(rec, p=tuple(float(v) for v in p), d=tuple(float(v) for v in d))


def frame(blk):
    """(centre x, y, angle, z0 of the device's underside)"""
    fl, x, y, ang = blk[:4]
    return x, y, ang, deck_z(fl) + plate_of(blk)


def placed(shape, x, y, ang, z):
    return shape.rotate(b.Axis.Z, ang).moved(b.Location((x, y, z)))


def flanged(blk):
    """Dec 3: a block mounted by holes in its own base flange (dict in the ears field), on a flat plate"""
    return isinstance(blk[5], dict)


def body(name):
    """the device envelope: a box (L along local x) + its ears (with Ø4.5 holes) at both L ends, placed; a flanged block (Dec 3) its box
    with the flange's holes through its lowest FLANGE_PLATE['flange_t']"""
    fl, x, y, ang, (L, Wd, Hh), ears, _ = BLOCKS[name]
    s = P.box(-L / 2, L / 2, -Wd / 2, Wd / 2, 0, Hh)
    if flanged(BLOCKS[name]):
        for u, v in ears['holes']:
            s = s - W.cyl(ears['hole_d'] / 2, FLANGE_PLATE['flange_t'] + 0.2, (u, v, FLANGE_PLATE['flange_t'] / 2))
    elif ears:
        el, ew = ears
        for sx in (-1, 1):
            e = P.box(sx * L / 2 if sx > 0 else -L / 2 - el, L / 2 + el if sx > 0 else -L / 2, -ew / 2, ew / 2, 0, 3.0)
            e = e - W.cyl(2.25, 3.4, (sx * (L / 2 + el / 2), 0, 1.5))
            s = s + e
    s = placed(s, *frame(BLOCKS[name]))
    return flip_shape(s) if under(name) else s


# ---- Dec 3, later (Fernando: "add more mechanical details, ribs etc, including the wires coming out", from the listings' pictures,
# components/12V and 19v): both are the same die-cast family: a base flange (the mounting holes), a core block, fins along the local x (L)
# with screw bosses among them, and a black grommet block at the bottom of the -W side face (parallel to the fins) with four 16 AWG leads
# (red, black, black, yellow). Fin count, boss places, grommet size and which pair is in / out are read off the pictures: ASSUMED, VERIFY.
CONV_DETAIL = {
    # Dec 11: the 12 V from Fernando's photo: fins along y (they run to the lead face), the core 58 wide in x so the flange is bare round the
    # two holes at x +-32.5 (their edge 29.8 from the centre); 10 fins, three bosses down the middle (ASSUMED from the photo)
    'conv_12v': dict(core=(58.0, 73.0), corner_clear=0.0, fins=10, fins_along='y', bosses=((0.0, -22.0), (0.0, 0.0), (0.0, 22.0))),
    # Dec 11: the 19 V drawn as the old 12 V model (swapped, Fernando)
    'conv_19v': dict(core=(66.0, 66.0), corner_clear=5.5, fins=11, bosses=((-20.0, -15.0), (0.0, -15.0), (20.0, -15.0), (-20.0, 15.0), (0.0, 15.0), (20.0, 15.0))),
}
CONV = dict(base_t=3.0, core_h=11.0, fin_t=1.8, fin_chamfer=0.6, boss_d=6.0, corner_r=4.0,
            grommet=(24.0, 6.0, 9.0), wire_d=3.2, wire_pitch=5.0, lead_l=18.0,   # leads drawn 18 mm (Dec 3, later: 25 reached the side fins)
              # grommet: along L, out of the face, tall (from the flange's top)
            wires=('red', 'black', 'black', 'yellow'), pairs=dict(**{'in': (0, 1), 'out': (2, 3)}))


def conv_body_local(name):
    """the converter's aluminium (flange, core, fins, bosses) in its block frame (z 0 its underside)"""
    from shapely.geometry import Polygon as SPoly, box as sb
    import base as B
    fl, x, y, ang, (L, Wd, Hh), ears, _ = BLOCKS[name]
    D, C = CONV_DETAIL[name], CONV
    cl, cw = D['core']
    fp = sb(-L / 2, -Wd / 2, L / 2, Wd / 2).buffer(-C['corner_r'], join_style=2).buffer(C['corner_r'], 16)
    s = B.prism(fp, 0.0, C['base_t'])
    core = P.box(-cl / 2, cl / 2, -cw / 2, cw / 2, C['base_t'] - 0.01, C['core_h'])
    n, t = D['fins'], C['fin_t']
    along_y = D.get('fins_along', 'x') == 'y'                          # Dec 11: the 12 V's fins run along y (to its lead face)
    span, length = (cl, cw) if along_y else (cw, cl)                   # fins spaced across `span`, each `length` long
    pitch = (span - t) / (n - 1)
    ch = C['fin_chamfer']
    prof = []
    for i in range(n):
        yc = -span / 2 + t / 2 + i * pitch
        prof.append(SPoly([(yc - t / 2, C['core_h'] - 0.1), (yc + t / 2, C['core_h'] - 0.1), (yc + t / 2, Hh - ch), (yc + t / 2 - ch, Hh),
                           (yc - t / 2 + ch, Hh), (yc - t / 2, Hh - ch)]))
    fins = None
    for g in prof:                                                     # each fin: its profile across the fins, extruded along them
        pts = list(g.exterior.coords)[:-1]
        if along_y:                                                    # XZ plane: local (x, z) -> its sketch (x, y); the normal is -y
            f = b.extrude(b.Plane.XZ * b.Polygon(*pts, align=None), amount=length / 2, both=True)
        else:
            f = b.extrude(b.Plane.YZ * b.Polygon(*pts, align=None), amount=length / 2, both=True)
        fins = f if fins is None else fins + f
    s = s + core + fins
    for bx, by in D['bosses']:
        s = s + W.cyl(C['boss_d'] / 2, Hh - 0.5 - C['core_h'] + 0.1, (bx, by, (Hh - 0.5 + C['core_h'] - 0.1) / 2))
    for u, v in ears['holes']:                                         # the mounting holes; corner holes inside the core: a clear column
        s = s - W.cyl(ears['hole_d'] / 2, C['base_t'] + 0.2, (u, v, C['base_t'] / 2))
        if abs(v) > 1.0 and D['corner_clear'] > 0:
            s = s - W.cyl(D['corner_clear'], Hh, (u, v, C['base_t'] + Hh / 2))
        elif abs(v) <= 1.0 and ears.get('slot'):                       # a slot open to the flange's end (none since Dec 11: the 12 V's are holes)
            xa, xb = sorted((u, math.copysign(L / 2 + 1, u)))
            s = s - P.box(xa, xb, -ears['hole_d'] / 2, ears['hole_d'] / 2, -0.1, C['base_t'] + 0.1)
    return s


def conv_wire_xs():
    C = CONV
    return [(-1.5 + i) * C['wire_pitch'] for i in range(len(C['wires']))]


def conv_parts(name):
    """{'name': aluminium body, 'grommet_name': black block, 'wire_<colour>_name_<i>': leads}, placed (Dec 3)"""
    fl, x, y, ang, (L, Wd, Hh), ears, _ = BLOCKS[name]
    C = CONV
    gl, gd, gh = C['grommet']
    out = {name: conv_body_local(name)}
    if ears.get('washer'):                                             # Dec 11: an M3 washer under each flange screw's head
        wo, wi, wt = ears['washer']
        for i, (u, v) in enumerate(ears['holes']):
            out[f'washer_{name}_{i}'] = (W.cyl(wo / 2, wt, (u, v, C['base_t'] + wt / 2)) - W.cyl(wi / 2, wt + 0.2, (u, v, C['base_t'] + wt / 2)))
    out[f'grommet_{name}'] =P.box(-gl / 2, gl / 2, -Wd / 2 - gd, -Wd / 2 + 0.5, C['base_t'], C['base_t'] + gh)
    zc = C['base_t'] + gh / 2
    for i, (u, col) in enumerate(zip(conv_wire_xs(), C['wires'])):
        out[f'wire_{col}_{name}_{i}'] = b.Solid.make_cylinder(C['wire_d'] / 2, ears.get('lead_l', C['lead_l']),   # from the grommet's face (Dec 3, later:
                                                               b.Plane(origin=(u, -Wd / 2 - gd, zc), z_dir=(0, -1, 0)))   # not inside it)
    out = {k: placed(v, *frame(BLOCKS[name])) for k, v in out.items()}
    return {k: flip_shape(v) for k, v in out.items()} if under(name) else out


def conv_lead_end(name, pair):
    """(p, d) robot frame: the middle of a lead pair's end (its XT30 goes there), pointing on along the leads"""
    fl, x, y, ang, (L, Wd, Hh), ears, _ = BLOCKS[name]
    C = CONV
    xs = conv_wire_xs()
    u = sum(xs[i] for i in C['pairs'][pair]) / 2
    _, _, _, z0 = frame(BLOCKS[name])
    c, s_ = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    lx, ly = u, -Wd / 2 - C['grommet'][1] - ears.get('lead_l', C['lead_l'])
    p = np.array([x + c * lx - s_ * ly, y + s_ * lx + c * ly, z0 + C['base_t'] + C['grommet'][2] / 2])
    return flip_pt(p, np.array([s_, -c, 0.0])) if under(name) else (p, np.array([s_, -c, 0.0]))


def footprint(name, grow=0.0):
    fl, x, y, ang, (L, Wd, Hh), ears, _ = BLOCKS[name]
    Lx = L + (2 * ears[0] if ears and not flanged(BLOCKS[name]) else 0.0)
    return Lx + 2 * grow, Wd + 2 * grow


def holder_size(name):
    """(L, W) of the block's printed holder in plan: a flanged block's flat plate, else the walled cradle"""
    if name in TIED:                                                   # no holder: the device's own outline
        return footprint(name, 0.0)
    blk = BLOCKS[name]
    return footprint(name, blk[5].get('plate_edge', FLANGE_PLATE['edge']) if flanged(blk) else GAP + WALL)


def _spread(cand, n, min_gap=25.0):
    """up to n of cand [(u, v, px, py)], spread: the farthest from the block's centre first, then each farthest from those chosen"""
    chosen = []
    while cand and len(chosen) < n:
        if not chosen:
            best = max(cand, key=lambda c: math.hypot(c[0], c[1]))
        else:
            best = max(cand, key=lambda c: min(math.hypot(c[2] - q[2], c[3] - q[3]) for q in chosen))
            if min(math.hypot(best[2] - q[2], best[3] - q[3]) for q in chosen) < min_gap:
                break
        chosen.append(best)
        cand = [c for c in cand if c is not best]
    return chosen


def _tab(u, v, hx, hy):
    """a TAB-thick tab from the cradle's outline (half sizes hx, hy) out to a screw at (u, v), beside one side only"""
    if abs(u) > hx:
        sg = 1.0 if u > 0 else -1.0
        bar = P.box(min(sg * (hx - 1.0), u), max(sg * (hx - 1.0), u), v - TAB_R, v + TAB_R, 0, TAB)
    else:
        sg = 1.0 if v > 0 else -1.0
        bar = P.box(u - TAB_R, u + TAB_R, min(sg * (hy - 1.0), v), max(sg * (hy - 1.0), v), 0, TAB)
    return bar + W.cyl(TAB_R, TAB, (u, v, TAB / 2))


TIE_DOWNS = {}                                                         # name: the deck tie pair (x, y, dir) its cradle's pad is tied to


def _tie_pad(name, acc_ties, hx, hy, pt, to_local, floor_ok, reach=20.0, rim=3.0):
    """a pt-thick pad from the cradle's outline (half sizes hx, hy) over the nearest deck tie pair whose slots lie outside it (within reach
    of the outline, floor_ok at its centre), the two slots cut through it: the tie goes down one slot through pad and deck, under the
    deck's bridge, up the other and over the pad's bridge. Returns the pad (local frame), or None when none fits"""
    import chassis_mid as CMx                                           # v17: the deck's own tie pairs (10 mm apart, 5.2 x 2.4 slots)
    TIE_SLOT_L, TIE_SLOT_W = CMx.ACC_TIE_SLOT
    TIE_PITCH = CMx.ACC_TIE_PITCH
    best = None
    for tx, ty, dg in acc_ties:
        n = (-math.sin(math.radians(dg)), math.cos(math.radians(dg)))    # the slots' offset direction (across the cable)
        sl = [to_local(tx + k * TIE_PITCH / 2 * n[0], ty + k * TIE_PITCH / 2 * n[1]) for k in (-1, 1)]
        if any(abs(u) < hx + TIE_SLOT_L / 2 + 0.5 and abs(v) < hy + TIE_SLOT_L / 2 + 0.5 for u, v in sl):
            continue                                                       # a slot under the walls / body
        uc, vc = to_local(tx, ty)
        out = max(abs(uc) - hx, abs(vc) - hy)
        if out > reach or (floor_ok is not None and not floor_ok(tx, ty)):
            continue
        if best is None or out < best[0]:
            best = (out, tx, ty, dg, uc, vc, sl)
    if best is None:
        print(f'{name}: no deck tie pair within {reach} mm of its cradle: one screw only')
        return None
    _, tx, ty, dg, uc, vc, sl = best
    TIE_DOWNS[name] = (tx, ty, dg)
    (u1, v1), (u2, v2) = sl
    la = math.degrees(math.atan2(v2 - v1, u2 - u1))                       # local direction slot to slot
    pad = placed(P.box(-TIE_PITCH / 2 - TIE_SLOT_W / 2 - rim, TIE_PITCH / 2 + TIE_SLOT_W / 2 + rim,
                       -TIE_SLOT_L / 2 - rim, TIE_SLOT_L / 2 + rim, 0, pt), uc, vc, la, 0)
    if abs(uc) - hx > abs(vc) - hy:                                        # a bar back to the outline, TAB_R each side of the centre
        sg = 1.0 if uc > 0 else -1.0
        pad = pad + P.box(min(sg * (hx - 1.0), uc), max(sg * (hx - 1.0), uc), vc - TAB_R, vc + TAB_R, 0, pt)
    else:
        sg = 1.0 if vc > 0 else -1.0
        pad = pad + P.box(uc - TAB_R, uc + TAB_R, min(sg * (hy - 1.0), vc), max(sg * (hy - 1.0), vc), 0, pt)
    for u, v in sl:
        pad = pad - placed(P.box(-TIE_SLOT_W / 2, TIE_SLOT_W / 2, -TIE_SLOT_L / 2, TIE_SLOT_L / 2, -0.1, pt + 0.1), u, v, la, 0)
    return pad


def grid_tabs(grid2, hx, hy, to_local, floor_ok=None):
    """Dec 3: candidate tab screws for a floor-2 tray of half sizes (hx, hy): the floor grid pilots TAB_OUT outside its outline, beside one
    side (a tab's bar runs straight out from that side), [(u, v, px, py)]"""
    out = []
    for px, py in grid2:
        u, v = to_local(px, py)
        if abs(u) > hx:
            d, beside = abs(u) - hx, abs(v) <= hy - TAB_R
        else:
            d, beside = abs(v) - hy, abs(u) <= hx - TAB_R
        if beside and TAB_OUT[0] <= d <= TAB_OUT[1] and (floor_ok is None or floor_ok(px, py)):
            out.append((u, v, px, py))
    return out


def cradle(name, acc_pilots, keep_heads=(), floor_ok=None, acc_ties=(), grid2=()):
    """a printed tray under a block: a floor plate (PLATE; PLATE_EARS under a converter), WALL walls LIP high round the body (notched for
    the ears), the ears screwed into the plate (M3 x 10 through the ear, 7 mm of thread in a through pilot, the tip 0.5 over the surface).
    Nov 18 (check: the device stood on its hold-down heads; the ear screws had 3 mm of thread): floor 1 into the deck's own accessory
    pilots under the cradle (M3 x 12, the heads in CB_HEAD counterbores under the device; 7.5+ into the deck); floor 2 on TAB-thick tabs
    outside the walls into new floor pilots (M3 x 10: 7 into the floor and its boss) where floor_ok(x, y) allows. Dec 3: floor 2's tabs
    reach floor grid pilots (grid2, upper.floor_layout) TAB_OUT outside the outline, beside one side; up to 4, spread. keep_heads: screw
    heads already on the surface (relieved Ø8).
    Returns (solid, hw records, floor-2 pilots)."""
    fl, x, y, ang, (L, Wd, Hh), ears, _ = BLOCKS[name]
    flat = flanged(BLOCKS[name])                                           # Dec 3: a flat plate under a flanged block, no walls
    zs = deck_z(fl)
    pt = plate(name)
    Lx, Wy = holder_size(name)
    hx, hy = Lx / 2, Wy / 2
    t = P.box(-hx, hx, -hy, hy, 0, pt)
    li, wi = L / 2 + GAP, Wd / 2 + GAP
    wall = P.box(-li - WALL, li + WALL, -wi - WALL, wi + WALL, pt, pt + LIP) - P.box(-li, li, -wi, wi, pt - 0.1, pt + LIP + 0.1)
    if ears and not flat:                                                  # the ears pass over the end walls: notch the walls there; the
        el, ew = ears                                                      # body rests on an 8 mm rim round a window (plastic, print time)
        wall = wall - P.box(-li - WALL - 0.1, li + WALL + 0.1, -ew / 2 - GAP, ew / 2 + GAP, pt - 0.01, pt + LIP + 0.1)
    if ears:
        t = t - P.box(-L / 2 + 8.0, L / 2 - 8.0, -Wd / 2 + 8.0, Wd / 2 - 8.0, -0.1, pt + 0.1)
    if not flat:                                                           # Dec 4 (SolidWorks: the servo adapter's bracket on its two plugs):
        import harness as HN                                               # a notch in the wall where a plug leaves the block's end or side,
        for k, (blk, where, conn, _) in BLOCK_PORTS.items():               # the plug's width + 1 each side, from under it to the wall's top
            if blk != name or where[0] not in ('end', 'side') or conn not in HN.CONN:
                continue
            w_, h_, _ = HN.CONN[conn][0]
            zc = pt + Hh / 2 + where[3]
            z0 = max(pt + 0.5, zc - h_ / 2 - 1.0)
            if where[0] == 'end':
                sg, v = where[1], where[2]
                wall = wall - P.box(min(sg * (li - 0.1), sg * (li + WALL + 0.1)), max(sg * (li - 0.1), sg * (li + WALL + 0.1)),
                                    v - w_ / 2 - 1.0, v + w_ / 2 + 1.0, z0, pt + LIP + 0.1)
            else:
                sg, u = where[1], where[2]
                wall = wall - P.box(u - w_ / 2 - 1.0, u + w_ / 2 + 1.0, min(sg * (wi - 0.1), sg * (wi + WALL + 0.1)),
                                    max(sg * (wi - 0.1), sg * (wi + WALL + 0.1)), z0, pt + LIP + 0.1)
    s = t if flat else t + wall
    hw, pil = [], []
    c, sn = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    to_robot = lambda u, v: (x + c * u - sn * v, y + sn * u + c * v)    # noqa: E731
    to_local = lambda px, py: ((px - x) * c + (py - y) * sn, -(px - x) * sn + (py - y) * c)   # noqa: E731
    if flat:                                                               # Dec 3: M3 x 10 down through the flange's holes into the plate
        holes = list(ears['holes'])
        for u, v in holes:
            s = s - W.cyl(M3_PILOT / 2, pt + 0.2, (u, v, pt / 2))
            px, py = to_robot(u, v)
            wt = ears['washer'][2] if ears.get('washer') else 0.0          # Dec 11: the head on its washer (the 12 V's Ø5.4 holes)
            hw.append(H.pan((px, py, zs + pt + FLANGE_PLATE['flange_t'] + wt), (0, 0, -1), FLANGE_PLATE['screw_l'], f'bolt_{name}_flange'))
    elif ears:
        holes = [(sx * (L / 2 + ears[0] / 2), 0.0) for sx in (-1, 1)]
        for u, v in holes:
            s = s - W.cyl(M3_PILOT / 2, pt + 0.2, (u, 0, pt / 2))
            px, py = to_robot(u, 0)
            hw.append(H.pan((px, py, zs + pt + 3.0), (0, 0, -1), 10.0, f'bolt_{name}_ear'))
    else:
        holes = []
    cand = []
    cb_d, sc_l = (UNDER_CB_DEPTH, UNDER_SCREW_L) if fl == 0 else (CB_HEAD[1], 12.0)   # v18: floor 0's screws go up into the deck
    if fl in (0, 1):                                                       # floor 1: the deck's pilots are sparse and nearly all under the
        for px, py in acc_pilots:                                          # cradles: inside, the heads counterbored under the device
            u, v = to_local(px, py)
            if abs(u) < hx - 5.0 and abs(v) < hy - 5.0 and all(math.hypot(u - hu, v - hv) > 7.0 for hu, hv in holes):
                cand.append((u, v, px, py))
        chosen = _spread(cand, 3)
        if not chosen:
            raise RuntimeError(f'{name}: no accessory pilot under its cradle')
        for u, v, px, py in chosen:
            if ears:                                                       # a pad back where the window took the plate
                s = s + W.cyl(6.0, pt, (u, v, pt / 2))
                wu, wv = L / 2 - 8.0, Wd / 2 - 8.0                         # Nov 19 (SolidWorks: bracket_conv_12v 2 bodies): a pad inside
                if wu - abs(u) < wv - abs(v):                              # the window floated; an 8 wide rib ties it to the nearer rim
                    e = math.copysign(wu + 1.0, u)
                    if abs(e - u) > 0.5:                                   # v18: a pad on the rim already (no zero-width rib)
                        s = s + P.box(min(u, e), max(u, e), v - 4.0, v + 4.0, 0, pt)
                else:
                    e = math.copysign(wv + 1.0, v)
                    if abs(e - v) > 0.5:
                        s = s + P.box(u - 4.0, u + 4.0, min(v, e), max(v, e), 0, pt)
            s = s - W.cyl(M3_CLR / 2, pt + 0.2, (u, v, pt / 2)) - W.cyl(CB_HEAD[0] / 2, cb_d + 0.1, (u, v, pt - cb_d / 2 + 0.05))
            hw.append(H.pan((px, py, zs + pt - cb_d), (0, 0, -1), sc_l, f'bolt_{name}_deck'))
        pad = _tie_pad(name, acc_ties, hx, hy, pt, to_local, floor_ok) if len(chosen) < 2 and fl == 1 else None
        if pad is not None:                                                # Nov 18: one pilot can't stop it turning: a pad out to the
            s = s + pad                                                    # nearest deck tie pair outside, a zip tie through both
        if fl == 0:                                                        # v18: hung under the deck
            return flip_shape(placed(s, x, y, ang, zs)), [flip_hw(r) for r in hw], pil
        return placed(s, x, y, ang, zs), hw, pil
    cand = grid_tabs(grid2, hx, hy, to_local, floor_ok)                   # Dec 3: floor 2's tabs reach floor grid pilots
    chosen = _spread(cand, 4)
    if len(chosen) < 2:
        raise RuntimeError(f'{name}: {len(chosen)} hold-down screw places outside its cradle')
    for u, v, px, py in chosen:
        s = s + _tab(u, v, hx, hy)
        s = s - W.cyl(M3_CLR / 2, TAB + 0.2, (u, v, TAB / 2))
        hw.append(H.pan((px, py, zs + TAB), (0, 0, -1), 10.0, f'bolt_{name}_floor'))
        pil.append((px, py))
    for kx, ky in keep_heads:
        u, v = to_local(kx, ky)
        if abs(u) < hx + 12.0 + TAB_R and abs(v) < hy + 12.0 + TAB_R:
            s = s - W.cyl(4.0, max(pt, TAB) + 0.2, (u, v, max(pt, TAB) / 2))
    return placed(s, x, y, ang, zs), hw, pil


# ---- the carrier (pcb/v1) on floor 2 ---------------------------------------------------------------------------------------------------
def board_to_robot(bx, by, z=0.0):
    return CARRIER_AT[0] + bx, CARRIER_AT[1] - by, z


CARRIER_TRAY = 3.0                                                     # Dec 3: the carrier's tray plate
CARRIER_BOARD_SCREW_L = 8.0                                            # Dec 3: M3 x 8 through the board (1.6) into its standoff: 6.4 of thread


def carrier(keep_heads=(), grid2=(), floor_ok=None):
    """(printed tray, vendor {name: (path, 4x4)}, hw, floor pilots): the board on four Ø7 standoffs on a 3 mm tray. Dec 3 (the floor's 10 mm
    grid: the board's corner holes, 95 x 55 apart, cannot all land on it): the board screws into its tray (M3 x 8 through each corner hole
    into a pilot through its standoff and the tray) and the tray screws into floor grid pilots on tabs outside it, like the other trays; a
    new board revision takes a new tray, the floor stays. keep_heads: screw heads already on the floor under the tray (two of the side
    fin's floor screws; relieved Ø8)"""
    import math as _m
    from dims import m3_pilot
    x0, y0 = CARRIER_AT
    bw, bh = CARRIER_SIZE
    zt = Z_FLOOR2 + CARRIER_TRAY                                           # tray top
    zb = zt + CARRIER_STANDOFF                                             # the board's underside
    cx, cy = x0 + bw / 2, y0 - bh / 2
    hx, hy = bw / 2 + 2.0, bh / 2 + 2.0
    tray = P.box(cx - hx, cx + hx, cy - hy, cy + hy, Z_FLOOR2, zt)
    hw, pil = [], []
    thread = CARRIER_BOARD_SCREW_L - 1.6
    for bx, by in CARRIER_HOLES:
        px, py, _ = board_to_robot(bx, by)
        tray = tray + W.cyl(3.5, CARRIER_STANDOFF, (px, py, zt + CARRIER_STANDOFF / 2))
        tray = tray - W.cyl(m3_pilot(thread) / 2, CARRIER_STANDOFF + CARRIER_TRAY + 0.4, (px, py, Z_FLOOR2 + (CARRIER_STANDOFF + CARRIER_TRAY) / 2))
        hw.append(H.pan((px, py, zb + 1.6), (0, 0, -1), CARRIER_BOARD_SCREW_L, 'bolt_carrier'))
    to_local = lambda px, py: (px - cx, py - cy)                           # noqa: E731
    chosen = _spread(grid_tabs(grid2, hx, hy, to_local, floor_ok), 4)
    if len(chosen) < 2:
        raise RuntimeError(f'carrier tray: {len(chosen)} floor grid pilots for its tabs')
    for u, v, px, py in chosen:
        t_ = _tab(u, v, hx, hy) - W.cyl(M3_CLR / 2, TAB + 0.2, (u, v, TAB / 2))
        tray = tray + t_.moved(b.Location((cx, cy, Z_FLOOR2)))
        hw.append(H.pan((px, py, Z_FLOOR2 + TAB), (0, 0, -1), 10.0, 'bolt_carrier_floor'))
        pil.append((px, py))
    for kx, ky in keep_heads:
        if cx - hx - 4.0 - TAB_OUT[1] < kx < cx + hx + 4.0 + TAB_OUT[1] and cy - hy - 4.0 - TAB_OUT[1] < ky < cy + hy + 4.0 + TAB_OUT[1]:
            tray = tray - W.cyl(4.0, CARRIER_TRAY + 0.2, (kx, ky, Z_FLOOR2 + CARRIER_TRAY / 2))
    T = np.eye(4)
    T[:3, 3] = (x0, y0, zb)                                                # the board STEP: x 0..102, y -62..0, board underside at z 0
    # Nov 19: pcb/v1/out/omni_carrier_colour.step (tools/colour_step.py), every face coloured; it carries the Teensy on its sockets
    # (seated right: its headers' plastic on the sockets), the CAN modules standing pin edge down, the buzzer and the ELRS receiver.
    vendor = {'carrier_pcb': (REF_E / 'omni_carrier_v1.step', T)}
    return dict(tray_carrier=tray), vendor, hw, pil


def near_block(name, px, py, grow):
    """(px, py) within grow of the block's cradle outline"""
    fl, x, y, ang = BLOCKS[name][:4]
    hx, hy = (v / 2 for v in holder_size(name))
    c, sn = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    u, v = (px - x) * c + (py - y) * sn, -(px - x) * sn + (py - y) * c
    return abs(u) < hx + grow and abs(v) < hy + grow


def carrier_near(px, py, grow):
    x0, y0 = CARRIER_AT
    return x0 - 2.0 - grow < px < x0 + CARRIER_SIZE[0] + 2.0 + grow and y0 - CARRIER_SIZE[1] - 2.0 - grow < py < y0 + 2.0 + grow


# ---- Dec 3 (Fernando: "for every carrier part that houses each component add a very small relief on the deck to know where it goes, so we
# don't get lost in a sea of holes"): each holder's outline engraved in the deck's / floor's top (a groove), its short name inside ----------
MARK = dict(w=0.6, d=0.4, text=4.0)                                    # groove width, depth (also the text's), text height
MARK_LABEL = dict(conv_12v='12V', conv_19v='19V', current_sensor='INA226',ina3221='INA', usb_hub='HUB',
                  servo_adapter='SERVO', lidar_adapter='LIDAR', rocker='SW')


def holder_plan(name):
    """the block's holder outline in plan (robot frame, shapely)"""
    from shapely import affinity
    from shapely.geometry import box as sbox
    fl, x, y, ang = BLOCKS[name][:4]
    L, Wd = holder_size(name)
    return affinity.translate(affinity.rotate(sbox(-L / 2, -Wd / 2, L / 2, Wd / 2), ang, origin=(0, 0)), x, y)


def holder_marks(floor):
    """[(outline, label)] of the floor's block holders (floor 2's other holders: upper.holder_marks)"""
    out = [(holder_plan(n), MARK_LABEL.get(n, '')) for n, blk in BLOCKS.items() if blk[0] == floor]
    if floor == 1:
        out.append((rocker_plan(), MARK_LABEL['rocker']))
    return out


def mark_cutter(marks, z_face, top=True, keep_off=None):
    """the cutters for marks [(outline, label)] on a face at z_face (top: the face looks up, the groove goes down; else up into an
    underside, and the label is left out: it would read mirrored from below). keep_off (plan): no groove there (Dec 4: the deck's seams,
    whose R1 top edges a groove grazing them left as sliver faces SolidWorks could not knit)"""
    import base as B
    out = []
    w, d = MARK['w'] / 2, MARK['d']
    z0, z1 = (z_face - d, z_face + 0.2) if top else (z_face - 0.2, z_face + d)
    for g, lab in marks:
        ring = g.buffer(w, 8).difference(g.buffer(-w, 8))
        if keep_off is not None:
            ring = ring.difference(keep_off)
        if not ring.is_empty:
            out.append(B.solid_of(ring, z0, z1))
        if lab and top:
            c = g.centroid
            t = b.extrude(b.Text(lab, font_size=MARK['text'], align=(b.Align.CENTER, b.Align.CENTER)), amount=d + 0.2)
            out.append(t.moved(b.Location((c.x, c.y, z_face - d))))
    return out


# Dec 3: blocks drawn from their vendor STEP (reference/electronics), with the frame that puts it in the block's box: the STEP's axes that
# become the block's local x (L), y (W) and z (up), and the STEP point that goes to the box's centre at its underside
VENDOR_BLOCKS = {'current_sensor': dict(path=REF_E / 'current_sensor.step',
                                        R=((0, 0, 1), (-1, 0, 0), (0, -1, 0)),   # local x = STEP z (38), y = -STEP x (31.5), z = -STEP y: the
                                        at=(-5.46, 5.96, 2.65))}                 # header's pins up (ASSUMED); `at`: STEP centre in x / z, max y


def vendor_block(name):
    """(path, 4 x 4) placing a VENDOR_BLOCKS model on its cradle (block frame, then the block's pose)"""
    v = VENDOR_BLOCKS[name]
    x, y, ang, z0 = frame(BLOCKS[name])
    Rl = np.array(v['R'], float)
    c, s_ = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    Rz = np.array([[c, -s_, 0.0], [s_, c, 0.0], [0.0, 0.0, 1.0]])
    T = np.eye(4)
    T[:3, :3] = Rz @ Rl
    T[:3, 3] = np.array([x, y, z0]) - T[:3, :3] @ np.array(v['at'], float)
    return v['path'], T


# ---- Dec 4: the main switch on floor 1 ------------------------------------------------------------------------------------------------
# Fernando: no anti-spark, "that switch does power", the rocker on the bottom floor close to the INA226 but easily reached. His rocker
# (reference/electronics/switch.step, the wheeled robot's Switch.SLDPRT: a Ø20 snap-in, Ø23 bezel, 4.8 mm tabs; its model frame: +y out of
# the panel, the bezel's back at y 23.1, the tab tips at y 0, the rocker tilting about x, the key rib at -x) in a vertical panel facing the
# robot's back, in the rear-right pocket between the spine and the RR pod (clear over the deck to z 148): a finger reaches it from behind,
# under the second floor (open 100..176.5). The stand: a 4 mm panel (2.5 at the hole, the snap fingers' Ø27 recess behind), two gussets and
# a 5 mm base on the deck, screwed down into the deck's own pilots (M3 x 12, heads in counterbores, as the cradles). The pack's + comes up
# the lead hole beside it into one tab; the other tab goes on to the INA226. Two 4.8 mm insulated receptacles (ASSUMED 7.6 x 5.5 x 19.5) on
# the tabs. A 4.8 mm receptacle takes 14 AWG at most and a Ø20 rocker is rated ~10-16 A: under the drives' 30 A peak (VERIFY the part)
ROCKER = dict(px=-221.0, px_base=-214.0, py=-30.0, pz=127.0, panel=(38.0, 6.0, 2.5), top=146.0, hole_r=10.1, recess_r=13.5, base=(42.0, 38.0), base_t=6.0,
              gusset_t=4.0, root=4.0, bezel_y=23.1, tabs=(0.0, -7.1), corner_r=4.0, wheel_clr=7.0, moving_clr=6.0, sel_t=4.0, sel_gusset=3.0)
# Dec 8 (Fernando: "it has thin features that will break"): v17's stand had a 34 x 4 panel with 3.5 mm of frame round the Ø27 recess (2.5
# thick there), 3 mm gussets that met the panel over only 1 mm of their thickness (they stood 2 mm proud of its sides), the -y gusset's foot
# trimmed by the wheel keep-out to a sliver, and 2 mm of base under the counterbored heads. Now: the panel 38 wide (the base's width) x 6
# thick, its top at z 146 (was 144; clear to 148) rounded R4, so the frame round the recess is 5.5 mm at the sides and 5.5 over it, 6 thick;
# the hole's 2.5 mm web (the snap fingers' grip, unchanged) is a ring held all round by it; the recess is 3.5 deep (the fingers flare to
# r 12.3 at most, inside r 13.5). Gussets 4 mm, flush with the panel's sides (their whole thickness on it), each ending inside the cut-back
# base, 1 mm in from its cut-back edge (no trim, no sliver). A 4 x 4 mm 45° root wedge along the panel's foot. Base 6 (3 mm under the heads, was 2): the M3 x 12 still
# threads 9 mm into the deck. The base's plan, its three deck pilots and the deck's engraved outline are unchanged (the decks are printed
# and frozen, Dec 8). sel_t / sel_gusset: the old panel and gusset sizes, kept for the pilot choice so it picks the same three pilots
# px: the panel's outer (rear) face x; (py, pz): the rocker's centre; panel: (side, thickness, web at the hole); base: (depth along +x, width) Dec 4: (-200, -30), base 38 wide: three deck pilots 15+ apart under it
# Dec 4, later (Fernando: "move the on/off switch farther out so it doesn't collide with rollers, the carrier board for it can conform to
# the wheel cut-outs"): at x -200 its base reached 92 mm2 into RR's wheel (the envelope above the deck) and into the swept fork; the
# receptacles came 3.5 mm from the wheel. Now px -214 (the panel's outer corners r 219, the deck's edge r 229) and the whole stand (base,
# gussets) is cut back to wheel_clr off every wheel's revolved envelope above the deck and moving_clr off the pods' swept moving parts (the
# deck's openings are 4 / 3: the stand keeps 3 mm of deck beyond them; at 1 mm its engraved outline met the opening's edge fillet and broke
# deck_RR's boolean): rocker_keepout()
# Dec 11 (Fernando: "add a 4.9 hole for an LED to show power is on. Move the switch closer to the edge for easier access"): the panel's
# outer face from x -214 to px -221 (its outer corners r 226.4; the deck's edge is r 229, its top edge rounded R1.5, so 1.1 mm of flat
# deck outside the corner; at -222 it was 0.2). The base keeps its plan from px_base (the outline engraved in the printed deck,
# rocker_plan) and the same three deck pilots; a strip of base runs out under the moved panel (rocker_base_plan). The switch, its
# receptacles and leads move 7 mm out with the panel.
# The LED: a Ø4.9 hole through the panel (a 5 mm LED pressed in from outside, its Ø5.8 flange on the face), low beside the rocker: there
# is no room above it (5.5 mm of panel over the Ø27 recess) or beside it (5.5); at (py + dy, z) it has 3.5 mm of panel to the recess,
# 2.5 to the base, 1.5 to the +y gusset. A Ø6.5 pocket behind the panel (through the root wedge) takes the LED's body and its leads
LED = dict(d=4.9, dy=11.0, z=111.0, pocket_d=6.5, pocket_l=8.0, body=(5.0, 8.6), flange=(5.8, 1.0), leads=20.0)
ROCKER_R = np.column_stack(([0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]))   # columns: the model's x -> robot -y, y -> -x, z -> -z


def rocker_T():
    """the switch model's 4 x 4 (its tab tips' plane at x px + bezel_y)"""
    K = ROCKER
    T = np.eye(4)
    T[:3, :3] = ROCKER_R
    T[:3, 3] = (K['px'] + K['bezel_y'], K['py'], K['pz'])
    return T


_ROCKER_KEEP = []


def rocker_keepout():
    """Dec 4: the plan the stand keeps out of: every wheel's revolved envelope above the deck + wheel_clr, the pods' swept moving parts +
    moving_clr (pod footprints, chassis_mid.pod_build: cached per process)"""
    if not _ROCKER_KEEP:
        import base as B
        from shapely import union_all
        CM = sys.modules.get('__main__')                                   # chassis_mid run as a script: its own pods (no second build)
        if not str(getattr(CM, '__file__', '')).endswith('chassis_mid.py'):
            import chassis_mid as CM
        fp = CM.pod_build()[4]
        _ROCKER_KEEP.append(union_all([B.place2d(fp['wheel_above'], i).buffer(ROCKER['wheel_clr'], 32) for i in range(4)]
                                      + [B.place2d(fp['moving'], i).buffer(ROCKER['moving_clr'], 32) for i in range(4)]))
    return _ROCKER_KEEP[0]


def rocker_plan():
    """the stand's base in plan: its box less rocker_keepout() (it follows the RR wheel's opening)"""
    K = ROCKER
    from shapely.geometry import box as sbox
    g = sbox(K['px_base'], K['py'] - K['base'][1] / 2, K['px_base'] + K['base'][0], K['py'] + K['base'][1] / 2).difference(rocker_keepout())
    if g.geom_type == 'MultiPolygon':
        g = max(g.geoms, key=lambda q: q.area)
    return g.buffer(-0.5).buffer(0.5)


def rocker_base_plan():
    """Dec 11: the stand's base as built: rocker_plan (the engraved outline, frozen) + the strip out to the moved panel"""
    K = ROCKER
    from shapely.geometry import box as sbox
    from shapely import union_all
    if K['px'] >= K['px_base']:
        return rocker_plan()
    return union_all([rocker_plan(), sbox(K['px'], K['py'] - K['base'][1] / 2, K['px_base'] + 1.0, K['py'] + K['base'][1] / 2)])


def led_parts():
    """Dec 11: the power LED (5 mm, ASSUMED), pressed into the panel from outside: flange on the outer face, body in, two leads on"""
    K, E = ROCKER, LED
    y, z = K['py'] + E['dy'], E['z']
    (bd, bl), (fd, ft) = E['body'], E['flange']
    led = (b.Solid.make_cylinder(fd / 2, ft, b.Plane(origin=(K['px'] - ft, y, z), z_dir=(1, 0, 0)))
           + b.Solid.make_cylinder(bd / 2, bl - ft, b.Plane(origin=(K['px'] - 0.01, y, z), z_dir=(1, 0, 0))))
    out = {'led_power': led}
    for i, dz in enumerate((-1.27, 1.27)):
        out[f'wire_led_power_{i}'] = b.Solid.make_cylinder(0.25, E['leads'], b.Plane(origin=(K['px'] + bl - ft - 0.1, y, z + dz), z_dir=(1, 0, 0)))
    return out


def rocker_receptacles():
    """{name: solid}: the two receptacles on the tabs (model x 0 and -7.1 -> robot y py and py + 7.1), from 6.5 short of the tab tips to
    13 past them (into the robot), as on floor 2"""
    K = ROCKER
    x0 = K['px'] + K['bezel_y']
    out = {}
    for i, tx in enumerate(K['tabs']):
        y = K['py'] - tx
        r = P.box(x0 - 6.5, x0 + 13.0, y - 2.75, y + 2.75, K['pz'] - 3.8, K['pz'] + 3.8)
        out[f'plug_switch_main_{i}'] = r - P.box(x0 - 6.6, x0 + 0.1, y - 0.5, y + 0.5, K['pz'] - 2.6, K['pz'] + 2.6)
    return out


def rocker_ports():
    """{name: (p, d)}: where each receptacle's wire leaves (its far end), pointing on into the robot"""
    K = ROCKER
    x0 = K['px'] + K['bezel_y']
    return {f'sw_{n}': (np.array([x0 + 13.0, K['py'] - tx, K['pz']]), np.array([1.0, 0.0, 0.0])) for n, tx in zip(('in', 'out'), K['tabs'])}


def rocker(acc_pilots):
    """(printed {'housing_switch'}, bought receptacles, vendor {'switch_main'}, hw)"""
    K = ROCKER
    side, t, web = K['panel']
    px, py, pz = K['px'], K['py'], K['pz']
    bd, bw = K['base']
    top, gt, rt = K['top'], K['gusset_t'], K['root']
    zb = Z_DECK + K['base_t']                                              # Dec 8: its own base (6), not the cradles' PLATE_DECK (5)
    import base as B
    from shapely.geometry import box as sbox
    plan = rocker_plan()                                                   # the engraved outline: the pilot choice keeps to it
    base = B.solid_of(rocker_base_plan(), Z_DECK, zb)                      # Dec 4: follows the wheel's opening (rocker_keepout); Dec 11:
                                                                           # + the strip out to the moved panel
    y0, y1 = py - side / 2, py + side / 2                                  # Dec 8: the panel spans the base's width
    panel = P.box(px, px + t, y0, y1, Z_DECK, top)
    panel = panel.fillet(K['corner_r'], [e for e in panel.edges() if abs(e.center().Z - top) < 1e-3 and abs(e.center().X - (px + t / 2)) < 1e-3])
    h = base + panel
    inner = rocker_base_plan().buffer(0.01)
    for ya, yb_ in ((y0, y0 + gt), (y1 - gt, y1)):                       # gussets flush with the panel's sides, each foot 1 mm inside the
        gx = K['px_base'] + bd - 4.0                                       # base's cut-back edge
        while gx > px + t + 8.0 and not inner.contains(sbox(px + t, ya, gx + 1.0, yb_)):
            gx -= 0.5
        g = b.extrude(b.Plane.XZ.offset(-yb_) * b.Polygon((px + t - 0.01, zb - 0.01), (gx, zb - 0.01), (px + t - 0.01, top - 3.0), align=None),
                      amount=gt)
        h = h + g
    wedge = b.extrude(b.Plane.XZ.offset(-y1) * b.Polygon((px + t - 0.01, zb - 0.01), (px + t + rt, zb - 0.01), (px + t - 0.01, zb + rt), align=None),
                      amount=side)                                         # the panel's root: a 45° wedge across its width
    h = h + wedge
    if len(h.solids()) != 1:
        raise RuntimeError(f'rocker stand: {len(h.solids())} solids')
    hole = b.Solid.make_cylinder(K['hole_r'], t + 0.4, b.Plane(origin=(px - 0.2, py, pz), z_dir=(1, 0, 0)))
    recess = b.Solid.make_cylinder(K['recess_r'], t - web + 0.1, b.Plane(origin=(px + web, py, pz), z_dir=(1, 0, 0)))
    key = P.box(px - 0.1, px + web + 0.1, py + 9.5, py + 11.0, pz - 1.3, pz + 1.3)   # the key rib's notch (model -x -> robot +y)
    h = h - hole - recess - key
    E = LED                                                                # Dec 11: the power LED's hole and the pocket behind it
    ly, lz = py + E['dy'], E['z']
    h = (h - b.Solid.make_cylinder(E['d'] / 2, t + 0.4, b.Plane(origin=(px - 0.2, ly, lz), z_dir=(1, 0, 0)))
         - b.Solid.make_cylinder(E['pocket_d'] / 2, E['pocket_l'], b.Plane(origin=(px + t - 0.01, ly, lz), z_dir=(1, 0, 0))))
    if len(h.solids()) != 1:
        raise RuntimeError(f'rocker stand after the LED hole: {len(h.solids())} solids')
    hw, chosen = [], []
    from shapely.geometry import Point
    pb = K['px_base']
    for qx, qy in acc_pilots:                                             # the deck's own pilots under the base, clear of the panel and gussets
        if (pb + K['sel_t'] + 6.0 < qx < pb + bd - 6.0 and py - bw / 2 + K['sel_gusset'] + 4.5 < qy < py + bw / 2 - K['sel_gusset'] - 4.5
                and plan.buffer(-CB_HEAD[0] / 2 - 1.0).contains(Point(qx, qy))):   # Dec 4: inside the cut-back base, its counterbore whole
            chosen.append((qx, qy))
    chosen = [(u, v) for _, _, u, v in _spread([(qx - pb, qy - py, qx, qy) for qx, qy in chosen], 3, min_gap=15.0)]
    if len(chosen) < 2:
        raise RuntimeError(f'rocker stand: {len(chosen)} deck pilots under its base')
    for qx, qy in chosen:
        h = h - W.cyl(M3_CLR / 2, K['base_t'] + 0.2, (qx, qy, Z_DECK + K['base_t'] / 2)) - W.cyl(CB_HEAD[0] / 2, CB_HEAD[1] + 0.1, (qx, qy, zb - CB_HEAD[1] / 2 + 0.05))
        hw.append(H.pan((qx, qy, zb - CB_HEAD[1]), (0, 0, -1), 12.0, 'bolt_rocker_deck'))
    vendor = {'switch_main': (REF_E / 'switch.step', rocker_T())}
    return {'housing_switch': h}, dict(rocker_receptacles(), **led_parts()), vendor, hw


def build(acc_points, floor2_heads=(), floor2_ok=None, grid2=()):
    """(bought, printed, vendor, hw, floor-2 pilots). acc_points: chassis_mid g['accessory_pts'] (per deck piece: pilots, ties);
    floor2_ok(x, y): where floor 2 may take a hold-down screw (upper.py: off the computer, the riser); grid2: the floor's grid pilots (Dec 3:
    floor 2's trays screw into them only)"""
    pilots1 = [p for v in acc_points.values() for p in v['pilots']]
    ties1 = [t for v in acc_points.values() for t in v['ties']]
    bought, printed, vendor, hw, pil2 = {}, {}, {}, [], []
    for name, blk in BLOCKS.items():
        others = [k for k in BLOCKS if k != name and BLOCKS[k][0] == blk[0]]
        clear = TAB_R + 1.0

        def ok(px, py, others=others, fl=blk[0]):
            if any(near_block(k, px, py, clear) for k in others):
                return False
            if fl == 2:
                if carrier_near(px, py, clear) or any(math.hypot(px - hx, py - hy) < 8.0 for hx, hy in floor2_heads):
                    return False
                return floor2_ok is None or floor2_ok(px, py)
            return True
        if name in VENDOR_BLOCKS:                                          # Dec 3: the real model instead of its box
            vendor[name] = vendor_block(name)
        elif name in CONV_DETAIL:                                          # Dec 3, later: the converters' detail and leads
            bought.update(conv_parts(name))
        else:
            bought[name] = body(name)
        if name in TIED:
            continue
        cr, h, p = cradle(name, pilots1, floor2_heads if blk[0] == 2 else (), ok, ties1, grid2)
        printed[f'bracket_{name}'] = cr
        hw += h
        pil2 += p
    bought['servo_adapter'] = servo_adapter_body()                         # v18: on the arm's WaveShare plate, no holder
    p_, b_, v_, h_ = rocker(pilots1)                                       # Dec 4: the main switch's stand on the deck
    printed.update(p_)
    bought.update(b_)
    vendor.update(v_)
    hw += h_
    others2 = [k for k in BLOCKS if BLOCKS[k][0] == 2]

    def ok_carrier(px, py):
        if any(near_block(k, px, py, TAB_R + 1.0) for k in others2) or any(math.hypot(px - hx, py - hy) < 8.0 for hx, hy in floor2_heads):
            return False
        # v18 Dec 6: off the floor-2 holders' own tab pilots too (the carrier at (45, -80) took the lidar adapter's tab pilot at (30, -130))
        if any(math.hypot(px - qx, py - qy) < 2 * TAB_R + 1.0 for qx, qy in pil2):
            return False
        return floor2_ok is None or floor2_ok(px, py)
    tr, v, h, p = carrier(floor2_heads, grid2, ok_carrier)
    printed.update(tr)
    vendor.update(v)
    hw += h
    pil2 += p
    return bought, printed, vendor, hw, pil2


# ---- ports for harness.py: (block, where, conn, note). where: ('end', s, v, dz) on the L end s (+1 / -1), v across, dz over the body's
# mid-height, the plug out along the axis; ('top', u, v) on the top face, plug up; ('side', s, u, dz) on the W side s, plug out across.
# All ASSUMED (terminal layout per block class, VERIFY on the parts bought).
BLOCK_PORTS = {}                                                       # Dec 11: the XT30 block's ports (blk_*) gone with it (WAGOs, not drawn)
for _c in ('12v', '19v'):                                              # Dec 3: no 5 V converter. Dec 4 (Fernando: trim the pigtails, crimp
    BLOCK_PORTS[f'c{_c}_in'] = (f'conv_{_c}', ('lead', 'in'), 'pigtail', 'input pair (red +, black -: ASSUMED): the converter\'s own '   # XT30s):
                                'pigtail, trimmed, to the 6S bus (Dec 11: WAGOs, not drawn)')   # the ports are the drawn pigtail stubs' ends;
    BLOCK_PORTS[f'c{_c}_out'] = (f'conv_{_c}', ('lead', 'out'), 'pigtail', 'output pair (yellow +, black -: ASSUMED): the pigtail, '   # the leads
                                 'trimmed, an inline XT30 pair (floor 2 lifts off), on up to the INA3221')   # go on from there
SA_PORTS = dict(sa_usb=('USB-C', 'servo bus adapter USB-C (to the hub), at its -y end (v18: on the arm\'s WaveShare plate)'),
                sa_dc=('DC5521', 'servo bus adapter DC in (DC5521, 12 V), at its +y end (VERIFY)'))
# Dec 4: the INA226 board's two Ø4 pads near its ends (wires from above), its 6-pin header in the middle (a Dupont 1 x 6 housing)
BLOCK_PORTS['cs_in'] = ('current_sensor', ('top', -14.0, 0.0), 'pad', 'IN+ pad (from the rocker through the fuse; VERIFY its place)')
BLOCK_PORTS['cs_out'] = ('current_sensor', ('top', 14.0, 0.0), 'pad', 'IN- pad (to the 6S bus: WAGOs, not drawn, Dec 11)')
BLOCK_PORTS['cs_sig'] = ('current_sensor', ('top', 0.0, 11.0), 'Dupont1x6', 'its 6-pin header: VS, GND, SCL, SDA (+ ALERT, VBS) to J21 (VERIFY)')
# Dec 4 (Fernando: the INA3221's wires soldered to its pads): the CJMCU-3221's CH1-3 pad pairs along one long edge (photo: IN+ / IN- per
# channel, 2.54 apart within a pair) and its I2C row (VS, SCL, SDA, GND) along the short edge; the wires leave the pads upward
for _ch, _u in ((1, -10.0), (2, 0.0), (3, 10.0)):
    BLOCK_PORTS[f'ina3221_{_ch}_in'] = ('ina3221', ('top', _u - 1.27, -9.0), 'solder', f'CH{_ch} IN+ pad (from the converter)')
    BLOCK_PORTS[f'ina3221_{_ch}_out'] = ('ina3221', ('top', _u + 1.27, -9.0), 'solder', f'CH{_ch} IN- pad (to the load)')
BLOCK_PORTS['ina3221_i2c'] = ('ina3221', ('top', -13.0, 3.0), 'solder', 'VS 3V3, GND, SDA, SCL row (address 0x40), soldered')
# the hub (TBD, Fernando: the box is fine for now): two USB-A side by side need 2 x 16 + a gap, more than its 28 wide end: the downstream
# ports along its +W side, 22 apart
BLOCK_PORTS['hub_up'] = ('usb_hub', ('side', -1, -20.0, 0.0), 'USB-C', "upstream, to the computer's USB-C")
BLOCK_PORTS['hub_d1'] = ('usb_hub', ('side', 1, 11.0, 0.0), 'USB-A', 'downstream 1 (the servo bus adapter)')
BLOCK_PORTS['hub_d2'] = ('usb_hub', ('side', 1, 33.0, 0.0), 'USB-A', 'downstream 2 (spare)')
BLOCK_PORTS['hub_pwr'] = ('usb_hub', ('end', -1, 0.0, 0.0), 'XH2', '5 V in (powered hub)')
BLOCK_PORTS['lidar_ad_in'] = ('lidar_adapter', ('end', 1, 0.0, 0.0), 'XH5', "the A2's own lead in (its XH2.54-5P plug)")
BLOCK_PORTS['lidar_ad_usb'] = ('lidar_adapter', ('end', -1, -6.0, 0.0), 'micro-B', 'micro-USB out (to the computer)')

# the carrier's connectors (pcb/v1 placement study, board coordinates of each housing's centre; vertical JST XH: plugs from the top).
# Nov 18: no J5 (the ELRS receiver plugs into it, on the board) and no J14 (the buzzer is soldered on); J20, J15 moved left. Then (the
# 102 x 62 board, corner holes) read from pcb/v1/omni_carrier.kicad_pcb: each footprint's courtyard centre
# Nov 19 (pcb/v1): no J1 (pack sense: the INA226 on the pack's high side reads it), the bottom row J6, J10, J12, J21, J13 from x 7,
# J19 an XH5
CARRIER_CONN = {'J3': (25.3, 3.9), 'J4': (11.2, 3.9), 'J6': (11.2, 58.1), 'J10': (20.3, 58.1),
                'J12': (31.9, 58.1), 'J13': (60.1, 58.1), 'J15': (53.5, 3.9), 'J20': (40.7, 3.9), 'J21': (46.0, 58.1),
                'J11': (91.4, 9.7), 'J16': (91.4, 29.4), 'J17': (91.4, 49.1), 'J18': (3.9, 42.2), 'J19': (66.0, 49.1)}
CARRIER_CONN_ALONG_Y = ('J11', 'J16', 'J17', 'J18')                   # their contacts run along board y (rot 90); the rest along x
XH_TOP = 7.0                                                           # a vertical XH header's top over the board


def board_top():
    return Z_FLOOR2 + 3.0 + CARRIER_STANDOFF + 1.6


def block_point(name, where):
    """(p, d) in the robot frame of a port on a block"""
    fl, x, y, ang, (L, Wd, Hh), ears, _ = BLOCKS[name]
    c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    ax, pp = np.array([c, s, 0.0]), np.array([-s, c, 0.0])
    z0 = deck_z(fl) + plate(name)
    o = np.array([x, y, z0 + Hh / 2])
    kind = where[0]
    if kind == 'lead':                                                 # Dec 3: the end of a converter's drawn lead pair
        e, n = conv_lead_end(name, where[1])
        return e, n
    if fl == 0:                                                        # v18: no ports but the converters' leads under the deck
        raise ValueError(f'{name}: only lead ports under the deck')
    if kind == 'end':
        _, sg, v, dz = where
        return o + ax * sg * L / 2 + pp * v + np.array([0, 0, dz]), ax * sg
    if kind == 'top':
        _, u, v = where
        return o + ax * u + pp * v + np.array([0, 0, Hh / 2]), np.array([0.0, 0.0, 1.0])
    _, sg, u, dz = where
    return o + ax * u + pp * sg * Wd / 2 + np.array([0, 0, dz]), pp * sg


def ports():
    """{name: (p, d, device, conn, note)} of every electrical.py port (blocks, carrier connectors, the Teensy's USB)"""
    out = {}
    for k, (blk, where, conn, note) in BLOCK_PORTS.items():
        p, d = block_point(blk, where)
        out[k] = (p, d, blk, conn, note)
    for k, (p, d) in servo_adapter_ports().items():                        # v18: on the arm's WaveShare plate
        out[k] = (p, d, 'servo_adapter', *SA_PORTS[k])
    zt = board_top() + XH_TOP
    for ref, (bx, by) in CARRIER_CONN.items():
        px, py, _ = board_to_robot(bx, by)
        out[f'carrier_{ref}'] = (np.array([px, py, zt]), np.array([0.0, 0.0, 1.0]), 'carrier', 'XH', f'carrier {ref} (vertical JST XH)')
    tx, ty = TEENSY_PAD1                                                   # the Teensy's micro-B at its USB end (its model's x min -31.73)
    px, py, _ = board_to_robot(tx + 29.21 - 31.73, ty - 7.62)
    out['teensy_usb'] = (np.array([px, py, board_top() + SOCKET_H + TEENSY_HEADER + 1.6 + 1.5]), np.array([-1.0, 0.0, 0.0]), 'carrier',
                         'micro-B', 'Teensy 4.1 USB')
    return out


def report():
    out = {}
    for name, blk in BLOCKS.items():
        fl, x, y, ang, size, ears, what = blk
        out[name] = dict(floor=fl, centre=[x, y], angle=ang, size=size, ears=ears, what=what)
    out['carrier'] = dict(floor=2, corner=list(CARRIER_AT), size=list(CARRIER_SIZE), standoff=CARRIER_STANDOFF, model='pcb/v1 KiCad STEP')
    return out
