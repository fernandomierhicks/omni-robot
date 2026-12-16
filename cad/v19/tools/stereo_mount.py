"""SUPERSEDED IN PART (Dec 15, round 2 of the D435 tilt): the boards' plates, posts and feet are now part of the tower's body (riser_arm,
d435_tilt.py; Fernando: "Stereo cameras moutns need to be extra sturdy, ideally same part as the arm riser"), the pupils moved to (208, +-77,
226). This file still owns the pair's pose (PUPIL, PITCH), the camera envelope (CAM, cameras()) and the leads (leads()), which d435_tilt.py
imports; the separate holders (holder(), bracket_stereo_L/_R, its build / export / check) are the first round's and are not printed.

cad/v19 (Dec 15): two Arducam OV9281 global-shutter USB cameras as a forward stereo pair, on two holders that screw into floor 2's grid
(Fernando, Dec 15: "Add two stereo cameras Arducam 120fps Monochrome Global Shutter USB Camera Module, 800P ... 130°D ... Find where and how to
place them on cad ... Ideally top decks stay the same ... and I only need to print the arm mount").

Nothing printed changes: the tower (riser_arm), the D435's bracket, floor 2 and the frozen lower deck and fins are v18's as printed. Each camera
sits on its own holder beside the tower, the pair's pupils at (206, +-77, 223) mm, looking 10 deg down: a 154 mm baseline (the narrowest the
D435 and its plug allow between the boards; simulation/v14 stereo: narrower is better within 2 m, 0.136-0.154 about the same), 30 mm over the
D435's top and 22 mm under the stowed arm's lowest point at that x. Placement study and the sim: simulation/v14 stereo/README.md.

    bracket_stereo_L / _R   one printed part each (mirror images): a 6.5 mm plate behind the board (a 30 x 30 x 2.5 pocket for the board's
                            back parts, a 24 x 16 window for its plug and trigger wires, four M2 through holes with M2 nuts in hex recesses on
                            the back), an 8 mm post outboard of the board (|y| 97..105) and a 4 mm foot on floor 2 with two M3 x 12 pan heads
                            into the floor's Ø2.9 grid pilots (170, +-90) and (170, +-100). It prints on its outer face (the post's face at
                            |y| 105 on the bed): the plate stands as a wall (no overhang), the M2 holes lie in the layers (hence the nuts).
    The camera              ENVELOPE from the listing (38 x 38 board, M12 lens, 130 deg D / 110 H / 90 V): board 38 x 38 x 1.6, holes at
                            +-17 (34 x 34, M2 assumed), lens holder 20 x 20 x 10.5, lens Ø14 x 11, the plug's keep-out behind the window: all
                            ASSUMED, VERIFY on the boards before printing (hole pitch and size, where the USB plug is and which way it points).
    Leads                   (Dec 15, the tilt round: leads()) each camera's USB plug and lead and a 2-pin trigger plug; the USB leads run down
                            behind the holders and back to the tower's rear (left on floor 2, right on the D435's lead over the tray
                            carrier); one trigger wire joins both boards across behind the tower. d435_tilt.py checks them.
    Order                   board onto its holder (4 x M2 x 8 from the front, nuts behind), the holder onto floor 2 (2 x M3 x 12), then the
                            plug. The holders cover the tie pairs at (175, +-100).

Run: python stereo_mount.py [build | export | check | all]   (check reads step_export/upper's STEPs: v18's, copied)
Writes: step_export/stereo/parts/bracket_stereo_L.step, _R.step (print), step_export/stereo/stereo_on_floor2.step (holders, cameras, screws,
floor 2, the tower, the D435 and its bracket, the arm at its taught stow, for context), validation/stereo/checks.json
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
import build123d as b
from shapely.geometry import MultiPoint, Point, Polygon, box as sbox
from shapely import union_all

sys.path.insert(0, str(Path(__file__).parent))
import upper as U                                                     # noqa: E402
import hardware as H                                                  # noqa: E402
import pod as P                                                       # noqa: E402
import wheel_motor as W                                               # noqa: E402
import print_beds as PB                                               # noqa: E402
import arm_tower as AT                                                # noqa: E402
from palette import colour                                            # noqa: E402
from dims import M3_CLR                                               # noqa: E402
from step_colour import write_part, write_step                       # noqa: E402

OUT = W.ROOT / 'step_export' / 'stereo'
VAL = W.ROOT / 'validation' / 'stereo'

# ---- the pair (robot frame, mm; simulation/v14 stereo pair.StereoMount is the same pose in metres)
PUPIL = (208.0, 77.0, 226.0)                                          # the left camera's entrance pupil (the right's: y mirrored); Dec 15
                                                                      # round 2: 2 mm forward, 3 up (was (206, 77, 223); Fernando: "can go a
                                                                      # litle higher"): the boards stand on the tilt's tower (d435_tilt.py), the
                                                                      # left one 1.5 ahead of the tilt servo's cage
PITCH = 10.0                                                          # deg, down
# ---- the Arducam OV9281 UVC module, in its own frame (X along the view, Y to the camera's left = robot y, Z up; origin at the pupil):
# ASSUMED from the listing and the usual Arducam 38 x 38 UVC boards, VERIFY
CAM = dict(board=38.0, pcb=1.6, back=-21.0, holes=17.0, hole_d=2.2, holder=(20.0, 10.5), lens=(14.0, 11.0),
           plug=dict(y=(-5.0, 5.0), z=(-12.0, -4.0), x0=-45.0))       # the plug + lead keep-out behind the board, out through the window
FOV = (93.7, 67.4)                                                    # deg, H x V of the 1280 x 800 image (pair.ArducamConfig: f 600 px)
# ---- the holder
HB = dict(plate_t=6.5, pocket=(30.0, 2.5), window=dict(y=(-12.0, 12.0), z=(-12.0, 4.0)), m2_clr=2.4, nut_af=4.4, nut_depth=2.0,
          post_y=(97.0, 105.0), post_x=(176.0, 188.0), foot_t=4.0, foot_r=5.5, r_max=216.0,
          pilots=((170.0, 90.0), (170.0, 100.0)), floor_screw_l=12.0, m2_l=8.0,
          foot_x0=165.5)                                              # the foot's back edge: 0.5 off the tray carrier (x 165, right side)
Z0 = U.Z_TOP                                                          # floor 2's top (186.5)


def loc(side):
    """the camera frame of side +1 (left, +y) or -1 (right) in the robot frame"""
    return b.Location((PUPIL[0], side * PUPIL[1], PUPIL[2]), (0, 1, 0), PITCH)


def R_cam():
    c, s = math.cos(math.radians(PITCH)), math.sin(math.radians(PITCH))
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])     # columns: the camera's X, Y, Z in the robot frame


def to_robot(p, side):
    return np.array([PUPIL[0], side * PUPIL[1], PUPIL[2]]) + R_cam() @ np.asarray(p, float)


def cbox(x0, x1, y0, y1, z0, z1):
    """a box in the camera frame (left camera's frame; mirrored with the part for the right)"""
    return P.box(x0, x1, y0, y1, z0, z1)


def camera_local():
    """{name: solid} of the camera in its own frame"""
    h = CAM['board'] / 2
    x0, x1 = CAM['back'], CAM['back'] + CAM['pcb']
    pcb = cbox(x0, x1, -h, h, -h, h)
    for sy in (-1, 1):
        for sz in (-1, 1):
            pcb = pcb - b.Solid.make_cylinder(CAM['hole_d'] / 2, CAM['pcb'] + 0.2,
                                              b.Plane(origin=(x0 - 0.1, sy * CAM['holes'], sz * CAM['holes']), z_dir=(1, 0, 0)))
    hw_, hl = CAM['holder']
    holder = cbox(x1, x1 + hl, -hw_ / 2, hw_ / 2, -hw_ / 2, hw_ / 2)
    ld, ll = CAM['lens']
    lens = b.Solid.make_cylinder(ld / 2, ll, b.Plane(origin=(x1 + hl, 0, 0), z_dir=(1, 0, 0)))
    return dict(pcb=pcb, holder=holder, lens=lens)                    # v19 Dec 15: the plug keep-out became the plugs and leads (leads())


def plate_local():
    """the plate in the camera frame, and the M2 screws' (point, axis) there"""
    h = CAM['board'] / 2
    xb = CAM['back']
    t = HB['plate_t']
    y_out = HB['post_y'][1] - PUPIL[1]                                # the plate runs out to the post's outer face
    pl = cbox(xb - t, xb, -h, y_out, -h, h)
    pk, pd = HB['pocket']
    pl = pl - cbox(xb - pd, xb + 0.1, -pk / 2, pk / 2, -pk / 2, pk / 2)
    w = HB['window']
    pl = pl - cbox(xb - t - 0.1, xb + 0.1, *w['y'], *w['z'])
    screws = []
    r_nut = HB['nut_af'] / math.sqrt(3)
    for sy in (-1, 1):
        for sz in (-1, 1):
            y, z = sy * CAM['holes'], sz * CAM['holes']
            pl = pl - b.Solid.make_cylinder(HB['m2_clr'] / 2, t + 0.2, b.Plane(origin=(xb - t - 0.1, y, z), z_dir=(1, 0, 0)))
            nut = b.extrude(b.Plane(origin=(xb - t - 0.1, y, z), z_dir=(1, 0, 0)) * b.RegularPolygon(r_nut, 6), amount=HB['nut_depth'] + 0.1)
            pl = pl - nut
            screws.append(((xb + CAM['pcb'], y, z), (-1.0, 0.0, 0.0)))   # head on the board's front, shank back through plate and nut
    return pl, screws


def post_and_foot():
    """the post (an xz profile between the plate and the floor, |y| post_y) and the foot, robot frame, left side"""
    xb, t, h = CAM['back'], HB['plate_t'], CAM['board'] / 2
    corners = [to_robot((x, 0, z), 1)[[0, 2]] for x in (xb - t, xb) for z in (-h, h)]
    prof = MultiPoint([tuple(c) for c in corners] + [(HB['post_x'][0], Z0), (HB['post_x'][1], Z0)]).convex_hull
    y0, y1 = HB['post_y']
    post = b.extrude(b.Plane.XZ * b.Polygon(*[(x, z) for x, z in list(prof.exterior.coords)[:-1]], align=None), amount=y1 - y0)
    post = post.moved(b.Location((0, y0 - post.bounding_box().min.Y, 0)))   # y0..y1 (whichever way the face's normal pointed)
    foot = union_all([Point(p).buffer(HB['foot_r'], 32) for p in HB['pilots']] + [sbox(HB['post_x'][0], y0, HB['post_x'][1], y1)]).convex_hull
    foot = foot.intersection(Point(0, 0).buffer(HB['r_max'], 128)).intersection(sbox(HB['foot_x0'], -1e3, 1e3, y1))
    return post, U.prism(foot, Z0, Z0 + HB['foot_t']), foot


def label(text, side):
    """engraved 0.7 deep in the outer face (|y| post_y[1]; on the bed when printed), reading right way round from outside"""
    y = side * (HB['post_y'][1] - 0.6)
    pl = b.Plane(origin=(178.0, y, 197.0), x_dir=(-side, 0, 0), z_dir=(0, side, 0))
    return b.extrude(pl * b.Text(text, 5.0, align=(b.Align.CENTER, b.Align.CENTER)), amount=1.0)


def holder(side=1):
    pl, m2 = plate_local()
    post, foot, plan = post_and_foot()
    part = pl.moved(loc(1)) + post + foot
    for x, y in HB['pilots']:
        part = part - W.cyl(M3_CLR / 2, HB['foot_t'] + 0.4, (x, y, Z0 + HB['foot_t'] / 2))
    hw = [H.pan(to_robot(p, 1), tuple(R_cam() @ np.asarray(d)), HB['m2_l'], 'bolt_stereo_board', size=2.0) for p, d in m2]
    hw += [H.pan((x, y, Z0 + HB['foot_t']), (0, 0, -1), HB['floor_screw_l'], 'bolt_stereo_floor') for x, y in HB['pilots']]
    if side < 0:
        part = part.mirror(b.Plane.XZ)
        hw = [dict(r, p=(r['p'][0], -r['p'][1], r['p'][2]), d=(r['d'][0], -r['d'][1], r['d'][2])) for r in hw]
    part = part - label('SL' if side > 0 else 'SR', side)
    return part, hw, plan


def cameras():
    out = {}
    for s, tag in ((1, 'L'), (-1, 'R')):
        for k, sol in camera_local().items():
            o = sol.moved(loc(1))
            out[f'{"plug" if k == "plug" else "cam"}_stereo_{tag}_{k}'] = o if s > 0 else o.mirror(b.Plane.XZ)
    return out


# ---- leads (v19 Dec 15, the D435 tilt round): each camera's USB plug and lead, and the trigger wire the two boards share --------------------
# The B0332 board (Arducam's listing: 38 x 38, holes for 34 x 34 / 28 x 28 mounts, "reserved external trigger ports") has no published
# drawing found: the plug's and the trigger pins' places are ASSUMED (VERIFY on the boards). The USB plug: 10 x 8 x 12 behind the board's
# back, its lead Ø4 straight on 6 mm, then down behind the holder (x 170). Left (Dec 15 round 2): back over the tilt servo's cage, down
# behind it at x 121 to floor 2 at y 80 and back along it to the tower's rear (x 102), tied at floor 2's pair (105, 80). Right: the tray carrier and its board fill the floor there, so the lead lies on the D435's
# (d435_tilt.D435_RUN: y -78, then -72.5 behind x 150, z 197.6) back to x 102, tied to it (a long tie through floor 2's pair (150, -75)
# reaches the bundle 10 mm up). The trigger: a 2-core Ø2.5 lead from a 2-pin plug (4 x 4 x 8, inboard of the USB plug in the window),
# riding on the USB lead, then down behind the tower and across it at x 97 on floor 2 (the pair (100, 45) holds it) to the other camera:
# one wire joins both boards' trigger inputs (who drives it, the Teensy or one board's strobe, is open: VERIFY the board's trigger pins)
LEADS = dict(usb_d=4.0, trig_d=2.5, usb_plug=(-33.0, -5.0, 5.0, -12.0, -4.0), trig_plug=(-29.0, -11.5, -7.5, -10.0, -6.0),
             drop_x=170.0, run_y=80.0, cross_x=97.0, end_x=102.0)


def _chain(pts, r):
    out = None
    for p0, p1 in zip(pts[:-1], pts[1:]):
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        L = float(np.linalg.norm(p1 - p0))
        if L < 1e-6:
            continue
        seg = b.Solid.make_cylinder(r, L, b.Plane(origin=tuple(p0), z_dir=tuple((p1 - p0) / L))) + b.Solid.make_sphere(r).moved(b.Location(tuple(p1)))
        out = seg if out is None else out + seg
    return out


def lead_routes(side):
    """(usb route, trigger route to the cross-over at y 0) for side +1 (left) / -1 (right), robot frame"""
    L = LEADS
    ru, rt = L['usb_d'] / 2, L['trig_d'] / 2
    x0, y0, y1, z0, z1 = L['usb_plug']
    tx0, ty0, ty1, tz0, tz1 = L['trig_plug']
    s = side
    m = (lambda p: (p[0], s * p[1], p[2]))                               # the left camera's frame points, mirrored for the right
    a, a1 = m(to_robot((x0, 0.0, (z0 + z1) / 2), 1)), m(to_robot((x0 - 6.0, 0.0, (z0 + z1) / 2), 1))
    t0 = m(to_robot((tx0, (ty0 + ty1) / 2, (tz0 + tz1) / 2), 1))
    t1 = m(to_robot((tx0 - 4.0, (ty0 + ty1) / 2, (tz0 + tz1) / 2), 1))
    xd, xt = L['drop_x'], L['drop_x'] + ru + rt + 0.3                     # the drop: the trigger in front of the USB lead
    zc = Z0 + rt + 0.3                                                   # the trigger's cross-over, on floor 2
    if s > 0:
        # Dec 15 round 2: the tilt servo's cage fills the floor behind the left board (x 125..178, y 56..97): the lead goes back over its
        # open top (z 222, the servo drops in with the lead lifted aside), down behind it at x 121, then along y 80 to the tower's rear
        yr = L['run_y']
        zf = Z0 + ru + 0.3
        zt = zf + ru + rt + 0.2
        zo = 222.0                                                     # over the cage (its top z 212.8)
        usb = [a, a1, (128.0, yr, zo), (121.0, yr, zo - 7.0), (121.0, yr, zf + 6.0), (115.0, yr, zf), (L['end_x'], yr, zf)]
        trig = [t0, t1, (128.0, yr, zo + ru + rt + 0.2), (117.5, yr, zo - 7.0), (117.5, yr, zt + 6.0), (111.5, yr, zt),
                (L['end_x'] + 3.0, yr, zt), (L['cross_x'], yr - 6.0, zc), (L['cross_x'], 0.0, zc)]
    else:
        import d435_tilt as DT
        zl = DT.D435_RUN_Z + DT.D.PLUG['lead_d'] / 2 + ru + 0.2           # on the D435's lead
        zt = zl + ru + rt + 0.2
        run = DT.D435_RUN                                                # [(x, y)] from x 152 back to x 102
        usb = [a, a1, (xd, run[0][1], a1[2] - 4.0), (xd, run[0][1], zl + 4.0), (xd - 4.0, run[0][1], zl)] + [(x, y, zl) for x, y in run]
        trig = [t0, t1, (xt, run[0][1], t1[2] - 4.0), (xt, run[0][1], zt + 4.0), (xt - 6.0, run[0][1], zt)] + \
               [(x, y, zt) for x, y in run[:-1]] + [(L['cross_x'], run[-1][1], zt), (L['cross_x'], run[-1][1] + 8.5, zc + 3.0),
                                                    (L['cross_x'], run[-1][1] + 12.5, zc), (L['cross_x'], 0.0, zc)]
    return usb, trig


def leads():
    """{name: solid}: the USB plugs and leads, the trigger plugs and the one trigger wire (both halves meet at y 0)"""
    L = LEADS
    out = {}
    for side, tag in ((1, 'L'), (-1, 'R')):
        x0, y0, y1, z0, z1 = L['usb_plug']
        plug = cbox(x0, CAM['back'], y0, y1, z0, z1).moved(loc(1))
        tx0, ty0, ty1, tz0, tz1 = L['trig_plug']
        tp = cbox(tx0, CAM['back'], ty0, ty1, tz0, tz1).moved(loc(1))
        usb, trig = lead_routes(side)
        if side < 0:
            plug, tp = plug.mirror(b.Plane.XZ), tp.mirror(b.Plane.XZ)
        out[f'plug_stereo_{tag}'] = plug
        out[f'plug_stereo_trigger_{tag}'] = tp
        out[f'lead_stereo_{tag}'] = _chain(usb, L['usb_d'] / 2)
        out[f'trigger_stereo_{tag}'] = _chain(trig, L['trig_d'] / 2)
    return out


def build():
    printed, hw = {}, []
    for s, tag in ((1, 'L'), (-1, 'R')):
        part, h, plan = holder(s)
        printed[f'bracket_stereo_{tag}'] = part
        hw += h
    info = dict(pupils_mm=[list(PUPIL), [PUPIL[0], -PUPIL[1], PUPIL[2]]], baseline_mm=2 * PUPIL[1], pitch_down_deg=PITCH,
                floor_pilots=[list(p) for p in HB['pilots']] + [[x, -y] for x, y in HB['pilots']], foot_plan_mm=[round(v, 1) for v in plan.bounds])
    return printed, cameras(), hw, info


# ---- checks ------------------------------------------------------------------------------------------------------------------------------
POSES = ('stow', 'taught_stow', 'high', 'predrop', 'drop')            # the layout's named poses (omni_arm config) and the stow taught on the
TAUGHT_STOW_DEG = (90.2, -99.9, 80.4, 78.0, 96.4, -3.9)               # robot (Dec 14, ~/.omni/arm_named_poses.json: the one it uses); no sweep


def neighbours():
    """upper's exported parts near the pair (v18's as printed, copied into step_export/upper)"""
    out = {}
    for f in sorted((U.OUT / 'parts').glob('*.step')):
        s = b.import_step(str(f))
        bb = s.bounding_box()
        if bb.max.X < 120 or bb.min.Z > 260 or bb.max.Z < 170:
            continue
        out[f.stem] = s
    return out


def common(a, c):
    r = a & c
    return 0.0 if r is None else r.volume


def gap(a, c):
    try:
        return round(float(a.distance_to(c)), 2)
    except Exception:                                                  # noqa: BLE001
        return None


def mesh_safe(solids):
    """d435_riser.mesh_of, skipping any solid OCC cannot tessellate (counted)"""
    import d435_riser as D
    ok, bad = [], 0
    for s in solids:
        for q in (s.solids() or [s]):
            try:
                q.tessellate(0.3, 0.3)
                ok.append(q)
            except Exception:                                          # noqa: BLE001
                bad += 1
    return D.mesh_of(ok), bad


def robot_r(s):
    v, _ = s.tessellate(0.2, 0.3)
    return max(math.hypot(q.X, q.Y) for q in v)


def check(printed, cams, hw, info):
    import d435_riser as D
    mount = AT.build_mount()
    d435 = dict(d435=mount['camera'], plug_d435=mount['plug'], lead_d435=mount['lead'], bracket_d435_riser=mount['cradle'])
    nb = neighbours()
    items = dict(printed, **cams)
    screws = {f"{r['name']}_{n}": H.solid(r) for n, r in enumerate(hw)}
    clashes, gaps = [], {}
    for k, s in dict(items, **screws).items():
        for kn, sn in dict(nb, **d435).items():
            if k.startswith('bolt_stereo_floor') and kn.startswith('floor2_'):
                continue                                              # threads into floor 2 by design
            v = common(s, sn)
            if v > 0.01:
                clashes.append([k, kn, round(v, 2)])
    for k in printed:
        for kn in ('riser_arm', 'bracket_d435_riser', 'tray_carrier'):
            if kn in nb:
                gaps[f'{k}~{kn}'] = gap(printed[k], nb[kn])
        for kn in ('d435', 'plug_d435', 'lead_d435'):
            gaps[f'{k}~{kn}'] = gap(printed[k], d435[kn])
    for k in [c for c in cams if c.endswith('_pcb')]:
        gaps[f'{k}~plug_d435'] = gap(cams[k], d435['plug_d435'])
    # the arm at its named poses
    arm = {}
    for pose in POSES:
        if pose == 'taught_stow':
            import arm_pose as SS
            kin = SS.ArmKinematics(SS.ArmConfig())
            q = np.radians(TAUGHT_STOW_DEG)
            parts = {f'arm_{n:02d}_{prod.replace("SO-101_", "")}': (U.REF_PARTS / f'{prod}.step', T)
                     for n, (prod, T) in enumerate(SS.part_poses(kin, q))}
        else:
            parts, q = U.arm_parts_at(pose)
        solids = U.load_vendor(parts)
        worst = None
        for k, s in items.items():
            for ka, sa in solids.items():
                v = common(s, sa)
                if v > 0.01:
                    clashes.append([k, f'{ka}@{pose}', round(v, 2)])
                g = gap(s, sa)
                if g is not None and (worst is None or g < worst[0]):
                    worst = (g, k, ka)
        arm[pose] = dict(q=[round(float(v), 3) for v in q], min_gap_mm=worst[0], between=list(worst[1:]))
        if pose == 'taught_stow':
            stow = solids
    # within: each holder against its camera (the board seats on the plate: contact only) and the screws in their holes
    inner = []
    for tag in 'LR':
        for kc in [c for c in cams if f'_{tag}_' in c]:
            v = common(printed[f'bracket_stereo_{tag}'], cams[kc])
            if v > 0.01:
                inner.append([f'bracket_stereo_{tag}', kc, round(v, 2)])
    for k, s in screws.items():
        v = common(s, printed['bracket_stereo_L']) + common(s, printed['bracket_stereo_R'])
        if v > 0.01:
            inner.append([k, 'bracket_stereo', round(v, 2)])
    r_max = {k: round(robot_r(s), 1) for k, s in items.items()}
    beds = {k: PB.bed_fit(s, '-y' if k.endswith('_L') else '+y') for k, s in printed.items()}
    # views: the pair's fields against the robot (holders, cameras, tower, D435, the stowed arm), and the D435's against the new parts
    try:
        world = list(nb.values()) + list(d435.values()) + list(items.values()) + list(stow.values())
        mesh, skipped = mesh_safe([s for s in world if s is not None])
        views = dict(solids_not_meshed=skipped)
        for tag, side in (('L', 1), ('R', -1)):
            lens = to_robot((CAM['back'] + CAM['pcb'] + sum(CAM['holder'][1:]) + CAM['lens'][1] + 0.5, 0, 0), side)   # just ahead of the glass
            t = D.first_hits(lens, PITCH, 0.0, (61, 41), mesh, fov=FOV)
            views[f'stereo_{tag}_rays_on_robot_pct'] = round(100.0 * float(np.mean(np.isfinite(t))), 2)
        new_mesh, _ = mesh_safe(list(items.values()))
        c, tilt, roll = D.POSE
        t = D.first_hits(D.lens_of(c, tilt, roll), tilt, roll, (61, 41), new_mesh)
        views['d435_depth_rays_on_new_parts_pct'] = round(100.0 * float(np.mean(np.isfinite(t))), 2)
        t = D.first_hits(D.lens_of(c, tilt, roll), tilt, roll, (61, 41), new_mesh, fov=D.RGB_FOV)
        views['d435_rgb_rays_on_new_parts_pct'] = round(100.0 * float(np.mean(np.isfinite(t))), 2)
    except Exception as ex:                                           # noqa: BLE001
        views = dict(error=repr(ex))
    return dict(info, clashes=clashes, clashes_within=inner, gaps_mm=gaps, arm_named_poses=arm, r_max_mm=r_max,
                guard_radius_mm=229.0, beds=beds, views=views, neighbours_checked=sorted(nb) + sorted(d435),
                thread_mm=dict(floor=HB['floor_screw_l'] - HB['foot_t'], m2_through_nut=HB['m2_l'] - CAM['pcb'] - (HB['plate_t'] - HB['nut_depth'])),
                note='camera envelope ASSUMED from the listing (VERIFY hole pitch, plug position); the arm checked at its named poses only, '
                     'no sweep; the leads past the plate not drawn')


def export(printed, cams, hw):
    (OUT / 'parts').mkdir(parents=True, exist_ok=True)
    for k, s in printed.items():
        write_part(s, colour(k), OUT / 'parts' / f'{k}.step', k)
        print('wrote', OUT / 'parts' / f'{k}.step', flush=True)
    pcb, dark, metal = (0.1, 0.45, 0.2), (0.12, 0.12, 0.12), (0.75, 0.75, 0.78)
    parts = {k: (s, colour(k)) for k, s in printed.items()}
    for k, s in cams.items():
        parts[k] = (s, pcb if k.endswith('_pcb') else dark)
    for n, r in enumerate(hw):
        parts[f"{r['name']}_{n}"] = (H.solid(r), H.MAGENTA)
    mount = AT.build_mount()
    parts['d435'] = (mount['camera'], metal)
    parts['plug_d435'] = (mount['plug'], dark)
    parts['lead_d435'] = (mount['lead'], dark)
    for f in sorted((U.OUT / 'parts').glob('*.step')):                # floor 2, the tower, the D435's bracket for context
        if f.stem.startswith(('floor2_', 'riser_arm', 'bracket_d435')):
            parts[f.stem] = (b.import_step(str(f)), colour(f.stem))
    import arm_pose as SS                                             # the arm at the stow taught on the robot
    kin = SS.ArmKinematics(SS.ArmConfig())
    arm = {f'arm_{i:02d}_{prod.replace("SO-101_", "")}': (U.REF_PARTS / f'{prod}.step', T)
           for i, (prod, T) in enumerate(SS.part_poses(kin, np.radians(TAUGHT_STOW_DEG)))}
    for k, s in U.load_vendor(arm).items():
        parts[k] = (s, (0.9, 0.9, 0.9))
    write_step(parts, OUT / 'stereo_on_floor2.step', 'stereo_on_floor2')
    print('wrote', OUT / 'stereo_on_floor2.step', flush=True)


def main(stage):
    printed, cams, hw, info = build()
    for k, s in printed.items():
        print(k, len(s.solids()), s.is_valid, round(s.volume / 1000, 1), flush=True)
    if stage in ('export', 'all'):
        export(printed, cams, hw)
    if stage in ('check', 'all'):
        rep = check(printed, cams, hw, info)
        VAL.mkdir(parents=True, exist_ok=True)
        (VAL / 'checks.json').write_text(json.dumps(rep, indent=1, default=str), encoding='utf-8')
        print(json.dumps(rep, indent=1, default=str), flush=True)


if __name__ == '__main__':
    main(sys.argv[1] if sys.argv[1:] else 'build')
