"""cad/v18 robot wiring harness (Nov 18 2026: the electrics of electrical.py, power on the first floor; v13 Nov 11 2026; ported to v15's mid deck Nov 14: harness_route's world, the motor bundle's tie on the motor
plate; PROPOSAL; nothing bought, wired or built). Inventory, power budget, the leads as solids, checks.

    python -B harness.py inventory | power | build | check | render | all      (omni-robot-sim interpreter, from tools/)

 * inventory: every electrical connection (device port -> device port, signal, connector, lead OD, bend radius, what it must survive), from
   CONNECTIONS below -> validation/harness/inventory.json + inventory.md (the README table).
 * power: a load table per rail and what each converter, fuse and wire must carry -> validation/harness/power.json + power.md.
 * build / check / render: the leads as tubes along harness_route.py's routes (validation/harness/routes.json), bends at the allowed radius,
   the mating plugs on each device (envelopes: real catalogue sizes where known, else ASSUMED), checked against every robot part (chassis,
   pods in droop / nominal / bump, upper robot, arm at stow; the arm's sweep and the pods' slide-out by harness_route.py) -> checks.json,
   pictures, step_export/harness/harness_review.step (purchased items: for review only, not a print file).
Connector, lead OD and port positions are ASSUMED unless a vendor model or the CAD shows them (marked VERIFY); nothing here is measured.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
ROOT = Path(__file__).resolve().parents[1]
VAL = ROOT / 'validation' / 'harness'
OUT = ROOT / 'step_export' / 'harness'

# ---- wire: silicone hook-up wire, fine strand (typical catalogue ODs and copper resistance; current = continuous in a bundle, conservative) ---
WIRE = {10: (5.0, 0.00328, 40.0), 12: (4.0, 0.00521, 30.0), 14: (3.3, 0.00828, 22.0), 16: (2.7, 0.0132, 15.0), 18: (2.3, 0.0209, 10.0),
        20: (1.8, 0.0333, 7.0), 22: (1.6, 0.0530, 5.0), 24: (1.3, 0.0842, 3.5), 26: (1.1, 0.134, 2.2), 28: (0.9, 0.213, 1.4)}   # AWG: OD, ohm/m, A

# ---- leads (what is routed): OD of the bundle as drawn, tightest bend (centreline radius) allowed, what is in it. All ASSUMED (VERIFY)
LEADS = {
    'motor': (8.0, 16.0, '2 x 18 AWG silicone (bus +/-) + 2 twisted pairs 26 AWG (CAN in, CAN out) in braided sleeve'),
    'motor_thin': (4.0, 8.0, "the drive's own thin wires from its XT30(2+2) through the fork's harness tunnel (pod_rx.HARNESS_GUIDE Ø5; "
                   'Fernando, Dec 3: "fits in a 4 mm hole, wago connectors on the other side"), up the service loop to the Wagos'),
    'bat': (9.0, 12.0, "the pack's own XT90 pigtail, 2 x 10 AWG (HRB 6S 3300: VERIFY connector, gauge and length)"),
    'pair12': (7.0, 14.0, '2 x 12 AWG silicone, twisted'),
    'pair18': (5.0, 10.0, '2 x 18 AWG silicone, twisted'),
    'pair20': (3.8, 8.0, '2 x 20 AWG silicone, twisted'),
    'can': (3.0, 6.0, '2 twisted pairs 26 AWG (CAN in / out; the motor bundle\'s signal branch to the carrier)'),
    'usb3': (4.6, 23.0, 'USB 3 lead (the D435 lead is drawn Ø4.5, VERIFY)'),
    'usb2': (3.8, 19.0, 'USB 2 lead'),
    'usbc': (5.0, 25.0, 'USB-C lead'),
    'hdmi': (6.0, 6.0, 'flat FPC HDMI cable (a round HDMI lead is Ø7, R 35: too stiff here), ASSUMED'),
    'lidar': (3.5, 10.0, "the A2M8's own lead to its USB adapter (VERIFY)"),
    'pair26': (2.6, 6.0, '2 x 26 AWG twisted (CAN H / L)'),
    'sig6': (4.5, 14.0, '6 x 26 AWG in a jacket: CAN H / L (a twisted pair), I2C 3V3 / GND / SDA / SCL (Nov 19: no pack sense pair)'),
    'i2c4': (4.0, 12.0, '4 x 26 AWG in a jacket (3V3, GND, SDA, SCL; or 5 V, GND, TX, RX)'),
    'imu8': (4.5, 14.0, '8 x 26 AWG in a jacket (the BNO085: J4 power + J3 data)'),
    'btn2': (3.0, 8.0, "2 x 24 AWG, jacketed (the e-stop's NC contact to the carrier)"),
    'imu': (5.0, 15.0, '10 x 26 AWG (SPI 4 + INT, RST, WAKE, BOOTN + 3V3 / GND), round jacket'),
    'multi4': (4.5, 18.0, '4 x 22 AWG in a jacket (button contacts + LED)'),
}

# ---- connectors: body across (w) x high (h) x how far the mated plug stands out of its device (L), the part, status ------------------------
def xh(n):
    return (2.5 * (n - 1) + 4.9, 5.75, 9.8)                              # JST XH, mated (reference/harness/jst_xh_catalogue_eXH.pdf: header
                                                                         # B 2.5 (n - 1) + 4.9 x 5.75, the plug's top 9.8 over the board; the
                                                                         # XHP plug itself 2.5 (n - 1) + 4.8 x 5.7 x 7.5); the wire leaves its top


CONN = {
    'XT90': ((21.0, 11.0, 46.0), 'Amass XT90 pair, mated (the pack\'s plug + the board pigtail\'s socket)', 'ASSUMED size'),
    'XT30': ((10.2, 5.2, 16.0), 'Amass XT30U', 'ASSUMED size'),
    'XT30(2+2)': ((14.0, 9.0, 20.0), 'Amass XT30(2+2)-F, the CubeMars motor-cable plug (power + CAN_H / CAN_L)', 'motor side: maker STEP; plug VERIFY'),
    'XH2': (xh(2), 'JST XH 2P', 'JST catalogue eXH'), 'XH4': (xh(4), 'JST XH 4P', 'JST catalogue eXH'),
    'XH6': (xh(6), 'JST XH 6P', 'JST catalogue eXH'), 'XH10': (xh(10), 'JST XH 10P', 'JST catalogue eXH'),
    'XH3': (xh(3), 'JST XH 3P', 'JST catalogue eXH'), 'XH5': (xh(5), 'JST XH 5P', 'JST catalogue eXH'),
    'XT60': ((15.8, 8.2, 25.0), 'Amass XT60 (the 30 A path)', 'ASSUMED size'),
    'USB-A': ((16.0, 8.5, 30.0), 'USB-A plug overmould', 'ASSUMED (layout_study.PLUGS)'),
    'USB-C': ((12.4, 6.5, 21.0), 'USB-C plug overmould', 'D435 bench cable size; others ASSUMED'),
    'micro-B': ((11.0, 7.0, 25.0), 'USB micro-B plug overmould', 'ASSUMED'),
    'HDMI-A': ((21.0, 9.0, 24.0), 'HDMI-A plug on an FPC adapter board', 'ASSUMED'),
    'DC5525': ((10.0, 10.0, 32.0), '5.5 / 2.5 mm DC barrel plug', 'M5 Ultra: VERIFY the barrel size'),
    'Dupont1x8': ((20.3, 2.5, 18.0), 'Dupont 1 x 8 housing on the BNO085 header', 'drawn by upper.py'),
    'spade': ((7.6, 5.5, 19.5), "4.8 mm fully insulated receptacles on the power rocker's tabs (drawn by electrical.rocker)", 'ASSUMED'),
    # Dec 4: the connectors of the reworked power chain and the new devices (sizes ASSUMED unless a maker's figure is given)
    'DC5521': ((10.0, 10.0, 32.0), "5.5 / 2.1 mm DC barrel plug (the servo bus adapter's DC in)", 'ASSUMED size'),
    'Dupont1x6': ((15.2, 2.5, 18.0), "Dupont 1 x 6 housing on the INA226 board's header", 'ASSUMED'),
    'micro-B RA': ((11.0, 7.0, 12.0), "micro-B, 90 deg up-angle plug (the Teensy's: its lead rises clear of the bin deck's post)", 'ASSUMED'),
    'XT30 pair': ((10.2, 5.2, 30.0), 'Amass XT30U pair, mated, inline (floor 2 lifts off: unplug here)', 'ASSUMED size'),
    'fuse': ((16.0, 12.0, 48.0), 'inline ATC blade fuse holder (12 AWG leads), 30 A blade, on the + wire', 'ASSUMED size (typical sealed holder)'),
    'Wago': ((13.1, 8.1, 76.0), "four WAGO 221-412 lever connectors staggered along the bundle (bus +/-, CAN H / L), tied down on the deck "
             "past the service loop. The 221 takes 0.2-4 mm2: the 26 AWG CAN wires (0.13) need ferrules or a 22 AWG pigtail (VERIFY)",
             'WAGO 221-412: 13.1 x 8.1 x 18.6 each'),
    'lidar': ((12.0, 6.0, 12.0), "the A2's own lead where it leaves its base (a side edge, Fernando Nov 30)", 'which edge ASSUMED (VERIFY on the unit)'),
}

# ---- ports (robot frame, mm): p = where the plug meets its device; d = the way the plug points out; dev; conn; drawn = an upper.py plug + lead
# already ends here (p is then that lead's end and the route starts there). Nov 18 (Fernando: power down): the electrics' ports are
# electrical.py's (its blocks on both floors, the carrier pcb/v1's connectors, the Teensy's USB); the computer's are on its two panels.


def ports():
    import electrical as EL
    P = {}

    def add(name, p, d, dev, conn, drawn=False, note=''):
        P[name] = dict(p=[round(float(v), 1) for v in p], d=[round(float(v), 4) for v in d], dev=dev, conn=conn, drawn=drawn, note=note)
    # computer (Dec 3: the GMKtec M5 Ultra, devices.computer; port positions ASSUMED from its photo, VERIFY): upper.py draws the plugs and
    # their bent leads on the ports in use; the routes start at the leads' ends
    import devices as LS
    import upper as U
    at = U.BLOCK['computer']
    c, s_ = math.cos(math.radians(at['yaw'])), math.sin(math.radians(at['yaw']))
    conn_of = dict(usb_c='USB-C', usb_a3='USB-A', usb_a2='USB-A', hdmi='HDMI-A', dc_barrel='DC5525', usb_c_ra='USB-C', usb_a3_ra='USB-A',
                   dc_barrel_ra='DC5525')
    for k, (e, n, kind, what) in LS.computer()['pc_leads'].items():
        p = (at['xy'][0] + c * e[0] - s_ * e[1], at['xy'][1] + s_ * e[0] + c * e[1], at['z0'] + e[2])
        add(k, p, (c * n[0] - s_ * n[1], s_ * n[0] + c * n[1], n[2]), 'computer', conn_of[kind], True, what + ' (drawn lead end)')
    for k, (p, d, dev, conn, note) in EL.ports().items():                  # the electrics (both floors) and the carrier
        if conn == 'XH':
            conn = {'J3': 'XH6', 'J4': 'XH2', 'J6': 'XH2', 'J10': 'XH2', 'J12': 'XH4', 'J13': 'XH4',
                    'J15': 'XH4', 'J20': 'XH3', 'J21': 'XH4', 'J19': 'XH5'}.get(k.split('_')[1], 'XH6')
        if k == 'teensy_usb':                                              # Dec 4: an up-angle plug (a straight one met the bin deck's post)
            conn = 'micro-B RA'
        add(k, p, d, dev, conn, conn == 'pigtail', note)                   # a converter's pigtail is drawn (electrical.py): the lead goes on
    for k, (p, d) in EL.rocker_ports().items():                            # Dec 4: the power rocker on floor 1 (electrical.rocker)
        add(k, p, d, 'switch_main', 'spade', True, "the power rocker's tab, its 4.8 mm receptacle drawn (electrical.rocker_receptacles): "
            + ('in, from the pack' if k == 'sw_in' else 'out, to the fuse and the INA226'))
    _bp, _bd = battery_port()                                              # v18: the pack on the deck's top (chassis_mid.BATTERY_TOP)
    add('bat_deck', tuple(_bp), tuple(_bd), 'battery', 'lead', True, "the pack's 12 AWG board lead, drawn from the XT90 pair on the deck "
        "along the pack's inner side (battery_items)")
    # devices
    add('imu', (25.6 + U.IMU_DX, -40.0, 211.0), (0, 0, 1), 'imu', 'Dupont1x8', True, 'BNO085 header housing, lead up (drawn)')
    import d435_riser as D
    import arm_tower as AT
    add('d435', (AT.LEAD_END_X - 2.2, -AT.LEAD_Y, 197.6), (-1, 0, 0), 'd435', 'USB-C', True, "the D435's USB-C lead end at the arm tower's rear (arm_tower.py)")
    add('lidar', (120.0 - 38.5 * 0.7071, -38.5 * 0.7071, 136.0), (-0.7071, -0.7071, 0), 'lidar', 'lidar', False, "A2M8 base: its lead "
        "leaves from a side edge (Fernando, Nov 30), drawn toward the right rear (which edge: VERIFY)")
    add('estop', U.ESTOP_PORT, U.ESTOP_PORT_DIR, 'estop', 'screw', True, "the e-stop's NC block (IDEC HW1B-V4F11-R, M3.5 screw "
        "terminals): its 2-wire lead leaves under the block (upper.estop_stand)")
    add('disp_hdmi', (-154.8, -19.0, 322.0), (0, 0, -1), 'display', 'HDMI-A', False, '5 in panel HDMI, at its bottom edge (ASSUMED)')
    add('disp_pwr', (-154.8, 20.0, 322.0), (0, 0, -1), 'display', 'micro-B', False, '5 in panel 5 V (micro-USB power only, ASSUMED)')
    add('mic_usb', (-163.0, -64.0, 410.0), (0, -1, 0), 'mic_array', 'micro-B', False, 'USB mic array (ASSUMED micro-B at its -y end)')
    for name in ('FL', 'RL', 'RR', 'FR'):
        add(f'motor_{name}', (0, 0, 0), (0, 0, 0), f'pod {name}', 'XT30(2+2)', True, 'the CAD\'s motor bundle from its lead stubs to its tie on the motor plate (motor_leg_pod), nominal (v15)')
    return P


# ---- new purchased items the harness adds (envelopes, ASSUMED): plugs on the ports upper.py does not draw, the XT90 pair, the lidar's adapter --
def obox(p, d, L, w, h):
    """a box from p along unit d for L; w across (horizontal; y when d is vertical), h the third axis"""
    import pod as Pd
    import wheel_motor as W
    d = np.asarray(d, float) / np.linalg.norm(d)
    a = np.cross((0, 0, 1.0), d) if abs(d[2]) < 0.9 else np.array([0, 1.0, 0])
    a = a / np.linalg.norm(a)
    u = np.cross(d, a)
    M = np.zeros((3, 4))
    M[:, 0], M[:, 1], M[:, 2], M[:, 3] = d, a, u, p
    return Pd.box(0, L, -w / 2, w / 2, -h / 2, h / 2).moved(W.loc(M))


# Nov 18 (Fernando: real USB connector CAD where we can): no maker STEP of an overmoulded USB cable plug is free to download (the makers'
# models are board receptacles), so the cable plugs are drawn as moulded: a rounded overmould tapering 8 % back from the port's face, then a
# strain-relief boot tapering to the cable (its outside size, total length and the cable's centre unchanged: CONN). The metal shell inside
# the receptacle is not drawn (the devices are envelopes). (body length, corner radius as a fraction of the height, cable OD)
USB_MOULD = {'USB-A': (20.0, 0.30, 4.6), 'USB-C': (14.0, 0.45, 5.0), 'micro-B': (15.0, 0.40, 3.8)}


def usb_plug(p, d, kind):
    """a moulded USB cable plug from the port p along unit d (obox's frame: w across, h the third axis): the overmould, then the boot"""
    import build123d as b
    import wheel_motor as W
    (w, h, L), _, _ = CONN[kind]
    Lb, rf, od = USB_MOULD[kind]

    def rr(x, ww, hh, r):                                                # a rounded rectangle across the axis at x
        return b.Plane.YZ.offset(x) * b.RectangleRounded(ww, hh, min(r, hh / 2 - 0.01, ww / 2 - 0.01))
    body = b.loft([rr(0.0, w, h, rf * h), rr(Lb, 0.92 * w, 0.92 * h, rf * h * 0.92)])
    boot = b.loft([rr(Lb, 0.62 * w, 0.7 * h, rf * h * 0.7),
                   b.Plane.YZ.offset(L) * b.Circle(od / 2 + 0.6)])
    s = body + boot
    d = np.asarray(d, float) / np.linalg.norm(d)
    a = np.cross((0, 0, 1.0), d) if abs(d[2]) < 0.9 else np.array([0, 1.0, 0])
    a = a / np.linalg.norm(a)
    M = np.zeros((3, 4))
    M[:, 0], M[:, 1], M[:, 2], M[:, 3] = d, a, np.cross(d, a), p
    return s.moved(W.loc(M))


# Nov 18 (Fernando): JST's own XHP-4 STEP, re-stacked to XHP-2 / -3 / -4 / -6 (jst_xh.py); XH10 stays a box. On the carrier the plug sits
# in its top-entry header (its mating face jst_xh.IN_HEADER = 4.95 under the header's top, the port), its wire end 2.8 over it; on a
# block (an envelope with no header drawn) it stands on the face, its whole 7.75 outside
XH_REAL = ('XH2', 'XH3', 'XH4', 'XH5', 'XH6')


def plug_len(port, pt):
    """how far the plug reaches out of its port along d (the lead starts there)"""
    if pt['conn'] in XH_REAL:
        import jst_xh as JX
        return JX.H - (JX.IN_HEADER if port.startswith('carrier_') else 0.0)
    return CONN[pt['conn']][0][2] if pt['conn'] in CONN else 0.0


RA_UP = ('micro-B RA',)              # Dec 4: right-angle plugs: the body along d, then the cable up out of its rear end
RA_BOOT = 8.0                        # the up-angle plug's boot above the body


def plug_rear(port, pt):
    """(where the lead leaves the plug, the way it leaves): a drawn port's own end; an up-angle plug's boot top, upward; else the plug's rear
    along d"""
    p, d = np.array(pt['p'], float), np.array(pt['d'], float)
    if pt['drawn']:
        return p, d
    if pt['conn'] in RA_UP:
        (w, h, L), _, _ = CONN[pt['conn']]
        return p + d * (L - h / 2) + np.array([0.0, 0.0, h / 2 + RA_BOOT]), np.array([0.0, 0.0, 1.0])
    return p + d * plug_len(port, pt), d


def ra_plug(p, d, kind):
    """an up-angle cable plug: the body from the port along d, its boot rising from the body's rear end"""
    import build123d as b
    (w, h, L), _, _ = CONN[kind]
    p, d = np.asarray(p, float), np.asarray(d, float) / np.linalg.norm(d)
    top = p + d * (L - h / 2) + np.array([0.0, 0.0, h / 2])
    boot = b.Solid.make_cone(h / 2 - 0.5, 2.6, RA_BOOT, b.Plane(origin=tuple(top - np.array([0, 0, 0.5])), z_dir=(0, 0, 1)))
    return obox(p, d, L, w, h).fuse(boot)


def xh_plug(port, pt):
    """the real XHP-n at a port: contacts across the header's row (the carrier's footprint rotation), else obox's horizontal across"""
    import electrical as EL
    import jst_xh as JX
    import wheel_motor as W
    d = np.asarray(pt['d'], float) / np.linalg.norm(pt['d'])
    if port.startswith('carrier_') and abs(d[2]) > 0.9:
        a = np.array([0, 1.0, 0]) if port.split('_')[1] in EL.CARRIER_CONN_ALONG_Y else np.array([1.0, 0, 0])
    else:
        a = np.cross((0, 0, 1.0), d) if abs(d[2]) < 0.9 else np.array([0, 1.0, 0])
        a = a / np.linalg.norm(a)
    ins = JX.IN_HEADER if port.startswith('carrier_') else 0.0
    M = np.zeros((3, 4))
    M[:, 0], M[:, 1], M[:, 2], M[:, 3] = a, np.cross(d, a), d, np.asarray(pt['p'], float) - d * ins
    return JX.xhp(int(pt['conn'][2:])).moved(W.loc(M))


def corner_radii(pts, R):
    """the radius each corner of a polyline can take: R, unless the two corners sharing a leg need more than its length (then both are
    scaled down together; an end leg serves only its one corner). Returns [(index, turn angle, radius)]"""
    pts = [np.asarray(p, float) for p in pts]
    n = len(pts)
    Rv = list(R) if np.ndim(R) else [R] * n                              # Dec 4: a radius per corner (a lead whose wires change)
    th = [0.0] * n
    for i in range(1, n - 1):
        u, w = pts[i] - pts[i - 1], pts[i + 1] - pts[i]
        lu, lw = np.linalg.norm(u), np.linalg.norm(w)
        if lu > 1e-6 and lw > 1e-6:
            th[i] = math.acos(max(-1.0, min(1.0, float((u / lu) @ (w / lw)))))
    t = [Rv[i] * math.tan(a / 2) if a >= math.radians(2) else 0.0 for i, a in enumerate(th)]
    for _ in range(3):
        for k in range(n - 1):                                           # leg k joins corners k and k + 1
            leg = float(np.linalg.norm(pts[k + 1] - pts[k])) * 0.98
            need = t[k] + t[k + 1]
            if need > leg > 0:
                t[k] *= leg / need
                t[k + 1] *= leg / need
    return [(i, th[i], t[i] / math.tan(th[i] / 2)) for i in range(1, n - 1) if th[i] >= math.radians(2)]


def fillet_path(pts, R, step_deg=15.0):
    """round each corner of a 3D polyline with an arc (radius from corner_radii: R where the legs allow)"""
    pts = [np.asarray(p, float) for p in pts]
    rad = {i: (a, r) for i, a, r in corner_radii(pts, R)}
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        if i not in rad:
            out.append(pts[i])
            continue
        th, r = rad[i]
        a, c, e = pts[i - 1], pts[i], pts[i + 1]
        u, w = (c - a) / np.linalg.norm(c - a), (e - c) / np.linalg.norm(e - c)
        t = r * math.tan(th / 2)
        p0, p1 = c - u * t, c + w * t
        bis = (w - u) / np.linalg.norm(w - u)
        ctr = c + bis * r / math.cos(th / 2)
        n = max(2, int(math.degrees(th) / step_deg) + 1)
        v0, v1 = p0 - ctr, p1 - ctr
        for k in range(n + 1):
            f = k / n
            out.append(ctr + (math.sin(th * (1 - f)) * v0 + math.sin(th * f) * v1) / math.sin(th))
    out.append(pts[-1])
    return np.array(out)


def bends(pts, R):
    """[(the radius each corner gets in fillet_path, the radius allowed there)]"""
    Rv = list(R) if np.ndim(R) else [R] * len(pts)
    return [(r, Rv[i]) for i, _, r in corner_radii(pts, R)]


def tube(pts, od, bend_r=None):
    """a lead along a polyline: cylinders with spheres at the joints; corners rounded to bend_r first"""
    import build123d as b
    pts = fillet_path(pts, bend_r) if bend_r else np.asarray(pts, float)
    segs = []
    for a, c in zip(pts[:-1], pts[1:]):
        v = c - a
        n = float(np.linalg.norm(v))
        if n > 1e-3:
            segs.append(b.Solid.make_cylinder(od / 2, n, b.Plane(origin=tuple(a), z_dir=tuple(v / n))))
    segs += [b.Solid.make_sphere(od / 2).moved(b.Location(tuple(q))) for q in pts[1:-1]]
    return b.Compound(segs) if len(segs) > 1 else segs[0]                  # a compound: fusing the chain gave shapes OCC could not mesh


def battery_port():
    """v18: (p, d) where the drawn board lead from the pack's XT90 pair ends (the routed BAT_SW goes on from there)"""
    import chassis_mid as CM
    x0, x1, yp = CM.xt90_place()
    zp = CM.Z1 + CM.BATTERY_TOP['xt90']['h'] / 2
    return np.array([x0 - 12.0, yp, zp]), np.array([-1.0, 0.0, 0.0])


def battery_items():
    """v18 (Fernando, Dec 5: the pack on the deck's top for access): the pack lies in the left lens along x (chassis_mid.BATTERY_TOP). Dec 6
    (the pack moved out, the side fins' tails now stand on the deck by its inner side's -x half): its pigtail leaves its +x end, turns round
    the inner corner (the L stops hold the outer corners only) to the mated XT90 pair lying on the deck along the pack's inner side from x 0
    (chassis_mid.xt90_place), and the board's 12 AWG lead goes on -x from the pair (drawn 12 mm: the port 'bat_deck', from where harness_route
    routes BAT_SW to the rocker). The balance lead's XH7 lies on the pack's top at its +x end. All ASSUMED (pack lead length and exit, XT90
    size). (v15-v17: the pack hung under the deck, the pair behind it, the lead up the deck's lead hole)"""
    import pod as Pd
    import chassis_mid as CM
    T = CM.BATTERY_TOP
    (l, w, h), (cx, cy) = T['size'], T['xy']
    x = T['xt90']
    (px, yp, zp), _ = battery_port()
    x0p, x1p, _ = CM.xt90_place()                                          # the pair along x on the deck
    zm = CM.Z1 + h / 2
    xe = cx + l / 2
    out = {}
    od_b, R_b = LEADS['bat'][:2]
    out['lead_battery_xt90'] = tube([(xe - 0.5, cy, zm), (xe + 5.0, cy, zm), (xe + 5.0, yp, zm), (x1p + 8.0, yp, zm), (x1p + 8.0, yp, zp),
                                     (x1p - 0.5, yp, zp)], od_b, R_b)
    out['plug_xt90_pair'] = Pd.box(x0p, x1p, yp - x['w'] / 2, yp + x['w'] / 2, CM.Z1, CM.Z1 + x['h'])
    od_p, R_p = LEADS['pair12'][:2]
    out['lead_pb_xt90'] = tube([(x0p + 0.5, yp, zp), (px, yp, zp)], od_p, R_p)
    wx, hh, L_ = xh(7)
    out['plug_battery_balance'] = Pd.box(cx + l / 2 - 2.0 - L_, cx + l / 2 - 2.0, cy - wx / 2, cy + wx / 2, CM.Z1 + h + 0.5, CM.Z1 + h + 0.5 + hh)   # on the pack's
    # top at its +x end (Dec 6: off the end, it met the stop's walls)
    return out


def used_ports():
    """the ports a routed lead plugs into (Dec 4: a spare socket, e.g. the block's 5 V XT30 or the hub's second port, gets no plug)"""
    return {c[k] for c in CONNECTIONS if c.get('route') for k in ('a', 'b')}


def new_items():
    """{name: solid}: a plug on every used port upper.py / electrical.py does not draw (the motors' are the CAD's), the battery items.
    Dec 4: the lidar's USB adapter is electrical.py's block (its floor-2 cradle)"""
    out = {}
    used = used_ports()
    for k, pt in ports().items():
        if pt['drawn'] or pt['conn'] not in CONN or k.startswith('motor_') or k not in used:
            continue
        (w, h, L_), _, _ = CONN[pt['conn']]
        if pt['conn'] in XH_REAL:
            out[f'plug_{k}'] = xh_plug(k, pt)
        elif pt['conn'] in USB_MOULD:
            out[f'plug_{k}'] = usb_plug(pt['p'], pt['d'], pt['conn'])
        elif pt['conn'] in RA_UP:
            out[f'plug_{k}'] = ra_plug(pt['p'], pt['d'], pt['conn'])
        else:
            out[f'plug_{k}'] = obox(pt['p'], pt['d'], L_, w, h)
    out.update(battery_items())
    return out


def lidar_supports():
    """the fins' lidar shadows (bearing, shadow_deg): chassis_mid.py's check of the generated fins (validation/chassis_mid/lidar_shadows.json);
    before that has run, v14's (reference/harness: the webs' rule in the scan band is unchanged)"""
    f = ROOT / 'validation' / 'chassis_mid' / 'lidar_shadows.json'
    f = f if f.exists() else ROOT / 'reference' / 'harness' / 'lidar_supports.json'
    return json.loads(f.read_text())['supports']


def motor_leg_pod():
    """v17 (Fernando, Nov 30): the motor bundle's fixed leg on the fork, pod frame, nominal: from the XT30's lead stubs over the plate's middle
    along the plate's top rim to the harness guide's mouth, through the guide (pod_rx.HARNESS_GUIDE: a tunnel in the motor plate, under the
    spring pads) to its exit behind the pads, 22.5 mm from the pivot axis; from there the service loop goes up through the deck's opening
    (harness_route routes it from the exit). v16 ran it along the rim to a zip tie through the plate. Returns [P0, ..., T]"""
    import pod_rx as R
    import wheel_motor as W
    _, _, pins = W.motor_and_plug()
    stubs = [s.bounding_box() for s in W.build_leads(pins)]
    y0 = sum((s.min.Y + s.max.Y) / 2 for s in stubs) / 2
    z0 = max(s.max.Z for s in stubs) - LEADS['motor'][0] / 2
    path = R.harness_guide_path()
    out = [np.array([R.HARNESS_GUIDE['x'], y0, z0])]
    out += [np.array(tuple(path.position_at(t))) for t in np.linspace(0.0, 1.0, 13)]
    return out


MOTOR_LEG_ABOVE = 1.0              # the bundle's underside this far over the plate's top edge (drawn; tied down, it lies on it)


MOTOR_LOOP_UP = 18.0               # the service loop drawn straight up from the guide's exit through the deck's opening; the route starts at its
                                   # top, clear of the fork's travel (v17: the exit rises ~4 mm at bump; v16's tie ~10)


def motor_legs():
    """{pod: [P0, ..., T, S]} robot frame (nominal): each pod's fixed leg to its tie T, then the service loop up to S, where the route starts
    (base.place3d's placement, both hands)"""
    import base as B
    import build123d as b
    leg = motor_leg_pod()
    leg = leg + [leg[-1] + np.array([0.0, 0.0, MOTOR_LOOP_UP])]
    out = {}
    for i, name in enumerate(B.NAMES):
        out[name] = []
        for p in leg:
            v = B.place3d(b.Vertex(*p), i)
            out[name].append(np.array([v.X, v.Y, v.Z]))
    return out


def motor_ends():
    """the motor bundle's route start per pod (robot frame, nominal): the top of its service loop, over the tie at the motor plate's hole"""
    return {k: [round(float(v), 1) for v in leg[-1]] for k, leg in motor_legs().items()}


# ---- connections: one row per lead. a / b: port names; lead: LEADS key; amps: peak current; survive: what it must allow ------------------
SVC_POD = ('pod removal (v15: the pod drops out downward): unplug the XT30 at the motor through the deck\'s opening and cut the tie at the '
           'motor plate; a service loop from that tie up onto the deck takes the fork\'s travel')
SVC_ARM = 'arm module removal: unplug at the module'
SVC_DECK = 'bin deck lift: unplug at the computer, or 150 mm slack'
SVC_F1 = 'first floor: reached between the fins through the lidar layer, or with the second floor lifted (unplug at the slot\'s top first)'
MOTOR_SOCKET = {'FL': 'blk_m1', 'FR': 'blk_m2', 'RL': 'blk_m3', 'RR': 'blk_m4'}   # the XT30 block's old sockets (gone Dec 11)
WAGO_BUS = ('Dec 11 (Fernando): the XT30 block is gone; the 6S bus is joined with WAGO connectors (or other), not drawn: this lead is '
            'listed, not routed')
CONNECTIONS = [
    # power, first floor (Dec 4, Fernando: no anti-spark module; the rocker switches the pack itself, on floor 1 by the INA226): the pack ->
    # the rocker (+ wire; the - wire runs on beside it) -> the 30 A inline fuse -> the INA226's shunt (high side) -> the XT30 block -> drives
    # and the two converters. Shortest chain: lead hole, rocker, INA226 and block lie in a row on the deck's rear right
    dict(id='BAT', a='battery', b='bat_deck', sig='6S pack (18-25.2 V) in: the pack on the deck, its pigtail, the XT90 pair on the deck by '
         "its inner side, the board lead on from it (v18)", conn='XT90 pair', lead='bat', awg=10, amps=30.0, route=False,
         survive='battery removal (v18): unplug the XT90 on the deck, open the two straps, slide the pack out sideways under floor 2'),
    dict(id='BAT_SW', a='bat_deck', b='sw_in', sig="6S in: the pack's board lead from its XT90 pair on the deck to the power rocker (+ on its in tab; "
         "the - wire goes on with the chain to the block)", conn='lead / 4.8 mm receptacle', lead='pair12', awg=12, amps=30.0, route=True,
         survive=SVC_F1),
    dict(id='SW_CS', a='sw_out', b='cs_in', sig="6S switched, through the 30 A inline blade fuse (its holder in this lead), to the INA226's "
         'IN+ pad (soldered); the - wire alongside', conn='4.8 mm receptacle / soldered pad', lead='pair12', awg=12, amps=30.0, route=True,
         survive=SVC_F1, inline=[dict(kind='fuse', pref=0.5, lo=20.0, hi=-20.0, zmax=148.0)]),
    dict(id='CS_BLK', a='cs_out', b=None, sig="6S metered: the INA226's IN- pad (soldered) to the block's bus in (XT60); the - wire "
         'alongside', conn='soldered pad / WAGO', lead='pair12', awg=12, amps=30.0, route=False, survive=WAGO_BUS),
    dict(id='BAL', a='battery', b=None, sig='6S balance lead (charging only)', conn='JST XH 7P', lead=None, awg=22, amps=0.0, route=False,
         survive="stays with the pack; its XH7 tucked against the pack's front end"),
] + [dict(id=f'M_{n}', a=f'motor_{n}', b=None, sig='drive bus 6S + CAN1 in / out (the chain runs through every drive lead)',
          conn='XT30(2+2)-F at the motor / WAGO', lead='motor', awg=18, amps=7.3, route=False, survive=SVC_POD + '. ' + WAGO_BUS)
     for n in ('FR', 'FL', 'RR', 'RL')] + [
    dict(id='BLK_12', a='c12v_in', b=None, sig="6S to the 12 V converter: its own input pigtail, trimmed, an XT30 crimped on, plugged "
         "into the block (Dec 4)", conn='WAGO', lead='pair18', awg=18, amps=6.0, route=False, survive=WAGO_BUS),
    # Dec 3 (Fernando): no 5 V converter (an inline 5 V buck in each 5 V load's lead): BLK_5 and C5_OUT gone, the block's '5' XT30 a spare
    dict(id='BLK_19', a='c19v_in', b=None, sig="6S to the 19 V converter (on the deck, right lens): its input pigtail, trimmed, an "
         "XT30 crimped on (Dec 4)", conn='WAGO', lead='pair18', awg=18, amps=4.5, route=False, survive=WAGO_BUS),
    dict(id='SIG_DOWN', a='carrier_J6', b=None, sig="CAN1 H / L: the carrier (U2's 120 ohm is this end of the chain) to the drives' "
         'chain at the block (Dec 4: its own lead; the INA226 has its own)', conn='XH2 / spliced into the drives\' CAN chain', lead='can', awg=26, amps=0.1, route=False,
         survive=WAGO_BUS),
    dict(id='I2C_226', a='cs_sig', b='carrier_J21', sig="I2C to the INA226 (robot total current, the pack's voltage): its 6-pin header "
         '(Dupont 1 x 6) to J21', conn='Dupont 1 x 6 / XH4', lead='i2c4', awg=26, amps=0.01, route=True, survive=SVC_F1),
    dict(id='ESTOP', a='estop', b='carrier_J19', sig="the e-stop's NC contact (Dec 4: a signal only; the Teensy reads it and stops the drives "
         'over CAN; no contactor)', conn='M3.5 screw terminals / XH5', lead='btn2', awg=24, amps=0.01, route=True, survive=''),
    # rails: the converters' outputs through the INA3221 (second floor) to their loads
    dict(id='C12_OUT', a='c12v_out', b='ina3221_1_in', sig="12 V out: the converter's output pigtail, an inline XT30 pair on floor 1 (floor 2 "
         'lifts off), up the left slot to the INA3221 CH1 pads (soldered, Dec 4)', conn='XT30 pair inline / soldered', lead='pair18', awg=18,
         amps=6.7, route=True, survive=SVC_F1 + '; floor 2 lift: unplug the inline XT30', inline=[dict(kind='XT30 pair', pref=60.0, lo=25.0, hi=-25.0, zmax=140.0)]),
    dict(id='C19_OUT', a='c19v_out', b='ina3221_2_in', sig="19 V out: the output pigtail, an inline XT30 pair on floor 1, up the right slot "
         'to the INA3221 CH2 pads (soldered)', conn='XT30 pair inline / soldered', lead='pair18', awg=18, amps=4.5, route=True,
         survive=SVC_F1 + '; floor 2 lift: unplug the inline XT30', inline=[dict(kind='XT30 pair', pref=60.0, lo=25.0, hi=-25.0, zmax=140.0)]),
    dict(id='R12', a='ina3221_1_out', b='sa_dc', sig='12 V to the servo bus adapter (the SO-101)', conn='soldered / DC 5.5 x 2.1',
         lead='pair18', awg=18, amps=6.7, route=True, survive=SVC_ARM + ' (the DC plug at the servo adapter)'),
    dict(id='R19', a='ina3221_2_out', b='pc_dc', sig='19 V to the computer', conn='soldered / DC 5.5 x 2.5', lead='pair18', awg=18, amps=4.5,
         route=True, survive=SVC_DECK),
    dict(id='R5_DISP', a='ina3221_1_out', b='disp_pwr', sig='12 V, an inline 5 V buck in the lead (Dec 3; the 12 V rail ASSUMED), to the face display and the speaker amp (branch at the crown)',
         conn='soldered / micro-B', lead='pair20', awg=20, amps=2.0, route=True, survive=SVC_DECK),
    dict(id='R5_HUB', a='ina3221_1_out', b='hub_pwr', sig='12 V, an inline 5 V buck in the lead (Dec 3; the 12 V rail ASSUMED), to the powered USB hub', conn='soldered / XH2', lead='pair20', awg=20, amps=1.5,
         route=True, survive=''),
    dict(id='SBUS', a='servo_adapter', b='SO-101 base servo', sig='Feetech TTL half-duplex bus + 12 V', conn='5264 3P (SO-101 kit cable)',
         lead=None, awg=None, amps=6.6, route=False, survive='arm kit: inside the SO-101, routed by its own clips'),
    # the carrier
    dict(id='I2C_3221', a='carrier_J12', b='ina3221_i2c', sig='I2C to the INA3221 (12 V, 19 V): XH4 at the carrier, soldered to its '
         'I2C row (Dec 4)', conn='XH4 / soldered', lead='i2c4',
         awg=26, amps=0.01, route=True, survive=''),
    dict(id='IMU', a='carrier_J3', b='imu', sig='BNO085: J3 data (SCL/SCK, SDA/MISO, AD0/MOSI, CS, INT, RST) + J4 power, in one jacket',
         conn='XH6 + XH2 / the board\'s header', lead='imu8', awg=26, amps=0.05, route=True, survive=''),
    dict(id='TEENSY', a='teensy_usb', b='pc_usb3_2', sig='USB 2 (Teensy native CDC; also the Teensy\'s power)', conn='micro-B / USB-A', lead='usb2',
         awg=None, amps=0.3, route=True, survive=''),
    # data
    dict(id='D435', a='d435', b='pc_usb3_1', sig='USB 3 (5 Gb/s)', conn='USB-C both ends', lead='usb3', awg=None, amps=0.7, route=True,
         survive=SVC_ARM + ' (USB-C at the camera; the lead stays on the floor)'),
    dict(id='SO101', a='sa_usb', b='hub_d1', sig='USB (servo bus adapter), through the hub', conn='USB-C / USB-A', lead='usbc', awg=None, amps=0.1, route=True,
         survive=SVC_ARM + ' (USB-C at the adapter)'),
    dict(id='HUB', a='hub_up', b='pc_usbc', sig='USB 2 uplink of the hub', conn='USB-C / USB-A', lead='usbc', awg=None, amps=0.1, route=True,
         survive=''),
    dict(id='LIDAR', a='lidar', b='lidar_ad_in', sig="A2M8 UART + 5 V (its own lead, ~300 mm: the route must stay shorter)",
         conn="the A2's own lead / XH2.54-5P at the adapter", lead='lidar',
         awg=None, amps=0.6, route=True, survive='second floor lift: unplug at the adapter'),
    dict(id='LIDARUSB', a='lidar_ad_usb', b='pc_usb2_2', sig='USB 2 (A2M8 adapter)', conn='micro-B / USB-A', lead='usb2', awg=None,
         amps=0.6, route=True, survive=SVC_DECK),
    dict(id='HDMI', a='pc_hdmi', b='disp_hdmi', sig='HDMI video to the 5 in face', conn='HDMI-A both ends (FPC cable)', lead='hdmi', awg=None,
         amps=0.0, route=True, survive=SVC_DECK),
    dict(id='MIC', a='mic_usb', b='pc_usb2_1', sig='USB audio: 4-mic array in, playback out to the amp (AEC reference)', conn='micro-B / USB-A',
         lead='usb2', awg=None, amps=0.3, route=True, survive=SVC_DECK),
    dict(id='SPK', a='mic array audio out', b='speaker', sig='3.5 mm line out -> class-D amp (PAM8302 class, ASSUMED) -> 4 ohm 3 W speaker',
         conn='3.5 mm / XH2', lead=None, awg=24, amps=0.9, route=False, survive='on the crown (amp beside the speaker, not drawn)'),
    dict(id='STATUS', a='carrier_J15 / J20', b='RGB LED, NeoPixel strip', sig='RGB status LED, NeoPixel strip (Nov 18: the buzzer and the '
         'ELRS receiver are on the carrier itself, no leads)',
         conn='XH4 / XH3', lead=None, awg=26, amps=0.5, route=False, survive='not placed yet: where the face shows them (open)'),
]


# ---- power budget ---------------------------------------------------------------------------------------------------------------------------
PACK = dict(cells=6, v_full=25.2, v_nom=22.2, v_stop=21.0, v_min=18.0, wh=73.3, usable=0.8)   # design.md 2 (21 V stop provisional); Nov 16: HRB 6S 3300 (was OVONIC 5200, 115 Wh)
EFF = dict(buckboost19=0.92, buck12=0.92, buck5=0.90)                  # converter efficiency (ASSUMED, typical synchronous modules)
# Fernando's picks (Nov 11): potted, waterproof Amazon modules. Values from the listings (and, where the listing gives none, a comparable unit's):
# VERIFY on the units bought. Sizes are the modules' bodies, leads extra.
CONVERTER_PARTS = {
    '19V': dict(listing='amazon.com/dp/B09KY6H4FZ', what='DC-DC 24 V to 19 V 10 A 190 W buck, IP67', vin=(22.0, 40.0), vout=19.0, amps=10.0,
                eff='up to 96 % (listing)', size_mm=(74.0, 74.0, 32.0), size_src='a comparable 24-19 V 10 A potted unit (VERIFY)',
                issue='input floor 22 V: a 6S pack is under 22 V for its last stretch (3.67 V / cell) and sags under it in a burst well before the '
                      '21 V stop, so the computer\'s supply would leave its spec: bench-test the dropout at 20-22 V and 3.4 A, or use a buck-boost'),
    '12V': dict(listing='amazon.com/dp/B0F3HQ6ND8', what='Proshopping DC-DC buck 15-90 V to 12 V 8 A 96 W, waterproof', vin=(15.0, 90.0), vout=12.0,
                amps=8.0, eff='not stated', size_mm=(64.0, 57.0, 22.0), size_src='comparable 96 W potted units: 64 x 57 x 22 (Gladstone M8163, ATO 72S1210Z); VERIFY'),
    '5V': dict(listing='amazon.com/dp/B0CM37DX4Q', what='LeMotech DC 12/24 V to 5 V 5 A 25 W, IP68', vin=(8.0, 40.0), vout=5.0, amps=5.0,
               eff='not stated', size_mm=(66.0, 60.0, 22.0), size_src='ASSUMED: comparable 5 A 25 W potted units are 66 x 60 x 22-23'),
}


def ak40_bus_power(torque_nm, wheel_speed_mps, r_wheel=0.070):
    """one AK40-10 from the 6S bus: mechanical + copper (FOC: 0.75 I^2 R_ll) / driver 0.95; motors.csv: 4.1 N m at 7.3 A peak, R_ll 0.978"""
    i = torque_nm / 4.1 * 7.3
    p_cu = 0.75 * i * i * 0.978
    p_mech = torque_nm * wheel_speed_mps / r_wheel / 0.9                 # gear 0.9 (est)
    return (p_mech + p_cu) / 0.95, i


def power_budget():
    m, g, mu = 9.63, 9.81, 1.0                                          # design.md 2: arm model 9.63 kg (est); mu ~1 on the floor (est)
    trac_t = mu * m * g / 4 * 0.070                                      # traction-limited torque per wheel
    p_trac, i_trac = ak40_bus_power(trac_t, 2.0)
    p_peak, _ = ak40_bus_power(4.1, 2.0)
    loads = [   # (rail, load, typical W, peak W, provenance)
        ('motor', 'drive, 4 x AK40-10, cruising', 70.0, None, 'sim: cruise 68-76 W (design.md 3)'),
        ('motor', 'drive, accelerating at the traction limit at 2 m/s', None, round(4 * p_trac), f'est: mu 1, 9.63 kg, {trac_t:.2f} N m / wheel ({i_trac:.1f} A)'),
        ('motor', 'drive, all four at peak torque at 2 m/s (not reachable on a floor)', None, round(4 * p_peak), 'ceiling: 4.1 N m, 7.3 A each (motors.csv)'),
        ('12V', 'SO-101, 6 x STS3215 12 V: holding / moving', 12.0, 80.0, 'est: 2.7 A stall each (servos.csv); peak = two joints at stall + four at 0.3 A'),
        ('19V', 'computer (GMKtec M5 Ultra 7730U, 15 W TDP; Dec 3) incl. its USB loads (D435 <= 3.5 W, A2M12 ~2.5 W, mic, adapter)', 30.0, 65.0,
         'est: typical robot load; peak = the maker\'s 19 V / 3.42 A adapter (VERIFY)'),
        ('5V', 'powered USB hub (its own draw; the Teensy and its board ride on the computer USB, in the 19 V line)', 0.5, 1.0, 'est'),
        ('5V', '5 in display (backlight)', 3.5, 5.0, 'est (VERIFY on the panel)'),
        ('5V', 'speaker amp, 3 W into 4 ohm', 0.3, 3.6, 'est'),
        ('bat', 'INA226, INA3221 (Dec 4: no anti-spark module)', 0.05, 0.1, 'est'),
    ]
    rails = {}
    for rail, what, typ, pk, _ in loads:
        r = rails.setdefault(rail, dict(typ=0.0, peak=0.0, ceiling=0.0))
        r['typ'] += typ or 0.0
        if 'not reachable' in what:
            r['ceiling'] += pk
        else:
            r['peak'] += pk if pk is not None else (typ or 0.0)
    rails['motor']['peak'] = round(4 * p_trac)                         # the traction-limited burst, not cruise + burst
    conv = {}
    for rail, v, eff, key in (('19V', 19.0, EFF['buckboost19'], '19 V buck-boost'), ('12V', 12.0, EFF['buck12'], '12 V buck (arm)'), ('5V', 5.0, EFF['buck5'], '5 V buck')):
        r = rails[rail]
        conv[key] = dict(out_typ_A=round(r['typ'] / v, 2), out_peak_A=round(r['peak'] / v, 2), in_peak_W=round(r['peak'] / eff, 1),
                         in_peak_A_at_v_stop=round(r['peak'] / eff / PACK['v_stop'], 2))
    rec = {'19 V buck-boost': '19 V, >= 5 A (95-100 W), input 16-26 V: a buck alone drops out near the 21 V stop under load; 3.4 A peak out',
           '12 V buck (arm)': '12 V, 8 A, in the power stack (the riser buck is gone); 6.7 A peak out',
           '5 V buck': '5 V, 5 A (25 W): 2.2 A peak out, room for a powered USB hub or a head camera later'}
    parts = CONVERTER_PARTS                                                # Fernando's picks (Nov 11), listing values: VERIFY on the units
    typ_bat = rails['motor']['typ'] + rails['19V']['typ'] / EFF['buckboost19'] + rails['12V']['typ'] / EFF['buck12'] + rails['5V']['typ'] / EFF['buck5'] + rails['bat']['typ']
    pk_bat = rails['motor']['peak'] + rails['19V']['peak'] / EFF['buckboost19'] + rails['12V']['peak'] / EFF['buck12'] + rails['5V']['peak'] / EFF['buck5'] + rails['bat']['peak']
    ceil_bat = pk_bat - rails['motor']['peak'] + rails['motor']['ceiling']
    bat = dict(typ_W=round(typ_bat), typ_A_at_nom=round(typ_bat / PACK['v_nom'], 1), peak_W=round(pk_bat), peak_A_at_stop=round(pk_bat / PACK['v_stop'], 1),
               ceiling_W=round(ceil_bat), ceiling_A_at_stop=round(ceil_bat / PACK['v_stop'], 1),
               runtime_min_typ=round(PACK['wh'] * PACK['usable'] / typ_bat * 60))
    fuses = {'main (battery +, at the board input)': '30 A slow (ATO / mini blade): above the 20 A burst, below the 12 AWG pigtail',
             'motor bus (after the contactor)': '20 A, or 4 x 7.5 A, one per motor XT30 (a shorted lead then stops one wheel)',
             '19 V module input': '7.5 A', '12 V module input (after the contactor)': '7.5 A', '12 V out to the arm': '10 A',
             '5 V module input': '3 A', 'spare XT30 out': '10 A'}
    wires = []
    for c in CONNECTIONS:
        if c.get('awg') and c['amps']:
            od, ohm, amp = WIRE[c['awg']]
            wires.append(dict(id=c['id'], awg=c['awg'], peak_A=c['amps'], rated_A=amp, ok=amp >= c['amps']))
    return dict(pack=PACK, loads=[dict(rail=a, load=b_, typ_W=c, peak_W=d, source=e) for a, b_, c, d, e in loads], rails=rails, converters=conv,
                converter_choice=rec, converter_parts=parts, battery=bat, fuses=fuses, wires=wires,
                computer_direct_from_battery=('no: the M5 Ultra takes 19 V (its adapter VERIFY); the pack is 25.2 V full, 22.2 nominal, 21 V at the stop. '
                                              'Feed it from the 19 V converter after the power rocker (Dec 4: the e-stop is a signal, so it never '
                                              'reboots the computer). Only a PC rated for a wide input (e.g. 12-28 V) could take the pack directly.'),
                notes=['Dec 4: the power rocker (floor 1, by the INA226) switches the whole pack; the e-stop (floor 2) is a signal to the Teensy '
                       '(carrier J19), which stops the drives over CAN; the computer, MCU, lidar and face stay up (no contactor)',
                       'the rocker carries the whole 30 A peak: a typical Ø20 snap-in rocker is rated 10-16 A (VERIFY its rating; if lower, '
                       'it switches a relay / MOSFET instead, or the fuse drops to its rating)',
                       'regen: the AK40-10s brake into the bus; with the rocker opened at speed the back-EMF at the 44.9 rad/s cap is ~25 V '
                       '(10:1, KV 170): a 30 V TVS on the motor bus (VERIFY)',
                       'all values est unless sourced; nothing measured'])


# ---- outputs -------------------------------------------------------------------------------------------------------------------------------
def md_table(rows, cols):
    out = ['| ' + ' | '.join(h for h, _ in cols) + ' |', '| ' + ' | '.join('---' for _ in cols) + ' |']
    for r in rows:
        out.append('| ' + ' | '.join(str(f(r)) for _, f in cols) + ' |')
    return '\n'.join(out)


def inventory(routes=None):
    P = ports()
    rows = []
    for c in CONNECTIONS:
        od, bend, what = LEADS[c['lead']] if c.get('lead') else (None, None, '')
        rt = (routes or {}).get(c['id'], {})
        rows.append(dict(c, od=od, bend_r=bend, what=what, length_mm=rt.get('length_mm'), a_port=P.get(c['a']), b_port=P.get(c['b'])))
    return rows


# ---- the drawn harness ------------------------------------------------------------------------------------------------------------------
def stub_len(port, lead):
    """straight lead behind a new plug before its first bend (the route starts there): one bend radius, at least 3 mm, so the first
    bend can take its full radius (bends() reports any that cannot)"""
    return max(3.0, min(LEADS[lead][1], 12.0)) if lead else 3.0


# where each lead crosses the floor in the right slot: u along the side fin's ray (dims.HARNESS_SLOT_U 245..272, ends at 238.5 / 278.5),
# one behind another on the ray so each stays inside the fin's shadow (half width 7.7 mm at u 238.5 against a Ø8 bundle's 4)
# Nov 18 (power down): only the converters' feed / outputs and the thin signal leads climb; the battery and the drives stay on floor 1
SLOT_U_LEAD = {'C19_OUT': 243.5, 'SIG_DOWN': 250.5, 'I2C_226': 257.5, 'LIDAR': 275.0}   # Dec 4: 4 up the right slot, 1 up the left
SLOT_U_LEAD_L = {'C12_OUT': 246.0}                                    # (the converters' outputs, the CAN and INA226 leads, the lidar)
SLOT_Z = (138.0, 192.0)              # the lead runs straight up the slot's axis between these heights. v15 (Nov 14): was 146 / 188, but a
                                     # bundle's R16 bends at the run's ends then reached into the scan band (z 163 +- 3 + r) off the ray


def slot_of(rid):
    """(u, side) of a lead pinned to a slot (side -1: the right slot, +1: the left), or None"""
    if rid in SLOT_U_LEAD:
        return SLOT_U_LEAD[rid], -1
    if rid in SLOT_U_LEAD_L:
        return SLOT_U_LEAD_L[rid], 1
    return None


def slot_xy(u, side):
    import fins as F
    import upper as U
    return F.LIDAR_X + U.SIDE_RAY[0] * u, side * U.SIDE_RAY[1] * u


def snap_to_slot(rid, pts):
    """replace the route's cells in and near the slot by a vertical run on the slot's ray at this lead's u"""
    import upper as U
    us = slot_of(rid)
    if us is None:
        return pts
    x, y = slot_xy(*us)
    g = U.SLOTS['R' if us[1] < 0 else 'L'].buffer(14.0)
    from shapely.geometry import Point
    idx = [i for i, q in enumerate(pts) if SLOT_Z[0] - 8.0 <= q[2] <= SLOT_Z[1] + 8.0 and g.contains(Point(q[0], q[1]))]
    if not idx:
        return pts
    i0, i1 = min(idx), max(idx)
    up = pts[i0][2] < pts[i1][2]
    mid = [np.array([x, y, SLOT_Z[0] if up else SLOT_Z[1]]), np.array([x, y, SLOT_Z[1] if up else SLOT_Z[0]])]
    return pts[:i0] + mid + pts[i1 + 1:]


def lead_polyline(run, P, rid=None):
    """the lead's centreline: plug rear (or the drawn lead's end / the motor lead's end) -> route -> the far plug's rear"""
    pts = [np.array(q, float) for q in run['waypoints']]                # harness_route already runs each slot lead up its ray
    pinned = any(np.allclose(a[:2], c[:2], atol=0.05) and {round(a[2], 1), round(c[2], 1)} == {SLOT_Z[0], SLOT_Z[1]} for a, c in zip(pts[:-1], pts[1:]))
    if not pinned:
        pts = snap_to_slot(rid, pts)
    ends = []
    for key, s_ in (('a', pts[0]), ('b', pts[-1])):
        name = run[key]
        if name.startswith('motor_'):                                  # v15: the fixed leg on the fork, then the route from its tie
            leg = motor_legs()[name.split('_')[1]][:-1]
            pts = (leg + pts) if key == 'a' else (pts + leg[::-1])
            ends.append(None)
            continue
        rear, _ = plug_rear(name, P[name])
        ends.append(rear)
    out = ([ends[0]] if ends[0] is not None else []) + pts + ([ends[1]] if ends[1] is not None else [])
    keep = [out[0]]
    for q in out[1:]:
        if np.linalg.norm(q - keep[-1]) > 0.3:
            keep.append(q)
    return np.array(keep)


def arc(path):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])


def cut(path, s0, s1):
    """the part of a polyline between arc lengths s0 and s1 (ends interpolated)"""
    sl = arc(path)
    s0, s1 = max(0.0, s0), min(sl[-1], s1)
    if s1 - s0 < 0.2:
        return None
    pts = [np.interp(s0, sl, path[:, k]) for k in range(3)]
    out = [np.array(pts)] + [q for q, t in zip(path, sl) if s0 < t < s1]
    out.append(np.array([np.interp(s1, sl, path[:, k]) for k in range(3)]))
    return np.array(out)


def point_at(path, s):
    """(point, unit tangent) at arc length s"""
    sl = arc(path)
    q = np.array([np.interp(s, sl, path[:, k]) for k in range(3)])
    i = int(np.clip(np.searchsorted(sl, s), 1, len(path) - 1))
    t = path[i] - path[i - 1]
    return q, t / np.linalg.norm(t)


WAGO_AFTER = 5.0                   # Dec 4: the motor lead's Wagos start at least this far past the service loop's top (on the deck)
INLINE_CLR = 0.0                   # an inline item's cross-section's half diagonal + this from every static part (the router's distance field)
_DIST = {}


def dist_static():
    """(d, org, pitch): harness_route's distance to the static world (mm) on its grid"""
    if not _DIST:
        D = np.load(sorted(VAL.glob('dist_static_p*.npz'))[0])
        _DIST.update(d=D['d'].astype(np.float32), org=D['org'], pitch=float(D['pitch']))
    return _DIST['d'], _DIST['org'], _DIST['pitch']


def place_inline(fp, spec):
    """(arc length of the item's centre, found): the nearest to spec['pref'] in [lo, hi] where the straight box along the path's tangent
    keeps its half diagonal + INLINE_CLR off every static part and stays under zmax (pref / lo / hi: mm from the start, a fraction in
    (0, 1) of the length, negative from the end)"""
    (w, h, L), _, _ = CONN[spec['kind']]
    tot = arc(fp)[-1]
    sval = lambda v: v * tot if 0 < v < 1 else (tot + v if v < 0 else v)   # noqa: E731
    pref, lo, hi = sval(spec['pref']), max(sval(spec['lo']), L / 2), min(sval(spec['hi']), tot - L / 2)
    d, org, pitch = dist_static()
    need = max(w, h) / 2 + INLINE_CLR

    def ok(sc):
        q, t = point_at(fp, sc)
        for f in np.linspace(-L / 2, L / 2, max(3, int(L / 2.0))):
            p_ = q + t * f
            ij = np.floor((p_ - org) / pitch).astype(int)
            if p_[2] > spec['zmax'] or (ij < 0).any() or (ij >= np.array(d.shape)).any() or d[tuple(ij)] < need:
                return False
        return True
    for sc in sorted(np.arange(lo, hi + 0.01, 2.0), key=lambda v: abs(v - pref)):
        if ok(sc):
            return float(sc), True
    return float(min(max(pref, lo), hi)), False
PROF = {}                          # rid -> [(s0, s1, r)]: the drawn tube pieces' radii along the lead's path (between them: inline items)


def build():
    """{name: solid} of the leads (tubes along the routes), the inline items (fuse, XT30 pairs, the motors' Wagos) and the new purchased
    items, plus each lead's bend record. Dec 4: a motor lead is the drive's thin wires (motor_thin) through the fork's tunnel and up the
    service loop to its Wagos, then the bundle (motor)"""
    rf = VAL / 'routes.json'
    runs = json.loads(rf.read_text())['runs']
    P = ports()
    items = new_items()
    info, paths = {}, {}
    PROF.clear()
    for k, r in runs.items():
        if not r.get('reachable'):
            continue
        c = next(c_ for c_ in CONNECTIONS if c_['id'] == k)
        od, R, _ = LEADS[r['lead']]
        pl = lead_polyline(r, P, k)
        Rv = np.full(len(pl), R)
        inline = list(c.get('inline', []))
        thin = None
        if k.startswith('M_'):
            od_t, R_t, _ = LEADS['motor_thin']
            nl = len(motor_legs()[k[2:]])                                # the leg's points and the loop's top S
            Rv[:nl] = R_t
            thin = (od_t, R_t, pl[nl - 1])
        fp = fillet_path(pl, Rv)
        sl = arc(fp)
        if thin is not None:
            s_S = float(sl[int(np.argmin(np.linalg.norm(fp - thin[2], axis=1)))])
            Lw = CONN['Wago'][0][2]
            inline.insert(0, dict(kind='Wago', pref=s_S + WAGO_AFTER + Lw / 2, lo=s_S + WAGO_AFTER + Lw / 2, hi=-10.0, zmax=150.0))
        cuts, prof, s_prev, placed = [], [], 0.0, []
        for n, spec in enumerate(inline):
            sc, found = place_inline(fp, spec)
            kind = spec['kind']
            placed.append(dict(kind=kind, s_mm=round(sc), clear=found))
            (w, h, L), _, _ = CONN[kind]
            q, t = point_at(fp, sc)
            items[f'inline_{k}_{n}'] = obox(q - t * L / 2, t, L, w, h)
            cuts.append((sc - L / 2, sc + L / 2))
        for n, (a_, b_) in enumerate(cuts + [(sl[-1], sl[-1])]):
            r_ = (thin[0] if thin is not None and n == 0 else od) / 2
            prof.append((s_prev, a_, r_))
            s_prev = b_
        PROF[k] = prof
        pieces = [(cut(fp, a_, b_), r_) for a_, b_, r_ in prof]
        tubes = [tube(q, 2 * r_) for q, r_ in pieces if q is not None and len(q) > 1]
        import build123d as b
        items[f'lead_{k}'] = b.Compound([t_ for tb in tubes for t_ in (tb.solids() if isinstance(tb, b.Compound) else [tb])])
        paths[k] = fp
        got = bends(pl, Rv)
        info[k] = dict(od=od, bend_r_allowed=R, bends=len(got), tightest_bend_r=round(min(g for g, _ in got), 1) if got else None,
                       bends_under_allowed=sum(1 for g, a_ in got if g < a_ - 0.05), length_drawn_mm=round(float(sl[-1])),
                       inline=placed)
        if thin is not None:
            info[k].update(od_thin=thin[0], bend_r_allowed_thin=thin[1])
    return items, info, paths


def radii(rid, sl):
    """the drawn radius at each arc length (NaN inside an inline item)"""
    out = np.full(len(sl), np.nan)
    for a_, b_, r_ in PROF[rid]:
        out[(sl >= a_) & (sl <= b_)] = r_
    return out


# ---- zip-tie anchors through the second floor ----------------------------------------------------------------------------------------------
def tie_candidates(runs, pitch=30.0):
    """(x, y, deg, why): pairs beside each slot (cable along the fin's ray, both sides), then a 30 mm grid over the whole floor: "zip-tie
    holes all around" (Fernando, Nov 11). A grid pair near a routed lead (<= 25 mm in plan, any height on the floor) takes that lead's
    direction, else it alternates 0 / 90 deg; tie_filter keeps those on plain plate"""
    import upper as U
    segs = []
    for k, r in runs.items():
        if r.get('reachable'):
            wp = np.array(r['waypoints'])
            for a, c in zip(wp[:-1], wp[1:]):
                if max(a[2], c[2]) > U.Z_TOP and min(a[2], c[2]) < U.LID_Z[0] and np.linalg.norm((c - a)[:2]) > 1.0:
                    segs.append((a[:2], c[:2], k))
    cand = []
    for side in (-1, 1):
        (x0, y0), (x1, y1) = U.slot_centreline(side)
        ray = math.degrees(math.atan2(y1 - y0, x1 - x0))
        u = np.array([x1 - x0, y1 - y0]) / math.hypot(x1 - x0, y1 - y0)
        n = np.array([-u[1], u[0]])
        for t in (0.15, 0.85):
            for off in (-17.0, 17.0):
                q = np.array([x0, y0]) + (np.array([x1, y1]) - np.array([x0, y0])) * t + n * off
                cand.append((round(float(q[0]), 1), round(float(q[1]), 1), round(ray, 0), f'slot_{"L" if side > 0 else "R"}'))
    k = 0
    for x in np.arange(-210.0, 211.0, pitch):
        for y in np.arange(-210.0, 211.0, pitch):
            if math.hypot(x, y) > U.R_FLOOR - 14.0:
                continue
            best, why = None, 'spare'
            for a, c, rid in segs:
                v = c - a
                t = float(np.clip(((np.array([x, y]) - a) @ v) / (v @ v), 0, 1))
                d = float(np.linalg.norm(a + v * t - np.array([x, y])))
                if d <= 25.0 and (best is None or d < best[0]):
                    best = (d, math.degrees(math.atan2(v[1], v[0])))
                    why = rid
            deg = round(best[1], 0) if best else (0.0 if k % 2 else 90.0)
            k += 1
            cand.append((round(float(x), 1), round(float(y), 1), deg, why))
    return cand


def tie_filter(cand, floor, others, lower):
    """keep a candidate when its tie's path is plain plate: the footprint (+TIE_KEEP) is all inside one quadrant at z 177..181 (no hole, notch
    or slot), nothing is under the plate there (no lip, rib, boss, fin flange: z 175.8) and nothing on it (z 182.2..190: devices, brackets,
    posts, plugs); and no two pairs closer than 18 mm"""
    import build123d as b
    from dims import TIE_KEEP
    import upper as U
    keep = []
    boxes = {id(s): s.bounding_box() for pool in (floor, others, lower) for s in pool.values()}

    def inside(s, v):
        bb = boxes[id(s)]
        return bb.min.X <= v.X <= bb.max.X and bb.min.Y <= v.Y <= bb.max.Y and bb.min.Z <= v.Z <= bb.max.Z and s.is_inside(v)
    for x, y, deg, why in cand:
        g = U.tie_footprint(x, y, deg, TIE_KEEP)
        if any(math.hypot(x - q[0], y - q[1]) < 18.0 for q in keep):
            continue
        if not g.within(__import__('shapely').geometry.Point(0, 0).buffer(U.R_FLOOR - U.LIP_W - 1.0, 128)):
            continue
        pts = [(px, py) for px, py in np.array(g.exterior.coords)[:-1]] + [(x, y)]
        pts += [tuple(np.array(g.exterior.coords[i]) * 0.5 + np.array([x, y]) * 0.5) for i in range(4)]
        ok = True
        for px, py in pts:
            v_in = b.Vector(px, py, (U.Z_UNDER + U.Z_TOP) / 2)
            if not any(inside(s, v_in) for s in floor.values()):
                ok = False
                break
            for z, pool in ((U.Z_UNDER - 0.7, lower), (U.Z_UNDER - 0.7, floor), (U.Z_TOP + 0.7, others), (U.Z_TOP + 6.0, others)):
                v_ = b.Vector(px, py, z)
                if any(inside(s, v_) for s in pool.values()):
                    ok = False
                    break
            if not ok:
                break
        if ok:
            keep.append((x, y, deg, why))
    return keep


def ties_stage():
    """RETIRED Dec 3 (v17): the floor's tie pairs are computed by upper.floor_layout (the 10 mm grid's cells). Was: place the floor's
    zip-tie anchors (validation/harness/ties.json); paste the list into upper.TIES_FLOOR"""
    raise SystemExit("harness.py ties: retired Dec 3, the floor's ties come from upper.floor_layout")
    import fins as F
    import upper as U
    runs = json.loads((VAL / 'routes.json').read_text())['runs']
    printed, bought, vendor, hw, _ = U.build()
    floor = {k: v for k, v in printed.items() if k.startswith('floor2_')}
    others = {k: v for k, v in dict(printed, **bought).items() if not k.startswith('floor2_')}
    others.update(new_items())
    import world as WD
    parts, chw, _ = WD.base()
    keep = tie_filter(tie_candidates(runs), floor, others, dict(parts, **chw))
    (VAL / 'ties.json').write_text(json.dumps(dict(ties=keep, n=len(keep)), indent=1), encoding='utf-8')
    print(len(keep), 'tie pairs')
    print('TIES_FLOOR = (' + ',\n              '.join(f'({x}, {y}, {d})' for x, y, d, _ in keep) + ')')
    return keep


# ---- M3 pilots on a square grid through the second floor (Nov 11, Fernando: "to attach things later") ---------------------------------------
def grid_stage():
    """RETIRED Dec 3 (v17): the floor's 10 mm grid is computed by upper.floor_layout. Was: place the floor's grid pilots
    (validation/harness/grid.json); paste the list into upper.GRID_PILOTS. A grid point (dims.GRID_PITCH, shifted
    GRID_OFFSET off the tie grid) is kept when:
     * the plate round it is plain: its boss's circle + GRID_KEEP lies inside one quadrant's plate at mid-thickness (no edge, seam, notch, slot,
       tie slot, hole or other pilot);
     * its boss fits under the plate: nothing within GRID_KEEP of the boss, from the boss's depth to the plate's underside (lips, ribs, seam lips,
       other bosses, fin flanges, the chassis, the lidar's keep-out) and no lead (centreline closer than boss + GRID_KEEP + the lead's radius);
     * nothing stands on it: no part, plug or lead within GRID_TOP_R, up to GRID_TOP_H above the floor;
     * no tie pair's path (footprint + TIE_KEEP) within the boss's circle."""
    from shapely import union_all
    from shapely.geometry import Point, Polygon
    import fins as F
    import upper as U
    raise SystemExit("harness.py grid: retired Dec 3, the floor's grid comes from upper.floor_layout")
    from dims import GRID_PITCH, GRID_OFFSET, GRID_KEEP, GRID_TOP_R, GRID_TOP_H, TIE_KEEP
    U.GRID_PILOTS = ()                                                     # place from scratch
    printed, bought, vendor, hw, _ = U.build()
    floor = {k: v for k, v in printed.items() if k.startswith('floor2_')}
    others = {k: v for k, v in dict(printed, **bought, **U.load_vendor(vendor)).items() if not k.startswith('floor2_')}
    items, _, paths = build()
    others.update({k: v for k, v in items.items() if not k.startswith('lead_')})
    import world as WD
    parts, chw, _ = WD.base()
    lower = dict(parts, **chw)
    rb = U.BOSS_D / 2
    zm = (U.Z_UNDER + U.Z_TOP) / 2
    z_boss = U.Z_UNDER - U.BOSS_H - GRID_KEEP

    def plan(pool, z0, z1):
        gs = [B_proj(s, z0, z1) for s in pool.values()]
        return union_all([g for g in gs if g is not None] or [Polygon()])
    plates = {k: B_proj(s, zm - 0.2, zm + 0.2) for k, s in floor.items()}
    under = union_all([plan(floor, z_boss, U.Z_UNDER - 0.05), plan(lower, z_boss, U.Z_UNDER - 0.05), U.lidar_keepout()])
    on_top = plan(others, U.Z_TOP + 0.05, U.Z_TOP + GRID_TOP_H)
    ties = union_all([U.tie_footprint(x, y, d, TIE_KEEP) for x, y, d in U.TIES_FLOOR])
    lead_pts = []                                                          # (x, y, r) of every lead sample near the floor's height
    runs = json.loads((VAL / 'routes.json').read_text())['runs']
    for k, pth in paths.items():
        r = LEADS[runs[k]['lead']][0] / 2
        for q in samples(np.asarray(pth), 1.0)[0]:
            if z_boss - r <= q[2] <= U.Z_TOP + GRID_TOP_H + r:
                lead_pts.append((q[0], q[1], r))
    lead_pts = np.array(lead_pts) if lead_pts else np.zeros((0, 3))
    keep, why = [], {}
    n0 = math.ceil(U.R_FLOOR / GRID_PITCH)
    span = GRID_OFFSET + GRID_PITCH * np.arange(-n0, n0)                   # 15 + 30 k: half a pitch off the tie grid (multiples of 30)
    for x in span:
        for y in span:
            x, y = round(float(x), 1), round(float(y), 1)
            if math.hypot(x, y) > U.R_FLOOR - U.LIP_W - rb:
                continue
            c = Point(x, y)
            boss = c.buffer(rb + GRID_KEEP, 32)
            if not any(g is not None and boss.within(g) for g in plates.values()):
                why[f'{x}, {y}'] = 'plate'
            elif boss.intersects(under):
                why[f'{x}, {y}'] = 'under'
            elif c.buffer(GRID_TOP_R, 32).intersects(on_top):
                why[f'{x}, {y}'] = 'on top'
            elif boss.intersects(ties):
                why[f'{x}, {y}'] = 'tie'
            elif len(lead_pts) and (np.hypot(lead_pts[:, 0] - x, lead_pts[:, 1] - y) - lead_pts[:, 2] < rb + GRID_KEEP).any():
                why[f'{x}, {y}'] = 'lead'
            else:
                keep.append((x, y))
    counts = {k: sum(1 for v in why.values() if v == k) for k in ('plate', 'under', 'on top', 'tie', 'lead')}
    (VAL / 'grid.json').write_text(json.dumps(dict(pilots=keep, n=len(keep), rejected=counts, rejected_at=why), indent=1), encoding='utf-8')
    print(len(keep), 'grid pilots; rejected', counts)
    print('GRID_PILOTS = (' + ',\n               '.join(f'({x}, {y})' for x, y in keep) + ')')
    return keep


def B_proj(s, z0, z1):
    """exact plan of a solid between z0 and z1 (robot frame), or None"""
    import base as B_
    return B_.proj(s, True, z0, z1, tol=0.2)


# ---- checks -------------------------------------------------------------------------------------------------------------------------------
def surface_points(shapes, density=1.0, tol=0.2):
    """surface samples of each shape (mesh vertices + ~density per mm2) and the shape's index per point"""
    rng = np.random.default_rng(5)
    P, I = [], []
    for n, s in enumerate(shapes):
        try:
            v, t = s.tessellate(tol, 0.3)
        except Exception:                                                  # noqa: BLE001
            continue
        V = np.array([[q.X, q.Y, q.Z] for q in v])
        T = np.array(t, dtype=int).reshape(-1, 3)
        if not len(V) or not len(T):
            continue
        A, Bv, Cv = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
        area = 0.5 * np.linalg.norm(np.cross(Bv - A, Cv - A), axis=1)
        idx = np.repeat(np.arange(len(T)), np.ceil(area * density).astype(int))
        r1, r2 = rng.random(len(idx)), rng.random(len(idx))
        sq = np.sqrt(r1)
        pts = np.vstack([V, (1 - sq)[:, None] * A[idx] + (sq * (1 - r2))[:, None] * Bv[idx] + (sq * r2)[:, None] * Cv[idx]])
        P.append(pts)
        I.append(np.full(len(pts), n))
    return np.vstack(P), np.concatenate(I)


def samples(path, step=0.5):
    """points every `step` along a polyline and their arc length"""
    out, sl = [path[0]], [0.0]
    for a, c in zip(path[:-1], path[1:]):
        n = max(1, int(np.ceil(np.linalg.norm(c - a) / step)))
        for k in range(1, n + 1):
            out.append(a + (c - a) * k / n)
            sl.append(sl[-1] + np.linalg.norm(c - a) / n)
    return np.array(out), np.array(sl)


def lead_r(rid):
    return LEADS[next(c for c in CONNECTIONS if c['id'] == rid)['lead']][0] / 2


DRAWN_PLUG = {'imu': 'plug_imu', 'd435': 'plug_d435',                    # Dec 3: the servo adapter's plug went with its riser board
              'bat_deck': 'lead_pb_xt90',   # v15: the routed BAT_SW continues the drawn lead out of the deck's hole
              'sw_in': 'plug_switch_main_0', 'sw_out': 'plug_switch_main_1', 'estop': 'estop'}


def check(items, info, paths):
    """the drawn harness against the robot. Leads are measured from their centrelines (samples every 0.5 mm) to every part's surface
    samples (~1 per mm2, +-0.3 mm) minus their radius, with a point-in-solid test every 3 mm (a lead inside a thick part); the new plugs and
    boards by exact overlap. Moving parts: the pods in droop / nominal / bump (fork, wheel, motor, rollers, plungers) and the arm's sweep
    (harness_route's grid). Scan band: each lead's width as the lidar sees it where its centreline is within 3 mm + r of the plane"""
    import build123d as b
    import fins as F
    import harness_route as HR
    import upper as U
    import wheel_motor as W
    import d435_riser as D
    from scipy.spatial import cKDTree
    rep = dict(leads=info)
    static, pods = HR.build_world(fov=False)                            # v15: the mid deck, the mid-deck pods, the upper robot (one world)
    new = set(new_items())
    world = {k: v for k, v in static.items() if k not in new}
    printed, bought, vendor, uhw, _ = U.build()
    world.update(U.load_vendor({k: v for k, v in vendor.items() if k.startswith('arm_')}))   # the arm at stow (its sweep: below)
    fov = D.fov_envelopes(500.0)
    plugs = {k: v for k, v in items.items() if not k.startswith('lead_') or k in ('lead_battery_xt90', 'lead_pb_xt90')}
    world_h = dict(world, **fov, **plugs)                                  # the leads also keep off the new plugs and boards and the D435's fields
    names = list(world_h)
    shapes = [world_h[k] for k in names]
    bbs = [s.bounding_box() for s in shapes]
    P, I = surface_points(shapes)
    tree = cKDTree(P)
    print('world samples', len(P), flush=True)
    ends = motor_ends()
    leg_len = {k: float(sum(np.linalg.norm(np.diff(np.array(v), axis=0), axis=1))) for k, v in motor_legs().items()}
    static, inside, fov_hits, over_inline = {}, {}, {}, {}
    for rid, path in paths.items():
        c = next(c for c in CONNECTIONS if c['id'] == rid)
        own = {f'plug_{c["a"]}', f'plug_{c["b"]}'} | {DRAWN_PLUG[q] for q in (c['a'], c['b']) if q in DRAWN_PLUG}
        own |= {k for k in plugs if k.startswith(f'inline_{rid}_')}      # Dec 4: its own fuse / XT30 pair / Wagos sit on it
        for q_ in (c['a'], c['b']):                                       # a converter lead leaves its pigtail's four wires (all drawn)
            if q_.startswith(('c12v_', 'c19v_')):
                own |= {k for k in names if k.startswith('wire_') and f'conv_{q_[1:4]}' in k}
        q, sl = samples(path)
        rr = radii(rid, sl)
        r0 = np.nanmax(rr)
        keep = (sl > r0 + 1.5) & (sl < sl[-1] - r0 - 1.5) & ~np.isnan(rr)   # its two ends sit against their plugs
        q, rr = q[keep], rr[keep]
        d, ix = tree.query(q, k=12)
        best = (1e9, None)
        for col in range(d.shape[1]):
            for dd, j, r in zip(d[:, col], ix[:, col], rr):
                lb = names[I[j]]
                if lb in own:
                    continue
                cl = float(dd) - r
                if lb.startswith('inline_'):                          # another lead's inline connector: they lie in one bundle
                    if cl < 0:
                        over_inline.setdefault(rid, set()).add(lb)
                    continue
                if lb.startswith('env_d435_fov'):
                    if cl < 0:
                        fov_hits[rid] = lb
                    continue
                if cl < best[0]:
                    best = (cl, lb)
        static[rid] = dict(min_mm=round(best[0], 2), against=best[1])
        hits = []
        for p_ in q[::6]:
            v = b.Vector(*p_)
            for nm, s_, bb in zip(names, shapes, bbs):
                if nm in own or nm.startswith('inline_') or not (bb.min.X <= p_[0] <= bb.max.X and bb.min.Y <= p_[1] <= bb.max.Y and bb.min.Z <= p_[2] <= bb.max.Z):
                    continue
                if s_.is_inside(v):
                    hits.append(nm)
        if hits:
            inside[rid] = sorted(set(hits))
    rep['leads_static_clearance_mm'] = dict(per_lead=static, under_0=[k for k, v in static.items() if v['min_mm'] < -0.05],
                                            under_2=[k for k, v in static.items() if v['min_mm'] < 2.0],
                                            centreline_inside_a_part=inside, in_d435_fields=fov_hits,
                                            over_another_leads_inline={k: sorted(v) for k, v in over_inline.items()},
                                            note='centreline samples every 0.5 mm to the nearest surface sample of any part (~1 per mm2, +-0.3 mm) minus '
                                                 "the lead's radius; its own two plugs and its last r + 1.5 mm at each end left out")
    import electrical as EL
    devs = ('computer', 'servo_adapter', 'display', 'mic_array', 'env_lidar', 'battery', 'carrier_pcb') + tuple(EL.BLOCKS) + tuple(f'bracket_{k}' for k in EL.BLOCKS)   # a plug on its own device is not a clash
    ov = {}
    for a, sa in plugs.items():
        for c_, sc in dict(world, **fov).items():
            if c_ in devs:
                continue
            if W.near(sa, sc, 0.0):
                v = W.overlap(sa, sc)
                if v > 0.05:
                    ov[f'{a} / {c_}'] = round(v, 2)
    pk = list(plugs)
    chain = {'lead_battery_xt90', 'plug_xt90_pair', 'lead_pb_xt90', 'plug_battery_balance', 'battery', 'strap_battery_0', 'strap_battery_1'}
    for n, a in enumerate(pk):
        for c_ in pk[n + 1:]:
            if {a, c_} <= chain:
                continue
            if W.near(plugs[a], plugs[c_], 0.0):
                v = W.overlap(plugs[a], plugs[c_])
                if v > 0.05:
                    ov[f'{a} / {c_}'] = round(v, 2)
    rep['plugs_overlap_mm3'] = ov
    ids = list(paths)
    trees = {k: cKDTree(samples(paths[k])[0]) for k in ids}
    shared = {}
    for n, a in enumerate(ids):
        for c_ in ids[n + 1:]:
            d, _ = trees[c_].query(trees[a].data)
            g = float(d.min()) - lead_r(a) - lead_r(c_)
            if g < 0:
                shared[f'{a} / {c_}'] = round(g, 1)
    rep['leads_sharing_a_path'] = dict(pairs=shared, note='negative = the two drawn tubes overlap by that much: built, they lie side by side in one bundle')
    mov = {}
    for pose in ('droop', 'nominal', 'bump'):                           # v15: the pods' moving parts (and what drops out with them) per pose
        mshapes, mnames = [], []
        for name, sh in pods.items():
            for kk, s_ in sh.items():
                if kk.startswith((pose + '/', 'static/')):
                    mshapes.append(s_)
                    mnames.append(f'{name}/{kk}')
        Pm, Im = surface_points(mshapes, 0.5)
        tm = cKDTree(Pm)
        for rid, path in paths.items():
            q, sl = samples(path)
            rr = radii(rid, sl)
            m_ = ~np.isnan(rr)
            if rid.startswith('M_'):                                    # its fixed leg and loop ride with its own fork, then 20 mm more
                m_ &= sl > leg_len[rid[2:]] + 20.0
            q, rr = q[m_], rr[m_]
            if not len(q):                                              # all of it rides with its fork (a short motor lead)
                continue
            d, ix = tm.query(q)
            m = int(np.argmin(d - rr))
            cl = float(d[m] - rr[m])
            if rid not in mov or cl < mov[rid]['min_mm']:
                mov[rid] = dict(min_mm=round(cl, 2), against=mnames[Im[ix[m]]], pose=pose)
    rep['moving_pods_min_mm'] = dict(per_lead=mov, under_4mm={k: v for k, v in mov.items() if v['min_mm'] < 4.0},
                                     note='fork, wheel, motor, rings, retainer, plungers in droop / nominal / bump, and the hangers and beam (they drop '
                                          "out with the pod); a motor lead's fixed leg on its fork and its first 20 mm of service loop past the tie are left "
                                          'out; samples +-0.4 mm')
    occ = np.load(HR.arm_cache())['occ']
    ta = cKDTree(HR.ORG + (np.argwhere(occ) + 0.5) * HR.PITCH)
    arm = {}
    for rid, path in paths.items():
        q, sl = samples(path)
        rr = radii(rid, sl)
        d, _ = ta.query(q[~np.isnan(rr)])
        arm[rid] = round(float((d - rr[~np.isnan(rr)]).min()) - HR.PITCH * math.sqrt(3) / 2, 1)
    rep['arm_sweep_min_mm'] = dict(per_lead=arm, min=min(arm.values()), under_4mm={k: v for k, v in arm.items() if v < 4.0},
                                   note='to the nearest swept-arm cell centre minus half its diagonal and the lead radius (a lower bound on the grid)')
    sup = lidar_supports()
    band = {}
    for rid, path in paths.items():
        q, sl = samples(path)
        r = radii(rid, sl)
        r = np.where(np.isnan(r), 4.0, r)                                  # an inline item (fuse, XT30 pair, Wago): about 4 mm half height
        m_ = np.abs(q[:, 2] - F.LIDAR['plane']) <= 3.0 + r
        q, r = q[m_], r[m_]
        if not len(q):
            continue
        dist = np.hypot(q[:, 0] - F.LIDAR_X, q[:, 1])
        brg = np.degrees(np.arctan2(q[:, 1], q[:, 0] - F.LIDAR_X))
        half = np.degrees(np.arctan(r / dist))
        hid = np.zeros(len(q), bool)
        margin = None
        for s_ in sup:
            off = np.abs(((brg - s_['bearing'] + 180) % 360) - 180) + half
            hid |= off <= s_['shadow_deg'] / 2 + 1e-6
            if (off < 10).all():
                margin = round(float(s_['shadow_deg'] / 2 - off.max()), 2)
        lo, hi = brg[~hid] - half[~hid], brg[~hid] + half[~hid]
        band[rid] = dict(samples=int(len(q)), outside_fin_shadows=int((~hid).sum()),
                         blind_added_deg=round(float(hi.max() - lo.min()), 2) if (~hid).any() else 0.0, shadow_margin_deg=margin)
    rep['scan_band'] = dict(per_lead=band, blind_added_deg=round(sum(v['blind_added_deg'] for v in band.values()), 2),
                            note="a lead's full width, as the lidar sees it, wherever its centreline is within 3 mm + r of the scan plane; inside a fin's "
                                 "shadow it adds nothing (margin: deg of the shadow's half width left beside the lead)")
    rep['bends_under_allowed'] = {k: dict(tightest=v['tightest_bend_r'], allowed=v['bend_r_allowed'], n=v['bends_under_allowed'])
                                  for k, v in info.items() if v['bends_under_allowed']}
    return rep


def b_sphere(c, r):
    import build123d as b
    return b.Solid.make_sphere(r).moved(b.Location(tuple(float(v) for v in c)))


def colour(k):
    if k.startswith('lead_M_'):
        return (0.85, 0.15, 0.15)
    if k.startswith(('lead_CAN', 'lead_IMU', 'lead_TEENSY')):
        return (0.15, 0.55, 0.85)
    if k.startswith(('lead_PC19', 'lead_ARM12', 'lead_SERVO12', 'lead_5V', 'lead_battery', 'lead_pb')):
        return (0.9, 0.55, 0.1)
    if k.startswith('lead_'):
        return (0.2, 0.2, 0.22)
    return (0.95, 0.95, 0.3)


def render(items):
    """the harness with the second floor, the electronics and the chassis (pods nominal), from above front-right and rear-left; plan"""
    import pod_lean as L
    import upper as U
    printed, bought, vendor, hw, _ = U.build()
    ctx = {k: v for k, v in dict(printed, **bought).items() if k.startswith(('floor2', 'computer', 'battery', 'power', 'mcu', 'riser_arm', 'servo',
                                                                              'imu', 'bracket_imu', 'plug_', 'd435', 'post_', 'bracket_battery'))}
    allc = {}
    for k, s in dict(ctx, **items).items():
        try:
            s.tessellate(0.6, 0.4)
            allc[k] = s
        except Exception:                                                  # noqa: BLE001
            print('render: skipped (does not tessellate)', k, flush=True)
    cf = lambda k: colour(k) if k in items else (U.colour(k) if not k.startswith('floor2') else (0.82, 0.84, 0.88))   # noqa: E731
    L.iso(allc, VAL / 'harness_iso_rear_right.png', 225 + 90, 35, 'harness over the second floor (from the rear right): leads red motor, '
          'orange power, blue MCU, black USB / video', cf, tol=0.6)
    L.iso(allc, VAL / 'harness_iso_front_left.png', 45 + 90, 35, 'harness over the second floor (from the front left)', cf, tol=0.6)


def export(items):
    from step_colour import write_step
    OUT.mkdir(parents=True, exist_ok=True)
    write_step({k: (s, colour(k)) for k, s in items.items()}, OUT / 'harness_review.step', 'harness')


def main(stage):
    VAL.mkdir(parents=True, exist_ok=True)
    if stage == 'ties':
        ties_stage()
        return
    if stage == 'grid':
        grid_stage()
        return
    if stage in ('build', 'check', 'render', 'all'):
        items, info, paths = build()
        print(len(items), 'harness items', json.dumps(info, indent=0)[:3000], flush=True)
        if stage in ('check', 'all'):
            rep = check(items, info, paths)
            (VAL / 'checks.json').write_text(json.dumps(rep, indent=1), encoding='utf-8')
            print(json.dumps({k: v for k, v in rep.items() if k != 'leads'}, indent=1)[:6000], flush=True)
        if stage in ('render', 'all'):
            render(items)
            export(items)
        if stage != 'all':
            return
    if stage in ('power', 'all', 'inventory'):
        pw = power_budget()
        (VAL / 'power.json').write_text(json.dumps(pw, indent=1), encoding='utf-8')
        print(json.dumps({k: pw[k] for k in ('rails', 'converters', 'battery')}, indent=1))
    if stage in ('inventory', 'all'):
        rf = VAL / 'routes.json'
        routes = json.loads(rf.read_text())['runs'] if rf.exists() else {}
        rows = inventory(routes)
        (VAL / 'inventory.json').write_text(json.dumps(dict(ports=ports(), connections=rows), indent=1), encoding='utf-8')
        print(md_table(rows, [('id', lambda r: r['id']), ('from', lambda r: r['a']), ('to', lambda r: r['b']), ('lead', lambda r: r.get('lead')),
                               ('mm', lambda r: r.get('length_mm'))]))


if __name__ == '__main__':
    main(sys.argv[1] if sys.argv[1:] else 'inventory')
