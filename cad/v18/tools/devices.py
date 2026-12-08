"""Electronics device envelopes and real-size plugs for the upper robot (upper.py). Envelopes only (boxes, real-size plug overmolds and
their bent leads), not detail CAD. Every size, mass and port position marked est / ASSUMED / VERIFY is unconfirmed.
(The device inventory of cad/v11-v13's layout_study.py, without the layout search itself.)
"""
import sys
from pathlib import Path

import numpy as np
import build123d as b
from shapely import union_all
from shapely.geometry import MultiPoint, box as sbox

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pod as P                                                        # noqa: E402
import wheel_motor as W                                                # noqa: E402

# ---- connectors: real-size plug overmold + its lead leaving straight, a 90 deg bend at the allowed radius, then 30 mm -----------------
PLUGS = {   # overmold w x h x depth out of the panel, lead OD, bend radius (~5 x OD) -- all VERIFY against the bought cables
    'usb_a3': (16.0, 8.5, 30.0, 4.6, 23.0), 'usb_a2': (15.0, 8.0, 28.0, 3.8, 19.0), 'usb_c': (12.0, 7.0, 25.0, 5.0, 25.0),
    'micro_b': (11.0, 7.0, 25.0, 3.8, 19.0), 'dc_barrel': (10.0, 10.0, 32.0, 4.5, 15.0), 'hdmi': (21.0, 11.0, 38.0, 7.0, 35.0),
    'xt90': (21.0, 16.0, 30.0, 10.0, 30.0), 'xt30': (10.0, 6.0, 20.0, 5.0, 15.0),
    # Dec 3: right-angle (90 deg) plugs, drawn as a short overmold and a tight turn: the M5's front has 40 mm to the servo adapter's board
    'usb_a3_ra': (16.0, 8.5, 14.0, 4.6, 6.0), 'usb_c_ra': (12.0, 7.0, 12.0, 5.0, 6.0), 'dc_barrel_ra': (10.0, 10.0, 14.0, 4.5, 5.0)}


def plug(kind, turn, straight=3.0):
    """local frame: panel at x = 0, plug out along +x, centre at y = z = 0; the lead runs `straight` past the overmold, then bends toward
    `turn` ('+y', '-y', '+z', '-z')"""
    w, h, dpt, od, R = PLUGS[kind]
    s = P.box(0, dpt, -w / 2, w / 2, -h / 2, h / 2)
    x0 = dpt + straight
    lead = W.along_x(od / 2, dpt - 0.5, x0)
    ax = {'+y': (0, 1, 0), '-y': (0, -1, 0), '+z': (0, 0, 1), '-z': (0, 0, -1)}[turn]
    n = np.array(ax, float)
    centre = np.array([x0, 0, 0]) + R * n
    axis_dir = np.cross([1, 0, 0], n)                                   # bend axis
    circ = b.Face(b.Wire.make_circle(od / 2, b.Plane(origin=(x0, 0, 0), z_dir=(1, 0, 0))))
    bend = b.revolve(circ, b.Axis(tuple(centre), tuple(axis_dir)), 90)
    end = centre + R * np.array([1, 0, 0])
    tail = b.Solid.make_cylinder(od / 2, 15.0, b.Plane(origin=tuple(end), z_dir=tuple(n)))
    return s + lead + bend + tail


def on_face(shape, face, at):
    """move a plug built at the origin (out along +x) onto a device face: face in '+x','-x','+y','-y'; at = (u, z) along the face"""
    rot = {'+x': 0, '+y': 90, '-x': 180, '-y': 270}[face]
    return shape.rotate(b.Axis.Z, rot), rot


# ---- devices: local frame, centred on the footprint, z from the device's underside --------------------------------------------------
def dev_box(l, w, h):
    return P.box(-l / 2, l / 2, -w / 2, w / 2, 0, h)


def device(name, size, mass, ports=(), zones=(), note=''):
    """size (l along local x, w, h); ports: (kind, face, u, z, turn, label); zones: (face, depth) plain keep-outs"""
    l, w, h = size
    body = dev_box(l, w, h)
    plugs = []
    for kind, face, u, z, turn, label in ports:
        pl = plug(kind, turn)
        rot = {'+x': 0, '+y': 90, '-x': 180, '-y': 270}[face]
        off = {'+x': (l / 2, u), '+y': (-u, w / 2), '-x': (-l / 2, -u), '-y': (u, -w / 2)}[face]
        plugs.append((label, pl.rotate(b.Axis.Z, rot).moved(b.Location((off[0], off[1], z)))))
    fp = [MultiPoint(np.array([[q.X, q.Y] for q in s.tessellate(0.5, 0.5)[0]])).convex_hull for _, s in plugs]
    fp.append(sbox(-l / 2, -w / 2, l / 2, w / 2))
    for face, dpt in zones:
        fp.append({'+x': sbox(l / 2, -w / 2, l / 2 + dpt, w / 2), '-x': sbox(-l / 2 - dpt, -w / 2, -l / 2, w / 2),
                   '+y': sbox(-l / 2, w / 2, l / 2, w / 2 + dpt), '-y': sbox(-l / 2, -w / 2 - dpt, l / 2, -w / 2)}[face])
    return dict(name=name, size=size, mass=mass, body=body, plugs=plugs, fp=union_all(fp), note=note)


# ---- the computer (Dec 3, Fernando: GMKtec M5 Ultra, Ryzen 7 7730U) ------------------------------------------------------------------
# 128.8 wide (its panels) x 127 deep x 47.8 tall, 528 g (maker / retailers). Device frame: +x = the front panel, y across it, z from its
# underside. Port positions are read off the maker's product photo (front: power button, 3.5 mm jack, USB-C, 2 x USB-A 3.2; rear: lock slot,
# a stacked USB-A pair, HDMI under DP, 2 x 2.5 GbE, DC jack) to +/- 3 mm or so: ASSUMED, VERIFY on the unit (which rear USB-A is 3.2 or 2.0
# too: the listing says 2 x USB 3.2 + 2 x USB 2.0 in all).
PC = dict(size=(127.0, 128.8, 47.8), mass=0.528, label='GMKTEC M5 ULTRA',
          note='GMKtec NucBox M5 Ultra (Ryzen 7 7730U) 128.8 x 127 x 47.8, 528 g (maker); port positions ASSUMED from its photo (VERIFY)')
# (harness port, face, y, z, opening (w, h) or ('o', dia), plug kind or None, the lead's turn in robot terms, what plugs in)
PC_PORTS = (
    (None, '+x', -49.0, 24.0, ('o', 9.0), None, None, 'power button'),
    (None, '+x', -40.0, 24.0, ('o', 6.0), None, None, '3.5 mm audio'),
    # front: straight plugs (Dec 3, later: the servo board left the riser's back, which is now at x 100; the IMU moved 38 forward)
    ('pc_usb3_1', '+x', -28.0, 24.0, (9.0, 3.4), 'usb_c', '-y', 'USB-C (3.2, DP alt): the D435 (a USB-C to C lead)'),
    ('pc_usb3_2', '+x', -12.0, 24.0, (13.2, 5.6), 'usb_a3', '-y', 'USB-A 3.2: the Teensy'),
    ('pc_usbc', '+x', 5.0, 24.0, (13.2, 5.6), 'usb_a3', '+y', "USB-A 3.2: the USB hub's uplink"),
    (None, '-x', 46.0, 10.0, (7.0, 3.0), None, None, 'lock slot'),
    ('pc_usb2_2', '-x', 33.0, 14.0, (13.2, 5.6), 'usb_a2', '+y', "rear USB-A (lower, blue in the photo): the lidar's adapter (turning +y: the HDMI is at its height)"),
    ('pc_usb2_1', '-x', 33.0, 33.0, (13.2, 5.6), 'usb_a2', '-y', 'rear USB-A (upper): the mic array'),
    ('pc_hdmi', '-x', 10.0, 14.0, (15.0, 5.6), 'hdmi', '+z', 'HDMI: the face display'),
    (None, '-x', 10.0, 33.0, (16.5, 5.6), None, None, 'DisplayPort (spare)'),
    (None, '-x', -10.0, 23.0, (16.0, 13.5), None, None, '2.5 GbE (spare)'),
    (None, '-x', -31.0, 23.0, (16.0, 13.5), None, None, '2.5 GbE (spare)'),
    ('pc_dc', '-x', -51.0, 23.0, ('o', 8.0), 'dc_barrel', '-y', 'DC in, 19 V (straight: the main switch moved to the rear-right corner)'),
)
PORT_DEPTH = 3.0                                                        # the openings, cut this deep into the envelope


PC_STRAIGHT = {'pc_usb3_2': 9.0}   # Dec 3, later: the Teensy's lead runs 9 mm straight before it bends -y, outside the D435's USB-C lead
                                  # (both turn -y: at 3 mm their runs were 3 mm apart, the leads 5 mm thick)


def pc_plug_end(kind, turn_local, straight=3.0):
    """plug frame (out along +x): the lead's tail end and its direction (plug())"""
    w, h, dpt, od, R = PLUGS[kind]
    n = np.array({'+y': (0, 1, 0), '-y': (0, -1, 0), '+z': (0, 0, 1), '-z': (0, 0, -1)}[turn_local], float)
    return np.array([dpt + straight + R, 0, 0]) + (R + 15.0) * n, n


def computer():
    """the M5 Ultra: an envelope with its panels' openings, the plugs (+ bent leads) on the ports in use, and pc_leads: harness port ->
    (lead end, direction) in the device frame"""
    l, w, h = PC['size']
    body = dev_box(l, w, h)
    plugs, ends = [], {}
    for hp, face, y, z, op, kind, turn, what in PC_PORTS:
        sx = 1 if face == '+x' else -1
        xf = sx * l / 2
        if op[0] == 'o':
            cut = b.Solid.make_cylinder(op[1] / 2, 2 * PORT_DEPTH, b.Plane(origin=(xf - sx * PORT_DEPTH, y, z), z_dir=(sx, 0, 0)))
        else:
            cut = P.box(xf - PORT_DEPTH, xf + PORT_DEPTH, y - op[0] / 2, y + op[0] / 2, z - op[1] / 2, z + op[1] / 2)
        body = body - cut
        if kind is None:
            continue
        tl = turn if sx > 0 or turn[1] == 'z' else {'+y': '-y', '-y': '+y'}[turn]      # the rear plug is the front one turned 180 deg
        rot = 0 if sx > 0 else 180
        st = PC_STRAIGHT.get(hp, 3.0)
        plugs.append((what, plug(kind, tl, st).rotate(b.Axis.Z, rot).moved(b.Location((xf, y, z)))))
        e, n = pc_plug_end(kind, tl, st)
        if sx < 0:
            e, n = e * np.array([-1, -1, 1]), n * np.array([-1, -1, 1])
        ends[hp] = (e + np.array([xf, y, z]), n, kind, what)
    d = device('computer', PC['size'], PC['mass'], zones=[('+x', 12.0)], note=PC['note'])
    fp = [MultiPoint(np.array([[q.X, q.Y] for q in s.tessellate(0.5, 0.5)[0]])).convex_hull for _, s in plugs]
    d.update(body=body, plugs=plugs, fp=union_all(fp + [d['fp']]), pc_leads=ends)
    return d


def devices():
    return [
        computer(),
        device('battery', (136.0, 46.0, 43.0), 0.558, zones=[('+x', 50.0), ('-x', 8.0)],
               note='HRB 6S 3300 mAh 136 x 46 x 43, 558 g (Fernando, Nov 16; components/battery); keep-outs: XT90 pigtail bend (connector VERIFY) + the mated pair + balance lead in line at one end (50)'),
        device('power', (130.0, 70.0, 32.0), 0.35,
               zones=[('-x', 40.0), ('+x', 30.0), ('+y', 10.0), ('-y', 10.0)],
               note='est (keep-outs: 6S lead in 40, motor XT30 leads out 30): fuse, e-stop contactor, current sensor, 19 V / 100 W buck (PC), 12 V / 8 A buck (arm), 5 V buck, motor distribution'),
        device('mcu', (100.0, 65.0, 25.0), 0.08, ports=[('micro_b', '-x', 20, 12, '+z', 'Teensy USB')], zones=[('+x', 25.0), ('+y', 20.0)],
               note='est: Teensy 4.1 carrier: CAN transceivers, BNO085, ELRS receiver, buzzer, bumper / e-stop inputs; CAN + 12 V headers'),
        device('servo_adapter', (45.0, 35.0, 15.0), 0.02, ports=[('usb_c', '-x', 0, 8, '+z', 'USB')], zones=[('+x', 25.0)],
               note='Waveshare Bus Servo Adapter (A) est; SO-101 bus + 12 V in'),
    ]
