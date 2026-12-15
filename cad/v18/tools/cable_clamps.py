"""v18 cable clamps for the 10 mm M3 grid (Dec 14 2026, Fernando: "design several different types of cable clamps that will work with the
hole pattern we have. For thick cable, for thin cable, flat plates, ones that fit on diagonal of the holes ... For the upper deck I can't
really put zip ties because I can't reach around easily so cable clamps with screws will work better. I want 5-8 different types that I
can 3d print quickly").

    python -B cable_clamps.py          (omni-robot-sim interpreter, from tools/; a few seconds)

Writes step_export/cable_clamps/<type>.step (one solid each, in its print orientation: the face that meets the floor on the bed) and
validation/cable_clamps/ (clamps.json, a render of the set on a patch of the grid with cables and screws).

The grid (upper.FLOOR_PITCH, chassis_mid's ACC_PITCH): M3 pilots 10 mm apart on floor 2 (the 10 mm plate, Ø2.9 the whole depth) and on
the deck (20 mm: Ø3.2 then Ø2.9). So every clamp's holes are a whole number of cells apart (10, 20, 30, 40), or on the cells' diagonal
(14.14 = one cell, 28.28 = two): a clamp turned 90 deg still lands on holes. Holes Ø3.4 (pass), M3 pan heads (Ø6.5 x 2.5) on a flat seat.
Screws: the clamp's thickness at the hole + 9 mm of thread in floor 2 (<= 10: the Dec 4 rule) -> M3 x 12 on a 3 mm flange; on the 20 mm
deck use the same length + 8 (M3 x 20 on a 3 mm flange: 7 mm into the deck's Ø2.9 half).

Saddles grip by squeeze: the channel is SQUEEZE lower than the cable, so the flanges stand that far off the floor until the screws pull
them down and the arch presses the jacket. A cable outside a channel's range takes the next size (or a reprint with its own d).
Nominal CAD; nothing printed or tested.
"""
import json
import math
import sys
from pathlib import Path

import build123d as b

sys.path.insert(0, str(Path(__file__).resolve().parent))
from dims import M3_CLR                                                # noqa: E402
from step_colour import write_part, write_step                         # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'step_export' / 'cable_clamps'
VAL = ROOT / 'validation' / 'cable_clamps'
PITCH = 10.0
DIAG = PITCH * math.sqrt(2.0)
HEAD_D, HEAD_H = 6.5, 2.5                                              # the shallow hex-drive M3 pan head
FLANGE_T = 3.0
SQUEEZE = 0.6                                                          # the channel this much lower than the cable
WALL = 2.4                                                             # the arch's wall (6 perimeters of 0.4)
END = 5.0                                                              # flange past a hole's centre
THREAD = 9.0                                                           # into floor 2's 10 mm plate
COLOUR = (0.33, 0.33, 0.36)


STD_L = (8, 10, 12, 14, 16, 20)                                       # M3 pan-head lengths to buy


def screw_len(t):
    """the stock length whose thread in floor 2 (L - t) is nearest 9 mm, within 6..10"""
    ok = [L for L in STD_L if 6.0 <= L - t <= 10.0]
    return min(ok, key=lambda L: abs(L - t - THREAD))


def box(x0, x1, y0, y1, z0, z1):
    return b.Box(x1 - x0, y1 - y0, z1 - z0).moved(b.Location(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)))


def ycyl(r, y0, y1, x, z):
    """a cylinder along y (the cable's axis)"""
    return b.Solid.make_cylinder(r, y1 - y0, b.Plane(origin=(x, y0, z), z_dir=(0, 1, 0)))


def zcyl(r, z0, z1, x, y):
    return b.Solid.make_cylinder(r, z1 - z0, b.Plane(origin=(x, y, z0), z_dir=(0, 0, 1)))


def stadium(L, w, t):
    """a flat bar L x w, its ends round (plan), z 0..t, centred on the origin, long along x"""
    r = w / 2
    return box(-L / 2 + r, L / 2 - r, -r, r, 0, t) + zcyl(r, 0, t, -L / 2 + r, 0) + zcyl(r, 0, t, L / 2 - r, 0)


def holes(s, xs, t_top):
    for x in xs:
        s = s - zcyl(M3_CLR / 2, -1.0, t_top + 1.0, x, 0.0)
    return s


def check_head_seat(xs, edge):
    """each head's edge clear of the arch (its outer x edge `edge`) by 0.5"""
    for x in xs:
        if abs(x) - HEAD_D / 2 < edge + 0.5:
            raise ValueError(f'hole at {x}: the head meets the arch (arch edge {edge:.1f})')


def saddle(d, span, w, wall=WALL):
    """a two-screw saddle over one cable of Ø d (along y); holes along x at +-span/2"""
    rc = d / 2
    zc = rc - SQUEEZE                                                  # the channel's centre (its top d - SQUEEZE)
    ro = rc + wall
    check_head_seat((-span / 2, span / 2), ro)
    s = stadium(span + 2 * END, w, FLANGE_T)
    s = s + box(-ro, ro, -w / 2, w / 2, 0, zc) + ycyl(ro, -w / 2, w / 2, 0, zc)
    s = s - box(-rc, rc, -w, w, -1.0, zc) - ycyl(rc, -w, w, 0, zc)
    return holes(s, (-span / 2, span / 2), FLANGE_T), dict(cable_d=d, holes_mm=round(span, 2), width=w, screws='2 x M3 x 12')


def comb(d, n, pitch, span, w):
    """a two-screw clamp over n parallel cables of Ø d, pitch apart (along y): a flat bridge with n channels"""
    rc = d / 2
    zc = rc - SQUEEZE
    half = (n - 1) * pitch / 2 + rc + WALL
    check_head_seat((-span / 2, span / 2), half)
    top = zc + rc + WALL
    s = stadium(span + 2 * END, w, FLANGE_T) + box(-half, half, -w / 2, w / 2, 0, top)
    for i in range(n):
        x = -(n - 1) * pitch / 2 + i * pitch
        s = s - box(x - rc, x + rc, -w, w, -1.0, zc) - ycyl(rc, -w, w, x, zc)
    return holes(s, (-span / 2, span / 2), FLANGE_T), dict(cable_d=d, channels=n, channel_pitch=pitch, holes_mm=span, width=w,
                                                            screws='2 x M3 x 12')


def flat_plate(gap, slot_w, span, w):
    """a flat plate over flat cable, a ribbon or wires side by side: a pocket gap - SQUEEZE deep across its underside, slot_w wide"""
    t = gap - SQUEEZE + 2.0                                            # 2 mm of roof over the pocket
    check_head_seat((-span / 2, span / 2), slot_w / 2)
    s = stadium(span + 2 * END, w, t)
    s = s - box(-slot_w / 2, slot_w / 2, -w, w, -1.0, gap - SQUEEZE)
    L = screw_len(t)
    return holes(s, (-span / 2, span / 2), t), dict(gap=gap, pocket_w=slot_w, holes_mm=span, width=w, thickness=round(t, 1),
                                                     screws=f'2 x M3 x {L}')


def tie_anchor(span, w, h, tie=(5.2, 2.0)):
    """a screw-down block with a zip-tie tunnel across it (along y): the tie goes through it and round the cable on top; nothing to reach
    round under the floor"""
    s = stadium(span + 2 * END, w, h)
    tw, th = tie
    s = s - box(-tw / 2, tw / 2, -w, w, (h - th) / 2, (h + th) / 2)
    s = s - box(-tw / 2 - 0.4, tw / 2 + 0.4, -w / 2 - 1, -w / 2 + 0.6, (h - th) / 2 - 0.4, (h + th) / 2 + 0.4)   # flared ends: the tie's
    s = s - box(-tw / 2 - 0.4, tw / 2 + 0.4, w / 2 - 0.6, w / 2 + 1, (h - th) / 2 - 0.4, (h + th) / 2 + 0.4)     # tip finds the tunnel
    s = s - ycyl(3.0, -w, w, 0, h + 1.8)                               # a cradle on top for the cable
    L = screw_len(h)
    return holes(s, (-span / 2, span / 2), h), dict(tie_max=f'{tw - 0.2} x {th - 0.2}', holes_mm=span, width=w, height=h,
                                                     screws=f'2 x M3 x {L}')


# the set: (name, builder, args, what it is for). d: the cable's outer Ø (the harness's LEADS: signal pairs 3-4, USB 2 ~4.5, USB 3 /
# USB-C ~5-6, 18 AWG pair ~6.5, 12 AWG pair ~9-10, the drives' bundle ~14-16)
TYPES = [
    ('A_saddle_thin_d4', saddle, (4.0, 2 * PITCH, 8.0), 'thin: one signal lead, an I2C / CAN pair, USB 2 (Ø3.5-4.5); holes 20 apart'),
    ('B_saddle_medium_d6p5', saddle, (6.5, 2 * PITCH, 10.0), 'medium: an 18 AWG pair, USB 3 / USB-C (Ø6-7); holes 20 apart'),
    ('C_saddle_thick_d10', saddle, (10.0, 3 * PITCH, 12.0), 'thick: a 12 AWG pair, HDMI (Ø9-10.5); holes 30 apart'),
    ('D_saddle_bundle_d16', saddle, (16.0, 4 * PITCH, 14.0, 3.0), 'bundle: several leads together, the drives\' bundle (Ø14-16); holes 40 apart'),
    ('E_saddle_diagonal_d6p5', saddle, (6.5, 2 * DIAG, 10.0), 'diagonal: holes 28.3 apart on the grid\'s diagonal, the cable at 45 deg (Ø6-7)'),
    ('F_comb_3x_d4', comb, (4.0, 3, 7.0, 4 * PITCH, 10.0), 'comb: three thin leads side by side in their own channels (Ø3.5-4.5); holes 40 apart'),
    ('G_flat_plate_20x2p5', flat_plate, (2.5, 20.0, 3 * PITCH, 12.0), 'flat plate: ribbon, flat USB, wires laid flat, up to 20 wide x 2.5 thick; holes 30 apart'),
    ('H_tie_anchor', tie_anchor, (2 * PITCH, 10.0, 5.0), 'tie anchor: a zip tie through the block and round the cable on top (any Ø, a bundle); holes 20 apart'),
]


def build():
    out, rep = {}, {}
    for name, fn, args, what in TYPES:
        s, info = fn(*args)
        s = s & box(-100, 100, -100, 100, 0.0, 100)                    # flat on the bed: nothing under z 0 (the arch's circle dips below)
        s = s.clean()
        if len(s.solids()) != 1 or not s.is_valid:
            raise RuntimeError(f'{name}: {len(s.solids())} solids, valid {s.is_valid}')
        bb = s.bounding_box()
        out[name] = s
        rep[name] = dict(info, what=what, size_mm=[round(bb.size.X, 1), round(bb.size.Y, 1), round(bb.size.Z, 1)],
                         volume_cm3=round(s.volume / 1000, 2), print='as written: the floor face on the bed, no supports')
    return out, rep


def demo(parts, rep):
    """the set laid on a patch of the grid with its cables (grey) and screws (magenta), for the render"""
    items = {}
    plate = box(-20, 200, -20, 70, -10, 0)
    for i in range(-1, 21):
        for j in range(-1, 7):
            plate = plate - zcyl(1.45, -11, 1, i * PITCH, j * PITCH)
    items['floor'] = plate
    spots = [(20, 0), (70, 0), (130, 0), (180, 0), (20, 40), (80, 40), (130, 50), (180, 50)]   # each clamp's centre on a grid point
    for (name, s), (x, y) in zip(parts.items(), spots):
        rot = 45 if 'diagonal' in name else 0
        loc = b.Location((x, y, 0), (0, 0, 1), rot)
        items[name] = s.moved(loc)
        info = next(t for t in TYPES if t[0] == name)
        args = info[2]
        if info[1] in (saddle,):
            d = args[0]
            items[f'cable_{name}'] = ycyl(d / 2, -30, 30, 0, d / 2).moved(loc)
        elif info[1] is comb:
            d, n, p = args[0], args[1], args[2]
            for k in range(n):
                items[f'cable_{name}_{k}'] = ycyl(d / 2, -30, 30, -(n - 1) * p / 2 + k * p, d / 2).moved(loc)
        elif info[1] is flat_plate:
            items[f'cable_{name}'] = box(-9, 9, -30, 30, 0, args[0]).moved(loc)
        else:
            items[f'cable_{name}'] = ycyl(4.0, -30, 30, 0, args[2] + 4.0).moved(loc)
        r = rep[name]
        span = r['holes_mm']
        top = r.get('height', r.get('thickness', FLANGE_T))
        for sx in (-span / 2, span / 2):
            head = zcyl(HEAD_D / 2, top, top + HEAD_H, sx, 0)
            items[f'screw_{name}_{sx}'] = head.moved(loc)
    return items


def render(parts, rep):
    import pod_lean as L
    items = demo(parts, rep)

    def col(k):
        if k.startswith('screw_'):
            return (0.85, 0.10, 0.75)
        if k.startswith('cable_'):
            return (0.12, 0.12, 0.12)
        if k == 'floor':
            return (0.92, 0.92, 0.90)
        return (0.95, 0.55, 0.10)
    L.iso(items, VAL / 'cable_clamps_iso.png', 30, 35, 'v18 cable clamps A-H on the 10 mm grid (screws magenta, cables black)', col, tol=0.2)
    L.iso({k: s.moved(b.Location(((i % 4) * 60.0, -(i // 4) * 40.0, 0))) for i, (k, s) in enumerate(parts.items())}, VAL / 'cable_clamps_parts.png',
          20, 25, 'the eight clamps as printed: A B C D (back row), E F G H (front row)', lambda k: (0.95, 0.55, 0.10), tol=0.2)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    VAL.mkdir(parents=True, exist_ok=True)
    parts, rep = build()
    for k, s in parts.items():
        write_part(s, COLOUR, OUT / f'{k}.step', k)
        print(k, rep[k]['size_mm'], rep[k]['screws'], flush=True)
    write_step({k: (s.moved(b.Location((i * 50.0, 0, 0))), COLOUR) for i, (k, s) in enumerate(parts.items())}, OUT / 'cable_clamps_all.step',
               'cable_clamps')
    (VAL / 'clamps.json').write_text(json.dumps(rep, indent=1), encoding='utf-8')
    render(parts, rep)
    print('wrote', OUT)


if __name__ == '__main__':
    main()
