"""cad/v17 M3 pilot coupon (Dec 2 2026, Fernando: M3 heads strip in long pilots; the friction heats the screw and softens the PLA. Test a
relief bore with only a short thread at its end against a full-length pilot, and tapping, from Ø2.8 to Ø3.5, 30 mm tall; then also the
clearance bore: Ø3.2, 3.4 and 3.6).
build123d; bench print, not part of the robot.

    python -B coupon_m3.py [build|check|export|render|all]        (omni-robot-sim interpreter)

A base plate with four rows of round bosses (Ø CM3_BOSS_D), CM3_H tall overall, pilots vertical (along the print axis, as the robot's are),
every hole through. Column n has pilot Ø CM3_D[n] (2.8 ... 3.5, engraved on the plate's front strip); the row's name is engraved on the left.
Screws go in from the top.
 * row S (straight): the pilot the whole 30 mm, as a long thread is drawn today: the friction case. Also the row to tap (M3 hand tap);
 * rows R3.6, R3.4, R3.2 (relief): a clearance bore of that Ø from the top, a 45 deg cone, then the pilot for the last CM3_THREAD mm, out at the
   bed face. The cone is the lead-in into the pilot, and with a step of 0.05-0.4 mm it prints in any orientation. The upper ~20 mm is also the
   clearance-hole test: the screw should drop through it by hand. A relief row has no boss where its pilot is not smaller than its clearance.
Every hole has a CM3_ENTRY chamfer at the top and a CM3_EXIT chamfer at the bed (elephant's foot). An M3 x 30 pan head reaches the bed face in
every row (its tip shows when it is fully in); shorter screws test row S for their length but do not reach a relief row's thread.
The first version (two rows, S and R3.6, same holes) is kept as step_export/coupon_m3/coupon_m3_2row.step.
Dimensions: dims.CM3_*. Nominal CAD; not printed.
"""
import json
import sys
from pathlib import Path

import numpy as np
import build123d as b

sys.path.insert(0, str(Path(__file__).resolve().parent))
import palette as PAL                                                  # noqa: E402
import wheel_motor as W                                                # noqa: E402
from dims import *                                                     # noqa: E402,F401,F403
from step_colour import write_part                                     # noqa: E402

OUT = W.ROOT / 'step_export' / 'coupon_m3'
VAL = W.ROOT / 'validation' / 'coupon_m3'
NAME = 'coupon_m3'
# rows, back (+y) to front: name -> (clearance Ø or None for the straight row, y of its axes)
_ROWS = [('S', None)] + [(f'R{c:.1f}', c) for c in CM3_RELIEF]
ROWS = {n: (c, ((len(_ROWS) - 1) / 2 - i) * CM3_PITCH_Y) for i, (n, c) in enumerate(_ROWS)}
XS = [i * CM3_PITCH_X for i in range(len(CM3_D))]
EDGE = 3.0                                                             # plate beyond the bosses (back and right)
LABEL_STRIP = 6.0                                                      # front strip for the column labels
LETTER_X = -CM3_BOSS_D / 2 - 7.0                                       # row names left of the first column
X0, X1 = LETTER_X - 6.0, XS[-1] + CM3_BOSS_D / 2 + EDGE
Y_BACK = max(y for _, y in ROWS.values()) + CM3_BOSS_D / 2 + EDGE
Y_FRONT = min(y for _, y in ROWS.values()) - CM3_BOSS_D / 2 - LABEL_STRIP
LABEL_Y = Y_FRONT + LABEL_STRIP / 2
CORNER_R = 3.0


def has_boss(d, clear):
    return clear is None or d < clear - 0.05


def cone(r0, r1, z0):
    """cone from radius r0 at z0 to r1 at z0 + |r1 - r0| (45 deg)"""
    h = max(abs(r1 - r0), 1e-3)
    return b.Cone(r0, r1, h, align=(b.Align.CENTER, b.Align.CENTER, b.Align.MIN)).moved(b.Location((0, 0, z0)))


def hole(d, clear):
    """the cutter for one hole on its own axis (z up from the bed); clear None = the straight pilot"""
    rp = d / 2
    if clear is None:
        bore = W.zcyl(rp, -1, CM3_H + 1)
        r_top = rp
    else:
        rc = clear / 2
        bore = W.zcyl(rp, -1, CM3_THREAD + 0.01) + cone(rp, rc, CM3_THREAD) + W.zcyl(rc, CM3_THREAD + (rc - rp) - 0.01, CM3_H + 1)
        r_top = rc
    entry = cone(r_top, r_top + CM3_ENTRY + 1, CM3_H - CM3_ENTRY)     # 45 deg, carried 1 mm past the top
    exit_ = cone(rp + CM3_EXIT + 1, rp, -1)                           # 45 deg, from 1 mm under the bed up to CM3_EXIT
    return bore + entry + exit_


def text(s, fs, x, y):
    depth = CM3_LABEL[1]
    t = b.extrude(b.Text(s, font_size=fs, align=(b.Align.CENTER, b.Align.CENTER)), amount=depth + 0.1)
    return t.moved(b.Location((x, y, CM3_BASE - depth)))


def build():
    plate = b.Box(X1 - X0, Y_BACK - Y_FRONT, CM3_BASE, align=(b.Align.MIN, b.Align.MIN, b.Align.MIN)).moved(b.Location((X0, Y_FRONT, 0)))
    plate = b.fillet([e for e in plate.edges() if e.geom_type.name == 'LINE' and abs(e.position_at(1).Z - e.position_at(0).Z) > 1], CORNER_R)
    blk = plate
    for clear, y in ROWS.values():
        for x, d in zip(XS, CM3_D):
            if has_boss(d, clear):
                blk = blk + W.zcyl(CM3_BOSS_D / 2, CM3_BASE - 0.01, CM3_H).moved(b.Location((x, y, 0)))
    for clear, y in ROWS.values():
        for x, d in zip(XS, CM3_D):
            if has_boss(d, clear):
                blk = blk - hole(d, clear).moved(b.Location((x, y, 0)))
    fs = CM3_LABEL[0]
    for x, d in zip(XS, CM3_D):
        blk = blk - text(f'{d:.1f}', fs, x, LABEL_Y)
    for name, (clear, y) in ROWS.items():
        blk = blk - text(name, fs * (1.5 if clear is None else 1.0), LETTER_X, y)
    blk.label = NAME
    return {NAME: blk}


def bore_d(c, x, y, z):
    """the hole's Ø measured on the solid: twice the distance from its axis at height z to the part"""
    return round(2 * W.min_dist(b.Vertex(x, y, z), c), 3)


def check(shapes):
    c = shapes[NAME]
    bb = c.bounding_box()
    rep = dict(part=dict(solids=len(c.solids()), valid=bool(c.is_valid), volume_cm3=round(c.volume / 1000, 2),
                         bbox=[round(v, 2) for v in bb.size]), holes={})
    for name, (clear, y) in ROWS.items():
        for x, d in zip(XS, CM3_D):
            if not has_boss(d, clear):
                continue
            r = dict(pilot_d=d, wall=round((CM3_BOSS_D - (clear or d)) / 2, 2))
            if clear is None:
                r.update(d_at_z5=bore_d(c, x, y, 5.0), d_at_z15=bore_d(c, x, y, 15.0), d_at_z25=bore_d(c, x, y, 25.0), thread_len=CM3_H)
            else:
                r.update(d_at_z5=bore_d(c, x, y, 5.0), d_at_z20=bore_d(c, x, y, 20.0), thread_len=CM3_THREAD,
                         cone_top_z=round(CM3_THREAD + (clear - d) / 2, 2))
            r['open_top_and_bed'] = W.overlap(W.zcyl(d / 2 - 0.05, -0.5, CM3_H + 0.5).moved(b.Location((x, y, 0))), c) < 1e-6
            rep['holes'][f'{name} p{d:.1f}'] = r
    rep['bosses'] = len(rep['holes'])
    rep['gap_between_bosses'] = dict(x=round(CM3_PITCH_X - CM3_BOSS_D, 2), y=round(CM3_PITCH_Y - CM3_BOSS_D, 2))
    rep['fits_bed'] = max(bb.size.X, bb.size.Y) <= 252
    return rep


def export(shapes):
    OUT.mkdir(parents=True, exist_ok=True)
    rgb = PAL.colour('deck') or (0.92, 0.92, 0.92)
    write_part(shapes[NAME], rgb, OUT / f'{NAME}.step', NAME)


def render(shapes):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection

    c = shapes[NAME]
    fig, axs = plt.subplots(len(ROWS), 1, figsize=(13, 4.2 * len(ROWS)))
    for ax, (name, (clear, y)) in zip(axs, ROWS.items()):
        x = c.moved(b.Location((0, -y, 0))).rotate(b.Axis.X, -90) & b.Box(400, 400, 0.4)   # the plane through the row's axes, seen from -y
        v, t = x.tessellate(0.02, 0.2)
        Vv = np.array([[q.X, q.Y] for q in v])
        ax.add_collection(PolyCollection([Vv[tri] for tri in np.array(t)], facecolors=(0.45, 0.45, 0.48), edgecolors='none'))
        for xx, d in zip(XS, CM3_D):
            if has_boss(d, clear):
                ax.text(xx, CM3_H + 1.5, f'Ø{d:.1f}', ha='center', fontsize=8)
        ax.set_xlim(X0 - 2, X1 + 2)
        ax.set_ylim(-2, CM3_H + 4)
        ax.set_aspect('equal')
        ax.grid(True, lw=.3)
        what = 'pilot the full 30 mm' if clear is None else f'Ø{clear} clearance, 45° cone, pilot the last {CM3_THREAD:.0f} mm'
        ax.set_title(f'row {name}: {what} (section through the axes; bed at z = 0, screws from the top)', fontsize=9)
    fig.tight_layout()
    VAL.mkdir(parents=True, exist_ok=True)
    fig.savefig(VAL / f'{NAME}_section.png', dpi=100)
    plt.close(fig)
    # top view: rows, columns, labels
    fig, ax = plt.subplots(figsize=(10, 6.5))
    x = c & b.Box(400, 400, 0.2).moved(b.Location((0, 0, CM3_BASE - 0.15)))
    v, t = x.tessellate(0.02, 0.2)
    Vv = np.array([[q.X, q.Y] for q in v])
    ax.add_collection(PolyCollection([Vv[tri] for tri in np.array(t)], facecolors=(0.45, 0.45, 0.48), edgecolors='none'))
    ax.set_xlim(X0 - 2, X1 + 2)
    ax.set_ylim(Y_FRONT - 2, Y_BACK + 2)
    ax.set_aspect('equal')
    ax.set_title('top, 0.15 under the plate\'s face: engraved row names and pilot Ø; white: the holes', fontsize=9)
    fig.tight_layout()
    fig.savefig(VAL / f'{NAME}_top.png', dpi=100)
    plt.close(fig)


def main(stage):
    shapes = build()
    c = shapes[NAME]
    print(NAME, len(c.solids()), c.is_valid, round(c.volume / 1000, 2), [round(v, 2) for v in c.bounding_box().size], flush=True)
    if stage in ('check', 'all'):
        VAL.mkdir(parents=True, exist_ok=True)
        rep = check(shapes)
        (VAL / 'checks.json').write_text(json.dumps(rep, indent=1), encoding='utf-8')
        print(json.dumps({k: v for k, v in rep.items() if k != 'holes'}, indent=1), flush=True)
        bad = [k for k, h in rep['holes'].items() if not h['open_top_and_bed'] or abs(h['d_at_z5'] - h['pilot_d']) > 0.01]
        print('holes off their drawn size or not through:', bad or 'none', flush=True)
    if stage in ('export', 'all'):
        export(shapes)
        print('exported', OUT, flush=True)
    if stage in ('render', 'all'):
        render(shapes)
        print('rendered', VAL, flush=True)


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'all')
