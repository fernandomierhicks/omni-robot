"""cad/v18: a TEMPORARY Raspberry Pi 4 carrier where the main computer sits (Fernando, Dec 8: "create a temporary RPI4 mount/carrier that
would go where the main computer sits right now").

The robot runs on a Pi 4 today (rpi.md); the GMKtec M5 Ultra (upper.BLOCK['computer'], floor 2 at (-70, 0), under the bin deck) is the
baseline. This is a separate module, not part of upper's build: the baseline robot keeps the computer, and nothing here changes another part.

    bracket_rpi4   a 3 mm frame on floor 2: two rails under the Pi's hole rows and two end bars, with a window between the rails (floor 2's
                   ties stay usable under the board). Four Ø6 standoffs, 6 mm, M2.5 pilots Ø2.2 through standoff and frame; the Pi on them
                   with 4 x M2.5 x 8 pan heads (6.6 mm of thread). The frame screws into four floor-2 grid pilots with M3 x 12 pan heads
                   (9 mm of thread in the 10 mm floor), the same as the computer's clips. Those clips can stay on: the frame sits inside
                   them. Engraved: an arrow to the USB end and "RPi4".
    The Pi        centred on the computer's centre, its USB / Ethernet end toward +x (the arm, like the computer's front panel), its USB-C
                   power and micro-HDMI edge toward -y. The model is an ENVELOPE drawn from the Raspberry Pi 4B mechanical drawing (the
                   board, holes and connector blocks to about 1 mm): ASSUMED, VERIFY on the board. No heatsink or fan case is drawn: the bin
                   deck is 33 mm over the board's top.
    Order:        frame onto floor 2 (4 screws), then the Pi onto its standoffs, then the plugs (the front pair of floor screws sit under
                   the USB plugs' path).

Run: python rpi4_carrier.py [build | check | export | all]   (check reads upper's exported STEPs: run upper.py export first)
Writes: step_export/rpi4/parts/bracket_rpi4.step (print), step_export/rpi4/rpi4_on_floor2.step (the carrier, Pi, plugs, magenta screws
and floor 2 for context), validation/rpi4/checks.json
"""
import json
import sys
from pathlib import Path

import numpy as np
import build123d as b
from shapely import union_all
from shapely.geometry import Point, Polygon, box as sbox

sys.path.insert(0, str(Path(__file__).parent))
import upper as U                                                     # noqa: E402
import hardware as H                                                  # noqa: E402
import pod as P                                                       # noqa: E402
import wheel_motor as W                                               # noqa: E402
import print_beds as PB                                               # noqa: E402
from palette import colour                                            # noqa: E402
from dims import M3_CLR                                               # noqa: E402
from step_colour import write_part, write_step                       # noqa: E402

OUT = W.ROOT / 'step_export' / 'rpi4'
VAL = W.ROOT / 'validation' / 'rpi4'

# ---- the Pi 4 B (board frame: origin at the corner by the USB-C, x along the 85 mm edge to the USB / Ethernet end, y along 56 toward the
# GPIO header, z from the board's underside). Raspberry Pi 4B mechanical drawing, read to about 1 mm: ASSUMED, VERIFY
PI = dict(size=(85.0, 56.0), pcb=1.4, corner_r=3.0, holes=((3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)), hole_d=2.7, pad_d=6.0)
PI_PARTS = {                                                          # name: (x0, x1, y0, y1, z0, z1) in the board frame
    'usb2': (70.0, 87.1, 2.3, 15.7, 1.4, 17.4),                       # USB 2.0 stack (centre y 9)
    'usb3': (70.0, 87.1, 20.3, 33.7, 1.4, 17.4),                      # USB 3.0 stack (centre y 27)
    'eth': (66.0, 87.4, 37.8, 53.7, 1.4, 15.0),                       # RJ45 (centre y 45.75)
    'usbc': (6.7, 15.7, -1.2, 6.3, 1.4, 4.7),                         # USB-C power (centre x 11.2)
    'hdmi0': (22.5, 29.5, -1.5, 6.0, 1.4, 5.0),                       # micro-HDMI 0 (centre x 26)
    'hdmi1': (36.0, 43.0, -1.5, 6.0, 1.4, 5.0),                       # micro-HDMI 1 (centre x 39.5)
    'audio': (50.5, 57.5, -2.0, 12.0, 1.4, 7.4),                      # 3.5 mm jack (centre x 54)
    'gpio': (7.1, 57.9, 49.4, 54.6, 1.4, 9.9),                        # 2 x 20 header
    'soc': (22.0, 37.0, 25.0, 40.0, 1.4, 3.8),                        # the SoC's lid
    'sd': (-2.5, 12.0, 22.0, 36.0, -1.5, 0.0),                        # microSD under the board (card in)
    'pins_gpio': (7.1, 57.9, 49.4, 54.6, -2.0, 0.0),                  # through-hole pins under the board
    'pins_io': (68.0, 85.0, 2.0, 54.0, -2.0, 0.0),                    # the USB / Ethernet stacks' pins under the board
}
PI_AT = (U.BLOCK['computer']['xy'][0], U.BLOCK['computer']['xy'][1])  # the board's centre = the computer's (-70, 0)

# ---- the carrier
C = dict(t=3.0, standoff_h=6.0, standoff_d=6.0, pilot_d=2.2, rail_w=12.0, bar_w=12.0, bar_gap=1.5, tab_r=6.0, round_r=3.0,
         pi_screw_l=8.0, floor_screw_l=12.0,
         floor_wants=((-120.0, -20.0), (-120.0, 20.0), (-20.0, -20.0), (-20.0, 20.0)))   # each takes the nearest grid pilot in its end bar
# M2.5 pilot Ø2.2: a thread-forming M2.5 in PLA, as the M3's Ø2.9 (no M2.5 rule yet: VERIFY on a print). pad_d: the Pi's Ø6 keep-out pad
# round each hole, so the standoff bears only on the pad

Z0 = U.Z_TOP                                                          # floor 2's top (186.5)
Z_BOARD = Z0 + C['t'] + C['standoff_h']                               # the Pi's underside


def board_xy(u, v):
    """board frame (u, v) -> robot (x, y)"""
    return PI_AT[0] - PI['size'][0] / 2 + u, PI_AT[1] - PI['size'][1] / 2 + v


def pi_model():
    """{name: solid} of the Pi's envelope in the robot frame"""
    L, Wd = PI['size']
    x0, y0 = board_xy(0, 0)
    pcb = U.prism(sbox(x0, y0, x0 + L, y0 + Wd).buffer(-PI['corner_r'], join_style=2).buffer(PI['corner_r'], 16), Z_BOARD, Z_BOARD + PI['pcb'])
    for u, v in PI['holes']:
        pcb = pcb - W.cyl(PI['hole_d'] / 2, PI['pcb'] + 0.2, (*board_xy(u, v), Z_BOARD + PI['pcb'] / 2))
    out = {'rpi4_pcb': pcb}
    for k, (a0, a1, c0, c1, z0, z1) in PI_PARTS.items():
        (xa, ya), (xb, yb) = board_xy(a0, c0), board_xy(a1, c1)
        out[f'rpi4_{k}'] = P.box(xa, xb, ya, yb, Z_BOARD + z0, Z_BOARD + z1)
    return out


def pi_plugs():
    """envelopes of the plugs and their leads' first 30 mm, as keep-outs: the USB-C power plug (lead straight out -y), and the zone in
    front of the USB / Ethernet end (any of its four USB and the Ethernet, leads straight out +x before they turn)"""
    (xa, ya), (xb, yb) = board_xy(4.2, -1.2), board_xy(18.2, -1.2)
    usbc = P.box(xa, xb, yb - 36.0, yb, Z_BOARD + 0.6, Z_BOARD + 7.0)    # from the socket's mouth: overmould 14 x 6.4 x 22 + 14 of lead (ASSUMED)
    (xa, ya), (xb, yb) = board_xy(87.4, 1.0), board_xy(87.4 + 30.0, 55.0)
    io = P.box(xa, xb, ya, yb, Z_BOARD + 1.4, Z_BOARD + 19.0)
    return {'plug_rpi4_usbc': usbc, 'zone_rpi4_io': io}


def load_grid():
    g = json.loads((U.VAL / 'floor_grid.json').read_text(encoding='utf-8'))
    return [tuple(p[:2]) for p in g['grid']]


def frame_plan(screws):
    L, Wd = PI['size']
    hx = [board_xy(u, v) for u, v in PI['holes']]
    xs = sorted({round(x, 3) for x, _ in hx})
    ys = sorted({round(y, 3) for _, y in hx})
    xb0, xb1 = board_xy(0, 0)[0] - C['bar_gap'] - C['bar_w'], board_xy(L, 0)[0] + C['bar_gap']   # the end bars, outside the board's ends
    ylo, yhi = ys[0] - C['rail_w'] / 2, ys[1] + C['rail_w'] / 2
    parts = [sbox(xb0, ylo, xb1 + C['bar_w'], ys[0] + C['rail_w'] / 2), sbox(xb0, ys[1] - C['rail_w'] / 2, xb1 + C['bar_w'], yhi),   # rails
             sbox(xb0, ylo, xb0 + C['bar_w'], yhi), sbox(xb1, ylo, xb1 + C['bar_w'], yhi)]                                         # end bars
    parts += [Point(p).buffer(C['tab_r'], 32) for p in screws] + [Point(p).buffer(C['standoff_d'] / 2 + 2.0, 32) for p in hx]
    g = union_all(parts)
    g = g.buffer(C['round_r'], 16).buffer(-C['round_r'], 16)          # fillets in the inside corners
    g = g.buffer(-C['round_r'], 16).buffer(C['round_r'], 16)          # rounds on the outside corners
    bars = (sbox(xb0, ylo - 8.0, xb0 + C['bar_w'], yhi + 8.0), sbox(xb1, ylo - 8.0, xb1 + C['bar_w'], yhi + 8.0))
    return g, bars


def pick_screws(grid):
    """the floor grid pilot nearest each wanted place, at least 3.5 mm inside its end bar (the head on the bar)"""
    _, bars = frame_plan([])
    picks = []
    for want in C['floor_wants']:
        bar = bars[0] if want[0] < PI_AT[0] else bars[1]
        q = U.grid_pick([p for p in grid if p not in picks], want, bar.buffer(-3.5), reach=12.0)
        picks.append(q)
    return picks


def build():
    grid = load_grid()
    screws = pick_screws(grid)
    plan, _ = frame_plan(screws)
    t = C['t']
    fr = U.prism(plan, Z0, Z0 + t)
    hw = []
    for u, v in PI['holes']:
        x, y = board_xy(u, v)
        fr = fr + W.cyl(C['standoff_d'] / 2, C['standoff_h'] + 0.01, (x, y, Z0 + t + C['standoff_h'] / 2 - 0.01))   # its top 0.02 under the board
        fr = fr - W.cyl(C['pilot_d'] / 2, t + C['standoff_h'] + 0.4, (x, y, Z0 + (t + C['standoff_h']) / 2))
        hw.append(H.pan((x, y, Z_BOARD + PI['pcb']), (0, 0, -1), C['pi_screw_l'], 'bolt_rpi4_board', size=2.5))
    for x, y in screws:
        fr = fr - W.cyl(M3_CLR / 2, t + 0.4, (x, y, Z0 + t / 2))
        hw.append(H.pan((x, y, Z0 + t), (0, 0, -1), C['floor_screw_l'], 'bolt_rpi4_floor'))
    # marks: an arrow to the USB end on the front bar's middle, "RPi4" on the rear bar (0.6 deep)
    xf = board_xy(PI['size'][0], 0)[0] + C['bar_gap'] + C['bar_w'] / 2
    arrow = Polygon([(xf - 3.0, -4.0), (xf + 3.5, 0.0), (xf - 3.0, 4.0)])
    fr = fr - U.prism(arrow, Z0 + t - 0.6, Z0 + t + 0.1)
    xr = board_xy(0, 0)[0] - C['bar_gap'] - C['bar_w'] / 2
    txt = b.Text('RPi4', 5.0, align=(b.Align.CENTER, b.Align.CENTER)).rotate(b.Axis.Z, 90)
    txt = b.extrude(txt, 0.7).moved(b.Location((xr, 0.0, Z0 + t - 0.6)))
    fr = fr - txt
    printed = {'bracket_rpi4': fr}
    bought = dict(pi_model(), **pi_plugs())
    info = dict(floor_screws=[list(map(float, p)) for p in screws], plan_mm=[round(v, 1) for v in plan.bounds], board_underside_z=Z_BOARD,
                board_top_z=Z_BOARD + PI['pcb'], tallest_z=Z_BOARD + max(v[5] for v in PI_PARTS.values()), bin_deck_underside_z=U.LID_Z[0])
    return printed, bought, hw, info


def neighbours(region):
    """upper's exported printed parts whose box meets `region` (a build123d box)"""
    out = {}
    for f in sorted((U.OUT / 'parts').glob('*.step')):
        s = b.import_step(str(f))
        bb = s.bounding_box()
        rb = region.bounding_box()
        if bb.max.X < rb.min.X or bb.min.X > rb.max.X or bb.max.Y < rb.min.Y or bb.min.Y > rb.max.Y or bb.max.Z < rb.min.Z or bb.min.Z > rb.max.Z:
            continue
        out[f.stem] = s
    return out


def common(a, c):
    """the volume two solids share (0 when they do not meet: build123d's & gives None then)"""
    r = a & c
    return 0.0 if r is None else r.volume


def check(printed, bought, hw, info):
    fr = printed['bracket_rpi4']
    items = dict(printed, **bought)
    for n, r in enumerate(hw):
        items[f"{r['name']}_{n}"] = H.solid(r)
    allb = [s.bounding_box() for s in items.values()]
    lo = np.min([[q.min.X, q.min.Y, q.min.Z] for q in allb], 0) - 2.0
    hi = np.max([[q.max.X, q.max.Y, q.max.Z] for q in allb], 0) + 2.0
    region = P.box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2])
    nb = neighbours(region)
    clashes = []
    for k, s in items.items():
        for kn, sn in nb.items():
            if k.startswith('bolt_rpi4_floor') and kn.startswith('floor2_'):
                continue                                              # the floor screws thread into floor 2 by design
            v = common(s, sn)
            if v > 0.01:
                clashes.append([k, kn, round(v, 2)])
    inner = []
    keys = list(items)
    for i, a in enumerate(keys):                                      # among the carrier, the Pi and its plugs (bolts in their own holes skipped)
        for bk in keys[i + 1:]:
            if a.startswith('bolt_') or bk.startswith('bolt_') or a.startswith('zone_') or bk.startswith('zone_'):
                continue
            if a.startswith('rpi4_') and bk.startswith('rpi4_'):
                continue                                              # the board's own blocks touch it
            v = common(items[a], items[bk])
            if v > 0.01:
                inner.append([a, bk, round(v, 2)])
    up = PB.bed('bracket_rpi4')[0]
    rep = dict(info, part=dict(solids=len(fr.solids()), valid=bool(fr.is_valid), volume_cm3=round(fr.volume / 1000, 1), print_up=up,
                               bed=PB.bed_fit(fr, up)),
               neighbours_checked=sorted(nb), clashes=clashes, clashes_within=inner,
               thread_mm=dict(floor=C['floor_screw_l'] - C['t'], board=C['pi_screw_l'] - PI['pcb']),
               gap_to_bin_deck_mm=round(U.LID_Z[0] - info['tallest_z'], 1),
               note='Pi 4 envelope ASSUMED from the RPi 4B mechanical drawing (VERIFY); harness leads not checked (routed to the M5 Ultra)')
    return rep


def export(printed, bought, hw):
    (OUT / 'parts').mkdir(parents=True, exist_ok=True)
    write_part(printed['bracket_rpi4'], colour('bracket_rpi4'), OUT / 'parts' / 'bracket_rpi4.step', 'bracket_rpi4')
    pcb_green, metal, dark = (0.1, 0.45, 0.2), (0.75, 0.75, 0.78), (0.15, 0.15, 0.15)
    parts = {'bracket_rpi4': (printed['bracket_rpi4'], colour('bracket_rpi4'))}
    for k, s in bought.items():
        if k.startswith('zone_'):
            continue
        parts[k] = (s, pcb_green if k == 'rpi4_pcb' else (dark if k in ('rpi4_gpio', 'rpi4_audio', 'rpi4_soc', 'plug_rpi4_usbc') else metal))
    for n, r in enumerate(hw):
        parts[f"{r['name']}_{n}"] = (H.solid(r), H.MAGENTA)
    for f in sorted((U.OUT / 'parts').glob('floor2_*.step')):         # floor 2 for context
        parts[f.stem] = (b.import_step(str(f)), colour(f.stem))
    write_step(parts, OUT / 'rpi4_on_floor2.step', 'rpi4_on_floor2')


def main(stage):
    printed, bought, hw, info = build()
    fr = printed['bracket_rpi4']
    print('bracket_rpi4', len(fr.solids()), fr.is_valid, round(fr.volume / 1000, 1), json.dumps(info), flush=True)
    if stage in ('export', 'all'):
        export(printed, bought, hw)
        print('wrote', OUT / 'rpi4_on_floor2.step', flush=True)
    if stage in ('check', 'all'):
        rep = check(printed, bought, hw, info)
        VAL.mkdir(parents=True, exist_ok=True)
        (VAL / 'checks.json').write_text(json.dumps(rep, indent=1), encoding='utf-8')
        print(json.dumps(rep, indent=1), flush=True)


if __name__ == '__main__':
    main(sys.argv[1] if sys.argv[1:] else 'build')
