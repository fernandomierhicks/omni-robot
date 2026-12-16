"""cad/v18: the battery's tray on top of floor 2 (Dec 15, Fernando: "create a mount that goes on the upper deck to mount the battery to.
The current position is too hard to get to ... a single strap or some other easy way to get the battery in and out").

    bracket_battery_tray   one print: a 5 mm floor, low long walls (lift the pack out by its sides), end walls, a lead notch at the -x end,
                           a channel under the floor for ONE 20 mm hook-and-loop strap (it stays on the tray when the pack is out), and
                           four 3 mm tabs on floor 2's grid pilots (M3 x 10, 7 mm of thread). Relief holes over floor 2's own screw heads.
    In / out:              open the strap, unplug the XT90, lift the pack straight up. Nothing is above it.

A separate module: upper.py, floor 2 and the frozen lower deck are not changed (it uses floor 2's existing holes). The deck's two stops
and straps (chassis_mid.BATTERY_TOP) are simply not fitted any more.

Run: python battery_tray.py          (builds, checks against the whole upper floor, exports, renders)
Writes: step_export/battery_tray/bracket_battery_tray.step (print, floor face on the bed), battery_tray_on_floor2.step (for review),
validation/battery_tray/checks.json and two views
"""
import json
import sys
import tempfile
from pathlib import Path

import build123d as b
from shapely import union_all
from shapely.geometry import LineString, Point, box as sbox

sys.path.insert(0, str(Path(__file__).parent))
import upper as U                                                     # noqa: E402
import hardware as H                                                  # noqa: E402
import pod as P                                                       # noqa: E402
import pod_lean as L                                                  # noqa: E402
import wheel_motor as W                                               # noqa: E402
import print_beds as PB                                               # noqa: E402
from palette import colour                                            # noqa: E402
from dims import M3_CLR                                               # noqa: E402
from step_colour import write_part, write_step                       # noqa: E402

OUT = W.ROOT / 'step_export' / 'battery_tray'
VAL = W.ROOT / 'validation' / 'battery_tray'
NAME = 'bracket_battery_tray'

PACK = (136.0, 46.0, 43.0)                                            # HRB 6S 3300 (chassis_mid.BATTERY_TOP['size']); 558 g
AT = (26.0, 165.0)                                                    # the pack's centre: left side (+y), outboard of the USB hub, open
                                                                      # above; -x end beside the left harness slot (its lead goes down it)
T = dict(clr=0.75, wall=3.0, floor=5.0, side_h=14.0, end_h=22.0, notch_w=28.0, chamfer=1.5,
         strap_w=20.0, chan_w=22.0, chan_h=2.5, tab_t=3.0, tab_r=6.0, screw_l=10.0, relief_d=8.0,
         screws=((-30.0, 200.0), (60.0, 200.0), (50.0, 130.0), (80.0, 130.0)))   # floor 2 grid pilots (checked below)

Z0 = U.Z_TOP                                                          # floor 2's top (186.5)
ZP = Z0 + T['floor']                                                  # the pack's underside

cx, cy = AT
IN = (cx - PACK[0] / 2 - T['clr'], cy - PACK[1] / 2 - T['clr'], cx + PACK[0] / 2 + T['clr'], cy + PACK[1] / 2 + T['clr'])
OUTER = (IN[0] - T['wall'], IN[1] - T['wall'], IN[2] + T['wall'], IN[3] + T['wall'])


def tray(floor_screws):
    x0, y0, x1, y1 = OUTER
    body = U.prism(sbox(x0, y0, x1, y1).buffer(-3.0, join_style=2).buffer(3.0, 16), Z0, ZP)
    wall = sbox(*OUTER).buffer(-3.0, join_style=2).buffer(3.0, 16).difference(sbox(*IN))
    sc = sbox(cx - T['chan_w'] / 2, y0 - 1, cx + T['chan_w'] / 2, y1 + 1)   # the strap's gap in the long walls
    sides = wall.difference(sbox(x0 - 1, IN[1], x1 + 1, IN[3])).difference(sc)
    for g in getattr(sides, 'geoms', [sides]):
        body = body + U.prism(g, ZP - 0.01, ZP + T['side_h'])
    notch = sbox(x0 - 1, cy - T['notch_w'] / 2, IN[0] + 0.1, cy + T['notch_w'] / 2)   # -x end: the pigtail and balance lead
    ends = wall.intersection(sbox(x0 - 1, IN[1] - 0.01, x1 + 1, IN[3] + 0.01)).difference(notch)
    for g in getattr(ends, 'geoms', [ends]):
        body = body + U.prism(g, ZP - 0.01, ZP + T['end_h'])
    # lead-in: a 45 deg chamfer along the inner top edge of every wall
    c = T['chamfer']
    for y, s in ((IN[1], -1), (IN[3], 1)):
        body = body - b.extrude(b.make_face(b.Polyline((x0 - 1, y, ZP + T['side_h'] - c), (x0 - 1, y + s * c, ZP + T['side_h'] + 0.01),
                                                       (x0 - 1, y - s * 0.01, ZP + T['side_h'] + 0.01), close=True)),
                                amount=x1 - x0 + 2, dir=(1, 0, 0))
    for x, s in ((IN[0], -1), (IN[2], 1)):
        body = body - b.extrude(b.make_face(b.Polyline((x, y0 - 1, ZP + T['end_h'] - c), (x + s * c, y0 - 1, ZP + T['end_h'] + 0.01),
                                                       (x - s * 0.01, y0 - 1, ZP + T['end_h'] + 0.01), close=True)),
                                amount=y1 - y0 + 2, dir=(0, 1, 0))
    # tabs out to the grid pilots
    core = sbox(*OUTER)
    tabs = []
    for p in T['screws']:
        near = core.exterior.interpolate(core.exterior.project(Point(p)))
        into = (near.x, near.y + (2.0 if p[1] < cy else -2.0))        # 2 mm into the wall
        tabs.append(LineString([p, into]).buffer(T['tab_r'], 32))
    for g in tabs:
        body = body + (U.prism(g, Z0, Z0 + T['tab_t']) - U.prism(sbox(*IN), Z0 - 1, Z0 + T['tab_t'] + 1))
    # the strap's channel under the floor, open at both long sides
    body = body - P.box(cx - T['chan_w'] / 2, cx + T['chan_w'] / 2, y0 - 1, y1 + 1, Z0 - 0.1, Z0 + T['chan_h'])
    hw = []
    for x, y in T['screws']:
        body = body - W.cyl(M3_CLR / 2, T['tab_t'] + 0.4, (x, y, Z0 + T['tab_t'] / 2))
        body = body - W.cyl(3.6, 20.0, (x, y, Z0 + T['tab_t'] + 10.0))   # the head and driver, clear of the wall
        hw.append(H.pan((x, y, Z0 + T['tab_t']), (0, 0, -1), T['screw_l'], 'bolt_battery_tray'))
    reg = union_all([core] + tabs)
    relieved = []
    for x, y in floor_screws:                                         # floor 2's own pan heads stand 2.5 mm proud
        if reg.distance(Point(x, y)) < T['relief_d'] / 2:
            body = body - W.cyl(T['relief_d'] / 2, T['floor'] + 0.4, (x, y, Z0 + T['floor'] / 2))
            relieved.append([round(float(x), 1), round(float(y), 1)])
    # mark: an arrow to the lead end, in the floor's top
    body = body - U.prism(b_arrow(), ZP - 0.6, ZP + 0.1)
    return body, hw, relieved


def b_arrow():
    from shapely.geometry import Polygon
    x = cx - 40.0
    return Polygon([(x - 8.0, cy), (x, cy - 6.0), (x, cy - 2.0), (x + 12.0, cy - 2.0), (x + 12.0, cy + 2.0), (x, cy + 2.0), (x, cy + 6.0)])


def bought():
    """the pack, its strap, the mated XT90 pair lying on floor 2 past the -x end and the pigtail to it (envelopes; lead lay VERIFY)"""
    l, w, h = PACK
    pack = P.box(cx - l / 2, cx + l / 2, cy - w / 2, cy + w / 2, ZP, ZP + h)
    sw, t = T['strap_w'], 1.5
    loop = (P.box(cx - sw / 2, cx + sw / 2, OUTER[1] - t, OUTER[3] + t, Z0 + 0.1, ZP + h + t)
            - P.box(cx - sw / 2 - 1, cx + sw / 2 + 1, OUTER[1], OUTER[3], Z0 + T['chan_h'] - 0.1, ZP + h))
    loop = loop - P.box(cx - sw / 2 - 1, cx + sw / 2 + 1, IN[1], IN[3], ZP, ZP + h)
    xt = P.box(-103.0, -57.0, 141.0, 162.0, Z0, Z0 + 11.0)
    a, c = b.Vector(cx - l / 2, cy, ZP + 14.0), b.Vector(-57.0, 152.0, Z0 + 6.0)
    path = b.Spline(a, c, tangents=((-1, 0, 0), (-1, 0, 0)))
    pig = b.sweep(b.Circle(4.5).moved(b.Location(b.Plane(origin=a, z_dir=(-1, 0, 0)))), path=path)
    return {'battery': pack, 'strap_battery': loop, 'plug_battery_xt90': xt, 'plug_battery_pigtail': pig}


def build():
    with tempfile.TemporaryDirectory() as td:                        # upper.build writes its floor plan: keep validation/upper as it is
        U.VAL = Path(td)
        printed, ubought, vendor, uhw, _ = U.build()
        grid = [tuple(p[:2]) for p in json.loads((U.VAL / 'floor_grid.json').read_text(encoding='utf-8'))['grid']]
    for p in T['screws']:
        if not any(abs(p[0] - q[0]) < 0.01 and abs(p[1] - q[1]) < 0.01 for q in grid):
            raise RuntimeError(f'{p} is not a floor-2 grid pilot')
    floor_heads = [tuple(r['p'][:2]) for r in uhw if abs(r['p'][2] - Z0) < 3.0 and r['d'][2] < -0.9]
    part, hw, relieved = tray(floor_heads)
    others = dict(printed, **ubought, **U.load_vendor(vendor, U.BOXED_IN_CHECK))
    for n, r in enumerate(uhw):
        others[f"{r['name']}_{n}"] = H.solid(r)
    return part, hw, relieved, others


def common(a, c):
    return W.overlap(a, c) if W.near(a, c, 0.0) else 0.0


def check(part, hw, relieved, others, items):
    mine = {NAME: part, **items, **{f'{r["name"]}_{n}': H.solid(r) for n, r in enumerate(hw)}}
    clashes = []
    for k, s in mine.items():
        for kn, sn in others.items():
            if k.startswith('bolt_battery_tray') and kn.startswith('floor2_'):
                continue                                              # they thread into floor 2
            v = common(s, sn)
            if v > 0.05:
                clashes.append([k, kn, round(v, 2)])
    inner = [[a, c, round(common(mine[a], mine[c]), 2)] for a, c in
             ((NAME, 'battery'), (NAME, 'strap_battery'), (NAME, 'plug_battery_xt90'), (NAME, 'plug_battery_pigtail'),
              ('battery', 'strap_battery')) if common(mine[a], mine[c]) > 0.5]
    lift = P.box(cx - PACK[0] / 2, cx + PACK[0] / 2, cy - PACK[1] / 2, cy + PACK[1] / 2, ZP + 0.1, 450.0)
    above = {k: round(v, 1) for k, v in ((k, common(lift, s)) for k, s in others.items()) if v > 0.05}
    eng = U.engagement(hw, {k: s for k, s in others.items() if k.startswith('floor2_')})
    bb = part.bounding_box()
    r_max = max((v.X ** 2 + v.Y ** 2) ** 0.5 for s in (part, items['strap_battery']) for v in s.vertices())
    return dict(part=dict(solids=len(part.solids()), valid=bool(part.is_valid), volume_cm3=round(part.volume / 1000, 1),
                          size_mm=[round(v, 1) for v in tuple(bb.size)], bed=PB.bed_fit(part, '+z')),
                pack_at=dict(x=[cx - PACK[0] / 2, cx + PACK[0] / 2], y=[cy - PACK[1] / 2, cy + PACK[1] / 2], z=[ZP, ZP + PACK[2]]),
                screws=[list(p) for p in T['screws']], thread_mm=eng, floor_screw_heads_relieved=relieved,
                outermost_radius_mm=round(r_max, 1), floor_radius_mm=U.R_FLOOR,
                clashes_with_upper_floor=clashes, clashes_within=inner, in_the_way_of_lifting_the_pack=above,
                not_checked='arm planned moves, lidar shadow of the lead down the left slot, harness routes')


def main():
    part, hw, relieved, others = build()
    items = bought()
    rep = check(part, hw, relieved, others, items)
    VAL.mkdir(parents=True, exist_ok=True)
    (VAL / 'checks.json').write_text(json.dumps(rep, indent=1), encoding='utf-8')
    print(json.dumps(rep, indent=1), flush=True)
    OUT.mkdir(parents=True, exist_ok=True)
    write_part(part, colour(NAME), OUT / f'{NAME}.step', NAME)
    screws = {f'{r["name"]}_{n}': H.solid(r) for n, r in enumerate(hw)}
    look = {NAME: colour(NAME), 'battery': (0.15, 0.25, 0.6), 'strap_battery': (0.1, 0.1, 0.1),
            'plug_battery_xt90': (0.9, 0.75, 0.1), 'plug_battery_pigtail': (0.7, 0.1, 0.1)}
    model = dict({NAME: part}, **items)
    asm = {k: (s, look[k]) for k, s in model.items()}
    asm.update({k: (s, H.MAGENTA) for k, s in screws.items()})
    asm.update({k: (s, colour(k) or (0.8, 0.8, 0.8)) for k, s in others.items() if k.startswith(('floor2_', 'usb_hub', 'deck_bin', 'post_deck'))})
    write_step(asm, OUT / 'battery_tray_on_floor2.step', 'battery_tray_on_floor2')
    cf = lambda k: H.MAGENTA if k.startswith('bolt_') else look.get(k, colour(k) or (0.8, 0.8, 0.8))     # noqa: E731
    close = dict(model, **screws, **{k: s for k, s in others.items() if k.startswith(('floor2_', 'usb_hub'))})
    L.iso(dict({NAME: part}, **screws), VAL / 'tray.png', 120, 40, 'the tray and its four screws', cf, tol=0.3)
    L.iso(close, VAL / 'tray_on_floor2.png', 120, 35, 'the pack in its tray on floor 2 (left side)', cf, tol=0.6)


if __name__ == '__main__':
    main()
