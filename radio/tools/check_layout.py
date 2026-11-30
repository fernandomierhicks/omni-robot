#!/usr/bin/env python3
"""Geometry audit for OMNIHUD: text that overflows its box, spills out of its
panel, collides with other text, or lands off-screen.

Copied from the Air75 TX15 package (pointed at OMNIHUD, robot scenarios).
check_lua.py asks "does every path run"; this asks "will it look right".
Builds the widget against the mock EdgeTX API, resolves every object to
absolute pixels, estimates each text run's width from its font (biased ~10 %
wide, so "fits" here means fits with margin), then asserts. Conditional
overlays (a box with a `visible` function: NO TELEMETRY) are audited inside
but not against what they cover; labels that swap on one line by `visible`
functions are audited each alone.

Usage:
    python check_layout.py            # audit the standard zone sizes
    python check_layout.py --dump     # also print every resolved text box
"""
import argparse
import sys
from pathlib import Path

try:
    from lupa import LuaRuntime
except ImportError:
    sys.exit("check_layout.py needs lupa:  pip install -r radio/requirements.txt")

ROOT = Path(__file__).resolve().parents[1]
SD = ROOT / "sdcard"
STUB = Path(__file__).resolve().parent / "edgetx_stub.lua"
WIDGET = SD / "WIDGETS" / "OMNIHUD" / "main.lua"

XXLSIZE, DBLSIZE, MIDSIZE, SMLSIZE, BOLD = 1, 2, 3, 4, 5
FONT = {
    XXLSIZE: (48, 27),
    DBLSIZE: (32, 18),
    MIDSIZE: (24, 13),
    SMLSIZE: (13, 7),
    BOLD:    (17, 11),
    None:    (17, 10),
}
LEFT, RIGHT, CENTER = 0, 16, 32

ZONES = [
    ("full screen 480x320", 0, 0, 480, 320, True),
    ("half screen 480x150", 0, 34, 480, 150, False),
    ("quarter 236x150", 0, 34, 236, 150, False),
    ("tile 120x70", 0, 34, 120, 70, False),
]

LINK = {"1RSS": -48.0, "RQly": 100.0, "RSNR": 11.0, "TPWR": 100.0, "RFMD": 250.0}
SCENARIOS = {
    "healthy": dict(LINK, **{"RxBt": 24.3, "Bat%": 82.0, "Curr": 3.4, "Capa": 410.0, "Yaw": 92.0,
                             "FM": "AUTO", "ch1": 300, "ch2": 512, "ch4": -200, "ch5": 1024, "ch6": -1024,
                             "tx-voltage": 7.9}),
    # every field at its widest
    "widest values": dict(LINK, **{"1RSS": -128.0, "RSNR": -20.0, "TPWR": 1000.0, "RFMD": 1000.0,
                                   "RxBt": 25.2, "Bat%": 100.0, "Curr": 128.5, "Capa": 9999.0, "Yaw": 359.0,
                                   "FM": "MANUAL LOWBATT MOTORS IMU", "ch1": 1024, "ch2": 1024, "ch4": 1024,
                                   "ch5": 1024, "ch6": 1024, "tx-voltage": 8.4}),
    "unknown long state": dict(LINK, **{"RxBt": 22.0, "FM": "CALIBRATING", "ch5": -1024}),
    "no telemetry": {"ch5": -1024, "ch6": -1024},
    "receiver only": dict(LINK, ch5=-1024),
    "pack missing": dict(LINK, **{"RxBt": 0.4, "Curr": 0.0, "Capa": 0.0, "FM": "SAFE", "ch5": -1024}),
}


def lua_setup():
    lua = LuaRuntime(unpack_returned_tuples=True)
    chunk = lua.eval("load([==[%s]==], 'edgetx_stub.lua')" % STUB.read_text(encoding="utf-8"))
    if chunk is None:
        sys.exit("edgetx_stub.lua failed to parse")
    S = chunk()
    S.root = str(SD).replace("\\", "/")
    lua.globals().S = S
    return lua, S


def text_width(s, font):
    h, cw = FONT.get(font, FONT[None])
    return len(s) * cw, h


class Node:
    def __init__(self, kind, x, y, w, h, text=None, font=None, conditional=False, path="", self_visible=None):
        self.kind = kind
        self.x, self.y, self.w, self.h = x, y, w, h
        self.text = text
        self.font = font
        self.conditional = conditional
        self.path = path
        self.self_visible = self_visible      # a label's own visible function, or None
        self.container = None
        self.tx = self.ty = self.tw = self.th = None

    def glyph_box(self, align):
        tw, th = text_width(self.text, self.font)
        if self.w:
            if align == CENTER:
                tx = self.x + max(0, (self.w - tw) // 2)
            elif align == RIGHT:
                tx = self.x + max(0, self.w - tw)
            else:
                tx = self.x
        else:
            tx = self.x
        ty = self.y
        if self.kind == "button" and self.h:
            ty = self.y + max(0, (self.h - th) // 2)
        self.tx, self.ty, self.tw, self.th = tx, ty, tw, th

    @property
    def where(self):
        return "/".join(self.path.strip("/").split("/")[-2:])


def collect(lua, S, sensors, zone, fullscreen):
    lua.execute("S.sensors = {}")
    for k, v in sensors.items():
        lua.globals().S.sensors[k] = v
    S.reset()
    S.fullScreen = fullscreen
    S.time = 0
    chunk = lua.eval("load([==[%s]==], 'OMNIHUD/main.lua')" % WIDGET.read_text(encoding="utf-8"))
    if chunk is None:
        return None, ["OMNIHUD/main.lua: failed to load"]
    widget = chunk()
    x, y, w, h = zone
    opts = lua.table(Sounds=1, BattAlarm=1)
    wgt = widget["create"](lua.table(x=x, y=y, w=w, h=h), opts)
    widget["update"](wgt, opts)
    S.time = 20
    widget["refresh"](wgt, None, None)

    prop = lua.globals().S.prop
    objs = lua.globals().S.objects
    resolved, nodes = {}, []
    for i in range(1, len(objs) + 1):
        o = objs[i]
        kind = o["kind"]
        ox, oy = prop(o, "x") or 0, prop(o, "y") or 0
        ow, oh = prop(o, "w"), prop(o, "h")
        pidx = int(o["parentIdx"] or 0)
        px, py, cond, ppath, pbox = 0, 0, False, "", None
        if pidx and resolved.get(pidx) is not None:
            px, py, cond, ppath, pbox = resolved[pidx]
        ax, ay = px + ox, py + oy
        vis = o["settings"]["visible"]
        my_cond = cond or (kind == "box" and callable(vis))
        path = "%s/%s" % (ppath, kind)
        mybox = (ax, ay, ow, oh) if (kind == "box" and ow and oh) else pbox
        resolved[int(o["idx"])] = (ax, ay, my_cond, path, mybox)
        if kind in ("label", "button"):
            txt = prop(o, "text")
            if txt is not None:
                font = prop(o, "font")
                align = CENTER if kind == "button" else (prop(o, "align") or LEFT)
                nd = Node(kind, ax, ay, ow, oh, str(txt), font, my_cond, path,
                          self_visible=vis if (kind == "label" and callable(vis)) else None)
                nd.glyph_box(align)
                nd.container = pbox
                nodes.append(nd)
    return nodes, []


def overlaps(a, b):
    return not (a[0] + a[2] <= b[0] or b[0] + b[2] <= a[0] or a[1] + a[3] <= b[1] or b[1] + b[3] <= a[1])


def audit(nodes, screen_w, screen_h, label, dump=False):
    problems = []
    texts = [n for n in nodes if n.text]
    if dump:
        for n in sorted(texts, key=lambda n: (n.ty, n.tx)):
            print("      %-9s %-30r x=%3d..%-3d y=%3d..%-3d%s"
                  % (n.kind, n.text, n.tx, n.tx + n.tw, n.ty, n.ty + n.th,
                     "  [overlay]" if n.conditional else ""))
    for n in texts:
        if n.w and n.tw > n.w:
            problems.append("%s: %r (%s) needs %dpx but its box is only %dpx" % (label, n.text, n.where, n.tw, n.w))
        if n.container:
            cx, cy, cw, ch = n.container
            if n.tx < cx or n.ty < cy or n.tx + n.tw > cx + cw or n.ty + n.th > cy + ch:
                problems.append("%s: %r (%s) spills out of its panel -- text x=%d..%d y=%d..%d, panel x=%d..%d y=%d..%d"
                                % (label, n.text, n.where, n.tx, n.tx + n.tw, n.ty, n.ty + n.th,
                                   cx, cx + cw, cy, cy + ch))
        if n.tx < 0 or n.ty < 0 or n.tx + n.tw > screen_w or n.ty + n.th > screen_h:
            problems.append("%s: %r (%s) lands off-screen at x=%d..%d y=%d..%d"
                            % (label, n.text, n.where, n.tx, n.tx + n.tw, n.ty, n.ty + n.th))
    for i in range(len(texts)):
        for j in range(i + 1, len(texts)):
            a, b = texts[i], texts[j]
            if a.conditional != b.conditional:
                continue
            # two labels that each have their own visible function share a line
            # by design (one at a time)
            if a.self_visible is not None and b.self_visible is not None:
                continue
            if overlaps((a.tx, a.ty, a.tw, a.th), (b.tx, b.ty, b.tw, b.th)):
                problems.append("%s: %r (%s) collides with %r (%s) around x=%d y=%d"
                                % (label, a.text, a.where, b.text, b.where, a.tx, a.ty))
    return problems


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dump", action="store_true", help="print every resolved text box")
    args = ap.parse_args()
    lua, S = lua_setup()
    failures = []
    for zlabel, x, y, w, h, fullscreen in ZONES:
        for slabel, sensors in SCENARIOS.items():
            tag = "%s / %s" % (zlabel, slabel)
            if args.dump:
                print("\n== %s" % tag)
            nodes, errs = collect(lua, S, sensors, (x, y, w, h), fullscreen)
            if errs:
                failures.extend(errs)
                continue
            found = audit(nodes, 480 if fullscreen else x + w, 320 if fullscreen else y + h, tag, dump=args.dump)
            print("%s  %-50s  %2d text runs" % ("FAIL" if found else "ok  ", tag, len([n for n in nodes if n.text])))
            failures.extend(found)
    if failures:
        print("\n%d layout problem(s):" % len(failures), file=sys.stderr)
        for f in failures:
            print("  - %s" % f, file=sys.stderr)
        return 1
    print("\nlayout clean: no overflow, no collisions, nothing off-screen")
    return 0


if __name__ == "__main__":
    sys.exit(main())
