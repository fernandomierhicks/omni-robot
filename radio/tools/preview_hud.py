#!/usr/bin/env python3
"""Draw OMNIHUD's full-screen layout to PNGs, off the radio.

Builds the widget against the mock EdgeTX API (as check_layout.py does) and
paints every resolved object with PIL: rectangles, arcs, lines, labels,
buttons, images. An approximation (Consolas, not EdgeTX's fonts; no LVGL
antialiasing), good for judging layout and colour before a card write.

Usage:
    python preview_hud.py [--out DIR]      # one PNG per scenario
"""
import argparse
import math
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_layout import SCENARIOS, SD, WIDGET, lua_setup  # noqa: E402

XXLSIZE, DBLSIZE, MIDSIZE, SMLSIZE, BOLD = 1, 2, 3, 4, 5
SIZES = {XXLSIZE: 40, DBLSIZE: 26, MIDSIZE: 20, SMLSIZE: 11, BOLD: 15, None: 14}
LEFT, RIGHT, CENTER = 0, 16, 32


def font(f):
    path = "C:/Windows/Fonts/consolab.ttf" if f in (BOLD, DBLSIZE, XXLSIZE) else "C:/Windows/Fonts/consola.ttf"
    try:
        return ImageFont.truetype(path, SIZES.get(f, 14))
    except OSError:
        return ImageFont.load_default()


def rgb(v):
    v = int(v or 0)
    return ((v >> 16) & 255, (v >> 8) & 255, v & 255)


def render(sensors, out):
    lua, S = lua_setup()
    lua.execute("S.sensors = {}")
    for k, v in sensors.items():
        lua.globals().S.sensors[k] = v
    S.reset()
    S.fullScreen = True
    S.time = 0
    widget = lua.eval("load([==[%s]==], 'OMNIHUD/main.lua')" % WIDGET.read_text(encoding="utf-8"))()
    opts = lua.table(Sounds=1, BattAlarm=1)
    wgt = widget["create"](lua.table(x=0, y=0, w=480, h=320), opts)
    widget["update"](wgt, opts)
    S.time = 20
    widget["refresh"](wgt, None, None)

    prop = S.prop
    img = Image.new("RGB", (480, 320), (0, 0, 0))
    d = ImageDraw.Draw(img)
    pos, hidden = {}, set()
    objs = S.objects
    for i in range(1, len(objs) + 1):
        o = objs[i]
        kind = o["kind"]
        pidx = int(o["parentIdx"] or 0)
        px, py = pos.get(pidx, (0, 0))
        x, y = px + (prop(o, "x") or 0), py + (prop(o, "y") or 0)
        pos[int(o["idx"])] = (x, y)
        vis = o["settings"]["visible"]
        if pidx in hidden or (vis is not None and not prop(o, "visible")):
            hidden.add(int(o["idx"]))
            continue
        w, h = prop(o, "w") or 0, prop(o, "h") or 0
        if o["settings"]["size"] is not None:
            w, h = o["settings"]["size"]()
        col = rgb(prop(o, "color"))
        if kind == "rectangle":
            r = prop(o, "rounded") or 0
            r = min(int(r), int(min(w, h) / 2)) if r else 0
            box = [x, y, x + max(1, w) - 1, y + max(1, h) - 1]
            if prop(o, "filled"):
                d.rounded_rectangle(box, radius=r, fill=col)
            else:
                d.rounded_rectangle(box, radius=r, outline=col, width=int(prop(o, "thickness") or 1))
        elif kind == "arc":
            rad, th = prop(o, "radius"), prop(o, "thickness")
            a0, a1 = prop(o, "startAngle"), prop(o, "endAngle")
            if a1 > a0:
                d.arc([x - rad, y - rad, x + rad, y + rad], a0, a1, fill=col, width=int(th))
        elif kind == "line":
            pts = prop(o, "pts")
            p = [(px + pts[k][1], py + pts[k][2]) for k in range(1, len(pts) + 1)]
            d.line(p, fill=col, width=int(prop(o, "thickness") or 1))
        elif kind == "image":
            f = SD / str(prop(o, "file")).lstrip("/")
            if f.exists():
                im = Image.open(f).convert("RGB").resize((int(w), int(h)))
                img.paste(im, (int(x), int(y)))
        elif kind in ("label", "button"):
            if kind == "button":
                d.rounded_rectangle([x, y, x + w - 1, y + h - 1], radius=int(o["settings"]["cornerRadius"] or 0),
                                    fill=col)
                col = rgb(prop(o, "textColor"))
            txt = str(prop(o, "text"))
            fnt = font(prop(o, "font"))
            tw = d.textlength(txt, font=fnt)
            align = CENTER if kind == "button" else (prop(o, "align") or LEFT)
            tx = x + ((w - tw) / 2 if align == CENTER and w else (w - tw) if align == RIGHT and w else 0)
            ty = y + ((h - SIZES.get(prop(o, "font"), 14)) / 2 if kind == "button" else 0)
            d.text((tx, ty), txt, font=fnt, fill=col)
    img.save(out)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "preview"))
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    for name, sensors in SCENARIOS.items():
        p = render(sensors, out / ("hud_%s.png" % name.replace(" ", "_")))
        print("wrote %s" % p)
    return 0


if __name__ == "__main__":
    sys.exit(main())
