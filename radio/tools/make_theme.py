#!/usr/bin/env python3
"""Render the OmniGrey EdgeTX theme images and the omni robot's bitmaps.

The Air75 package's WhoopGrey look (grey ground, blue accent; same PALETTE),
with the robot itself drawn top-down in its baselined filament colours
(design.md 2 "Colours": white deck and arm, Dark Gray pods, orange bumper /
bin / lidar pedestal, black hubs, TPU gray treads).

Outputs (all under sdcard/):
    THEMES/OmniGrey/background_480x320.png   <- the TX15's size
    THEMES/OmniGrey/background_480x272.png
    THEMES/OmniGrey/logo.png, screenshot1..3.png
    IMAGES/omni.png        model bitmap, 192x114 (model select)
    IMAGES/omnibot.png     the HUD's robot picture, 82x82

Usage:
    python make_theme.py
"""
import math
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
SD = ROOT / "sdcard"
THEME = SD / "THEMES" / "OmniGrey"
IMAGES = SD / "IMAGES"

# Mirrors THEMES/OmniGrey/theme.yml and OMNIHUD's C table. Keep them in step.
PALETTE = {
    "bg":       (0x14, 0x17, 0x1C),
    "panel":    (0x1E, 0x23, 0x2B),
    "border":   (0x3A, 0x42, 0x50),
    "text":     (0xEC, 0xEF, 0xF4),
    "dim":      (0x93, 0xA0, 0xB2),
    "accent":   (0x4F, 0xA8, 0xFF),
    "cyan":     (0x6F, 0xD3, 0xFF),
    "focus":    (0x2E, 0x86, 0xDE),
    "warn":     (0xFF, 0x4D, 0x4D),
    "ok":       (0x3E, 0xCF, 0x8E),
    "amber":    (0xFF, 0xB0, 0x20),
    "orange":   (0xFF, 0x7A, 0x1A),
    "disabled": (0x82, 0x91, 0xA3),
}

# the robot's filament colours (cad/v16/tools/palette.py, approximated for a
# dark screen)
ROBOT = {
    "white":  (0xEE, 0xEE, 0xE8),   # Jade White deck, arm
    "shade":  (0xC4, 0xC6, 0xC4),   # the deck's lower floor, in shadow
    "gray":   (0x54, 0x54, 0x54),   # Dark Gray pods, fins
    "orange": (0xFF, 0x7A, 0x1A),   # bumper, bin, lidar pedestal, riser
    "black":  (0x1A, 0x1A, 0x1A),   # hubs, lidar
    "tread":  (0x8E, 0x90, 0x89),   # TPU treads
}

FONT_CANDIDATES = [
    "C:/Windows/Fonts/consolab.ttf",
    "C:/Windows/Fonts/consola.ttf",
    "C:/Windows/Fonts/bahnschrift.ttf",
    "C:/Windows/Fonts/segoeui.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf",
]


def font(size, bold=True):
    order = FONT_CANDIDATES if bold else FONT_CANDIDATES[1:] + FONT_CANDIDATES[:1]
    for path in order:
        if Path(path).exists():
            try:
                return ImageFont.truetype(path, size)
            except OSError:
                continue
    return ImageFont.load_default()


def blend(c, other, t):
    return tuple(int(round(a + (b - a) * t)) for a, b in zip(c, other))


# -- the robot, top down ------------------------------------------------------

def robot_image(size, bg, ss=4):
    """The arm robot from above, front up, drawn at `ss`x and downsampled.

    Proportions from design.md 2: bumper r 232 (Ø465), wheel centres r 146 on
    the diagonals (X4), 140 mm wheels, lidar at the front, the SO-101 on its
    riser at x 140 reaching forward, the bin at the rear.
    """
    S = size * ss
    img = Image.new("RGB", (S, S), bg)
    d = ImageDraw.Draw(img)
    c = S / 2.0
    k = (S * 0.47) / 232.0          # px per mm: the bumper fills the frame

    def P(x, y):
        # robot frame (x forward, y left, mm) -> image (front up)
        return (c - y * k, c - x * k)

    def disc(x, y, r, fill, outline=None, width=0):
        cx, cy = P(x, y)
        d.ellipse([cx - r * k, cy - r * k, cx + r * k, cy + r * k], fill=fill,
                  outline=outline, width=int(width * k) if width else 0)

    def poly(pts, fill):
        d.polygon([P(x, y) for x, y in pts], fill=fill)

    def rot(pts, ang, ox=0.0, oy=0.0):
        ca, sa = math.cos(ang), math.sin(ang)
        return [(ox + x * ca - y * sa, oy + x * sa + y * ca) for x, y in pts]

    def rrect(x0, y0, x1, y1, r, fill):
        # an axis-aligned rounded rectangle in robot mm
        (ax, ay), (bx, by) = P(x1, y1), P(x0, y0)
        d.rounded_rectangle([min(ax, bx), min(ay, by), max(ax, bx), max(ay, by)],
                            radius=r * k, fill=fill)

    # soft shadow, then the bumper ring and the deck
    disc(-6, -6, 236, blend(bg, (0, 0, 0), 0.45))
    disc(0, 0, 232, ROBOT["orange"])
    disc(0, 0, 214, ROBOT["shade"])
    disc(0, 0, 200, ROBOT["white"])

    # four pods on the diagonals: dark gray fork, gray tread, black hub. Each
    # wheel rolls tangentially (its axle radial), so it reads as a bar across
    # the diagonal.
    for i in range(4):
        a = math.radians(45 + 90 * i)
        cx, cy = 146 * math.cos(a), 146 * math.sin(a)
        t = a + math.pi / 2         # rolling direction
        pod = rot([(-84, -34), (84, -34), (84, 34), (-84, 34)], t, cx, cy)
        poly(pod, ROBOT["gray"])
        tread = rot([(-70, -20), (70, -20), (70, 20), (-70, 20)], t, cx, cy)
        poly(tread, ROBOT["tread"])
        hub = rot([(-30, -22), (30, -22), (30, 22), (-30, 22)], t, cx, cy)
        poly(hub, ROBOT["black"])

    # rear bin (orange) and the arm's riser
    rrect(-200, -92, -70, 92, 14, ROBOT["orange"])
    rrect(-188, -80, -82, 80, 8, blend(ROBOT["orange"], (0, 0, 0), 0.25))
    rrect(95, -38, 175, 38, 8, ROBOT["orange"])

    # lidar at the front: orange pedestal, black turret, a hint of the scan
    disc(176, 0, 40, ROBOT["orange"])
    disc(176, 0, 30, ROBOT["black"])
    disc(176, 0, 11, (0x50, 0x55, 0x5C))

    # the SO-101 from its base at x 140, folded back over the deck towards
    # the bin (its stow), gripper last: white links with gray joints
    links = [(140, 0), (40, 18), (-30, 8), (-70, -22)]
    for (x0, y0), (x1, y1) in zip(links, links[1:]):
        a, b = P(x0, y0), P(x1, y1)
        d.line([a, b], fill=blend(ROBOT["white"], (0, 0, 0), 0.30), width=int(40 * k))
        d.line([a, b], fill=ROBOT["white"], width=int(30 * k))
    for x, y in links[:-1]:
        disc(x, y, 22, ROBOT["gray"])
        disc(x, y, 10, ROBOT["white"])
    gx, gy = links[-1]
    disc(gx, gy, 15, ROBOT["gray"])

    return img.resize((size, size), Image.LANCZOS)


# -- background ---------------------------------------------------------------

def technical_grid(w, h):
    """The WhoopGrey ground: flat grey, a faint grid, and -- for the robot --
    the lidar's scan rings in the corner instead of prop arcs."""
    img = Image.new("RGB", (w, h), PALETTE["bg"])
    d = ImageDraw.Draw(img)
    top, bottom = PALETTE["bg"], blend(PALETTE["bg"], (0, 0, 0), 0.35)
    for y in range(h):
        d.line([(0, y), (w, y)], fill=blend(top, bottom, y / max(1, h - 1)))
    minor = blend(PALETTE["bg"], PALETTE["border"], 0.18)
    major = blend(PALETTE["bg"], PALETTE["border"], 0.34)
    for x in range(0, w, 20):
        d.line([(x, 0), (x, h)], fill=major if x % 80 == 0 else minor)
    for y in range(0, h, 20):
        d.line([(0, y), (w, y)], fill=major if y % 80 == 0 else minor)
    cx, cy = int(w * 0.88), int(h * 1.05)
    for i, r in enumerate((60, 100, 140)):
        tone = PALETTE["orange"] if i == 0 else PALETTE["accent"]
        d.ellipse([cx - r, cy - r, cx + r, cy + r],
                  outline=blend(PALETTE["bg"], tone, 0.18), width=2)
    return img


def paste_robot(img, size, cx, cy, bg=None):
    sprite = robot_image(size, bg or img.getpixel((int(cx), int(cy))))
    img.paste(sprite, (int(cx - size / 2), int(cy - size / 2)))


# -- shared drawing helpers ---------------------------------------------------

def panel(d, box, fill=None, outline=None, radius=6, width=1):
    d.rounded_rectangle(box, radius=radius, fill=fill or PALETTE["panel"],
                        outline=outline or PALETTE["border"], width=width)


def header(d, w, title, subtitle=None):
    d.rectangle([0, 0, w, 34], fill=PALETTE["panel"])
    d.line([(0, 34), (w, 34)], fill=PALETTE["accent"], width=2)
    d.text((12, 8), title, font=font(18), fill=PALETTE["text"])
    if subtitle:
        d.text((w - 12, 11), subtitle, font=font(13), fill=PALETTE["dim"], anchor="ra")


def gauge(d, cx, cy, r, frac, colour, label, value):
    start, sweep = 135, 270
    d.arc([cx - r, cy - r, cx + r, cy + r], start, start + sweep, fill=PALETTE["border"], width=8)
    if frac > 0:
        d.arc([cx - r, cy - r, cx + r, cy + r], start,
              start + sweep * max(0.0, min(1.0, frac)), fill=colour, width=8)
    d.text((cx, cy - 6), value, font=font(20), fill=PALETTE["text"], anchor="mm")
    d.text((cx, cy + 14), label, font=font(11), fill=PALETTE["dim"], anchor="mm")


def chip(d, x, y, text, colour, w=None):
    tw = w or (len(text) * 9 + 18)
    d.rounded_rectangle([x, y, x + tw, y + 24], radius=12,
                        fill=blend(PALETTE["bg"], colour, 0.22), outline=colour)
    d.text((x + tw / 2, y + 12), text, font=font(13), fill=colour, anchor="mm")
    return tw


# -- the individual images ----------------------------------------------------

def make_logo():
    w, h = 480, 272
    img = technical_grid(w, h)
    d = ImageDraw.Draw(img)
    panel(d, [40, 58, 196, 214], fill=PALETTE["panel"])
    paste_robot(img, 140, 118, 136, PALETTE["panel"])
    d.text((222, 96), "OMNIGREY", font=font(40), fill=PALETTE["text"])
    d.text((224, 142), "OMNI ARM ROBOT", font=font(15), fill=PALETTE["orange"])
    d.line([(224, 166), (452, 166)], fill=PALETTE["border"], width=1)
    d.text((224, 176), "GREY / BLUE THEME", font=font(12), fill=PALETTE["dim"])
    return img


def make_screenshot_hud():
    w, h = 480, 272
    img = technical_grid(w, h)
    d = ImageDraw.Draw(img)
    header(d, w, "OMNI HUD", "LQ 100  -48dBm")
    panel(d, [8, 42, 150, 232])
    gauge(d, 79, 118, 50, 0.72, PALETTE["ok"], "ROBOT 6S", "72%")
    d.text((79, 196), "24.1V", font=font(20), fill=PALETTE["ok"], anchor="mm")
    panel(d, [158, 42, 472, 110])
    for i, (cap, val, col) in enumerate((("CURRENT", "4.2", PALETTE["cyan"]),
                                         ("POWER", "101", PALETTE["accent"]),
                                         ("STICKS", "35%", PALETTE["amber"]))):
        x = 210 + i * 104
        d.text((x, 56), cap, font=font(11), fill=PALETTE["dim"], anchor="mm")
        d.text((x, 84), val, font=font(22), fill=col, anchor="mm")
    panel(d, [158, 118, 472, 232])
    paste_robot(img, 96, 210, 175, PALETTE["panel"])
    d.text((300, 128), "ROBOT", font=font(11), fill=PALETTE["dim"])
    chip(d, 268, 144, "ACTIVE", PALETTE["accent"], w=96)
    d.text((402, 128), "GUARD", font=font(11), fill=PALETTE["dim"])
    chip(d, 370, 144, "ON", PALETTE["ok"], w=96)
    d.text((302, 180), "FAULT", font=font(11), fill=PALETTE["dim"])
    chip(d, 268, 196, "NONE", PALETTE["ok"], w=96)
    d.text((396, 180), "HEADING", font=font(11), fill=PALETTE["dim"])
    chip(d, 370, 196, "090 DEG", PALETTE["cyan"], w=96)
    return img


def make_screenshot_alt():
    w, h = 480, 272
    img = technical_grid(w, h)
    d = ImageDraw.Draw(img)
    header(d, w, "OMNI HUD", "NO TELEMETRY")
    panel(d, [8, 44, 236, 232])
    paste_robot(img, 170, 122, 138, PALETTE["panel"])
    panel(d, [244, 44, 472, 232])
    d.text((256, 56), "DRIVE  SD", font=font(13), fill=PALETTE["dim"])
    chip(d, 256, 76, "SAFE", PALETTE["ok"], w=80)
    d.text((256, 116), "GUARD  SF", font=font(13), fill=PALETTE["dim"])
    chip(d, 256, 136, "BYPASS", PALETTE["warn"], w=96)
    return img


def make_screenshot_model():
    w, h = 480, 272
    img = technical_grid(w, h)
    d = ImageDraw.Draw(img)
    header(d, w, "Manage models", "Robot")
    d.rounded_rectangle([8, 46, 236, 152], radius=8,
                        fill=blend(PALETTE["bg"], PALETTE["focus"], 0.30),
                        outline=PALETTE["accent"], width=2)
    paste_robot(img, 84, 58, 99)
    d.text((112, 66), "OMNI", font=font(18), fill=PALETTE["text"])
    d.text((112, 92), "CRSF  RX 2", font=font(12), fill=PALETTE["dim"])
    return img


def make_model_bitmap():
    w, h = 192, 114
    img = technical_grid(w, h)
    d = ImageDraw.Draw(img)
    paste_robot(img, 100, 54, 57)
    d.text((108, 28), "OMNI", font=font(26), fill=PALETTE["text"])
    d.line([(108, 62), (184, 62)], fill=PALETTE["border"])
    d.text((108, 68), "ARM ROBOT", font=font(11), fill=PALETTE["orange"])
    d.text((108, 84), "CRSF RX 2", font=font(10), fill=PALETTE["dim"])
    return img


def main():
    THEME.mkdir(parents=True, exist_ok=True)
    IMAGES.mkdir(parents=True, exist_ok=True)
    written = []
    for size in ((480, 320), (480, 272)):
        p = THEME / ("background_%dx%d.png" % size)
        technical_grid(*size).save(p)
        written.append(p)
    for maker, name in ((make_logo, "logo.png"),
                        (make_screenshot_hud, "screenshot1.png"),
                        (make_screenshot_alt, "screenshot2.png"),
                        (make_screenshot_model, "screenshot3.png")):
        p = THEME / name
        maker().save(p)
        written.append(p)
    p = IMAGES / "omni.png"
    make_model_bitmap().save(p)
    written.append(p)
    p = IMAGES / "omnibot.png"
    robot_image(82, PALETTE["panel"]).save(p)
    written.append(p)
    for p in written:
        print("wrote %s  (%d bytes)" % (p.relative_to(ROOT), p.stat().st_size))


if __name__ == "__main__":
    sys.exit(main())
