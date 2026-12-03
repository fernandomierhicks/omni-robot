"""Place the omni-robot Teensy carrier's footprints on a board (placement study: no tracks yet).

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" tools/gen_pcb.py      (from pcb/v1, after tools/check.py)

Reads KiCad's own netlist (out/omni_carrier.net.xml), loads every footprint, assigns its nets and its symbol link (so
KiCad's "Update PCB from Schematic" keeps working), places it from PLACE below and writes omni_carrier.kicad_pcb with
the outline, OSH Park 2-layer rules and the mounting holes. Board frame: x right = robot +x (forward), y down =
robot -y (right side); the carrier sits on the power stack in cad/v15 (upper.py BLOCK['mcu'], 100 x 65 envelope at
robot (37, -143.5)). Edges follow the cables: -x the computer (Teensy USB), +y robot (top edge here) the IMU, ELRS and
the face / LEDs, -y robot (bottom edge) the motor chain slot and the converters below, +x the spares.
"""
import json
import os
import sys
import xml.etree.ElementTree as ET

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_sch                                  # noqa: E402  (CAN_MODEL; gen_sch imports only the standard library)

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KFP = os.environ.get("KICAD_FP", r"C:\Program Files\KiCad\10.0\share\kicad\footprints")
NET_XML = os.path.join(HERE, "out", "omni_carrier.net.xml")
OUT = os.path.join(HERE, "omni_carrier.kicad_pcb")
W, H = 90.5, 52.3                      # Nov 30: edge plugs overhang, J22 / J23 / D2 / test points packed in (Fernando: as small as possible); rev C 102 x 62
MARGIN = 0.5                            # courtyard to board edge
HOLE_IN = 3.5                           # M3 corner holes: centre 3.5 mm in from both edges (Fernando, Nov 18)
CORNER = 7.0                            # corner kept clear for the hole (its courtyard: r 3.45) and the screw head
GAP = 0.1                               # courtyard gap between neighbouring edge connectors (bodies 1.2 mm apart)
# Nov 30 (Fernando: "JST connectors can be flying a bit off board"): an edge XH header's pins sit EDGE_PIN from the edge, its
# pads (1.7 x 1.95) 0.5 mm clear of it (OSH Park: 0.381), its bulk wall (3.4 mm past the pins) overhanging the edge by ~1.9 mm;
# its notched wall and courtyard (2.9 mm past the pins) inboard
EDGE_PIN = gen_sch.XH_EDGE_PIN                 # 1.5; the edge footprints' silk stops 0.3 mm inside the edge
XH_IN = 2.9                             # an XH courtyard's reach past its pins on the notched side
MM = pcbnew.FromMM


def load_fp(fpid):
    lib, name = fpid.split(":")
    path = os.path.join(HERE, "omni_carrier.pretty") if lib == "omni_carrier" else os.path.join(KFP, lib + ".pretty")
    fp = pcbnew.FootprintLoad(path, name)
    if fp is None:
        raise FileNotFoundError(fpid)
    fp.SetFPID(pcbnew.LIB_ID(lib, name))
    return fp


def courtyard(fp):
    """courtyard bbox (mm) relative to the footprint's position, at its current orientation"""
    bb = fp.GetCourtyard(pcbnew.F_CrtYd).BBox()
    if bb.GetWidth() == 0:
        bb = fp.GetBoundingBox(False)
    p = fp.GetPosition()
    return (pcbnew.ToMM(bb.GetLeft() - p.x), pcbnew.ToMM(bb.GetRight() - p.x),
            pcbnew.ToMM(bb.GetTop() - p.y), pcbnew.ToMM(bb.GetBottom() - p.y))


def put(fp, rot=0, x=None, y=None, left=None, right=None, top=None, bottom=None):
    """orient, then place so the given courtyard edges (or the origin, x / y) land where asked"""
    fp.SetOrientationDegrees(rot)
    fp.SetPosition(pcbnew.VECTOR2I(0, 0))
    l, r, t, b = courtyard(fp)
    px = x if x is not None else (left - l if left is not None else right - r)
    py = y if y is not None else (top - t if top is not None else bottom - b)
    fp.SetPosition(pcbnew.VECTOR2I(MM(px), MM(py)))
    return px + l, px + r, py + t, py + b                 # placed courtyard


# ----------------------------------------------------------------------------------------------- placement
# Nov 29 (rev D): no bias columns, the ELRS receiver on a lead (J5 an XH4), the spares grouped by peripheral. Bands from the top:
# the top row of plugs, its silk labels, the Teensy, a middle band (CAN modules, J19, the small parts), the bottom row's labels and
# plugs. Right of the Teensy: the buzzer, J18 and the right-edge column (J11, J16) between the corner holes.
LABEL_BAND = 4.9                        # a row's silk band: pin names (rotated, ~3 mm) + the connector's name (1 mm)
TEENSY_Y = EDGE_PIN + XH_IN + LABEL_BAND + 16.51 + 0.2     # pad 1 row: the Teensy's board edge (pad 1 - 16.51) just under the top labels


# NOTCHES (Fernando, Nov 29): every edge connector's notched wall (the XH header's thin side, 2.35 mm from its pins; the
# footprint's -y) faces into the board, its bulk (3.4 mm) toward the edge: the top row turned 180, the bottom row 0, the
# right column 90 (already so). That reverses each row's pin order along the edge (pin 1 at the right on the top row).
def place(fps):
    """every footprint's place (positions set in place)"""
    E = MARGIN
    # top edge (robot +y: IMU, face LEDs, ELRS): pins along x, bodies inboard
    x = CORNER
    for ref in ("J4", "J3", "J20", "J15", "J5", "J23"):
        _, x, _, _ = put(fps[ref], 180, left=x, y=EDGE_PIN)       # notches inboard (Nov 29, see NOTCHES), bulk over the edge
        x += GAP
    # the Teensy: USB end at the left edge (rot 90: pad 1 at the USB end, pads 25-48 in the row 15.24 above)
    put(fps["U1"], 90, x=3.6, y=TEENSY_Y)
    # right edge (robot +x): two XH6 spares between the corner holes
    y = CORNER + 0.3
    for ref in ("J11", "J16"):
        _, _, _, y = put(fps[ref], 90, x=W - EDGE_PIN, top=y)
        y += GAP
    # bottom edge (robot -y: the motor chain's slot, the converters below)
    x = CORNER
    for ref in ("J6", "J10", "J12", "J21", "J13", "J17"):
        _, x, _, _ = put(fps[ref], 0, left=x, y=H - EDGE_PIN)     # notches inboard, bulk over the edge
        x += GAP
    # right of the Teensy's far end: the buzzer and, beside it, J18 (PWM) standing along y (Nov 30: J11 / J16 / J18's names on the
    # back silk, so J18 sits in the strip their front labels took)
    tx1 = 3.6 + 59.98                                                  # the Teensy's courtyard end
    _, bz_r, bz_t, bz_b = put(fps["BZ1"], 0, left=tx1 + 0.8, top=EDGE_PIN + XH_IN + LABEL_BAND + 0.3)
    _, j18_r, _, _ = put(fps["J18"], 90, left=bz_r + 0.25, top=bz_t)
    assert j18_r <= W - EDGE_PIN - XH_IN - 0.3, j18_r
    # middle band, under the Teensy: the CAN modules (standing in 1x6 sockets) at the left over J6 / J10, J19, the small parts
    mid = TEENSY_Y + 1.56 + 0.6                                        # under the Teensy's courtyard
    put(fps["U2"], 90, left=1.2, top=mid)
    put(fps["U3"], 90, left=1.2, top=mid + 5.0)
    _, j19_r, _, _ = put(fps["J19"], 0, left=19.6, top=mid)

    def row(refs, x0, y0, gap=0.9):
        """left to right from x0, courtyards `gap` apart"""
        for ref in refs:
            _, x0, _, _ = put(fps[ref], 0, left=x0, top=y0)
            x0 += gap
    _, j22_r, _, _ = put(fps["J22"], 0, left=j19_r + 0.4, top=mid)     # spare I2C (DNI), beside J19
    row(["C5", "C6"], 2.0, mid + 8.9, gap=1.0)                          # bulk caps, under the CAN modules
    right = j22_r + 0.3                                                 # under the Teensy's far end, three rows
    row(["R26", "R20"], right, mid)                                     # NeoPixel, RGB series resistors
    row(["R21", "R22"], right, mid + 4.6)
    row(["Q1"], right, mid + 9.2)                                       # buzzer switch PN2222A
    # test points (Fernando: beside the buzzer): a column of TH pads 2.55 mm apart under it, by the Teensy's end (TP4, the second
    # GND, at the end of the third row); names on the back
    for i, k in enumerate((1, 2, 3, 5, 6, 7, 8)):
        put(fps[f"TP{k}"], 0, left=tx1 + 0.4, top=bz_b + 0.3 + 2.55 * i)
    x0 = tx1 + 0.4 + 2.5 + 0.4                                          # under the buzzer, beside the test points
    x0 -= 0.15
    row(["R15", "R13"], x0, bz_b + 0.3, gap=0.6)                        # 3V3 LED's 1k; the buzzer's 1k base
    _, xr, _, _ = put(fps["R12"], 0, left=x0, top=bz_b + 4.9)          # its 100k pull-down,
    put(fps["D1"], 180, left=xr + 1.1, top=bz_b + 4.9)                 # its flyback, turned so its A mark sits left, clear of J18
    row(["D2", "D3", "TP4"], x0, bz_b + 9.5, gap=1.6)                   # the 5 V input's Schottky (DNI); the 3V3 LED
    # M3 mounting holes at the corners
    for ref, (hx, hy) in zip(("H1", "H2", "H3", "H4"), HOLES):
        put(fps[ref], 0, x=hx, y=hy)


# Nov 18 (Fernando): the four M3 holes at the board's corners, 3.5 mm in from both edges
HOLES = ((HOLE_IN, H - HOLE_IN), (HOLE_IN, HOLE_IN), (W - HOLE_IN, HOLE_IN), (W - HOLE_IN, H - HOLE_IN))


# ----------------------------------------------------------------------------------------------- silkscreen
# Nov 29: every connector's pins named on the silk (beside its pins, on the side given), then its name; the small parts' values.
# Pin names follow the far end where it has its own (the BNO085 board's pads, the receiver's G V R T); spares by Teensy pin number.
CONN_SILK = {                       # ref: (side, name, [pin 1..n])
    "J4": ("down", "J4 IMU PWR", ["GND", "3V3"]),                       # by pin number; pin 1 at the right
    "J3": ("down", "J3 BNO085 SPI", ["RST", "INT", "CS", "AD0", "SDA", "SCL"]),
    "J20": ("down", "J20 NEOPIX", ["5V", "DIN", "GND"]),
    "J15": ("down", "J15 RGB", ["R", "GND", "G", "B"]),
    "J5": ("down", "J5 ELRS", ["T", "R", "V", "G"]),
    "J6": ("up", "J6 CAN1", ["H", "L"]),
    "J10": ("up", "J10 CAN3", ["H", "L"]),
    "J12": ("up", "J12 INA3221", ["3V3", "GND", "SDA", "SCL"]),
    "J21": ("up", "J21 INA226", ["3V3", "GND", "SDA", "SCL"]),
    "J13": ("up", "J13 SYNC", ["GND", "TRIG", "SYNC", "STRB"]),
    "J17": ("up", "J17 TX1 RX1 TX5 RX5", ["GND", "3V3", "1", "0", "20", "21"]),
    "J11": ("back", "J11 SPI1", ["GND", "3V3", "SCK", "MOSI", "MISO", "CS"]),      # back, functions (pins 27 26 39 38): Nov 30
    "J16": ("back", "J16 UART", ["GND", "3V3", "TX3", "RX3", "TX4", "RX4"]),         # pins 14 15 17 16
    "J18": ("back", "J18 PWM", ["GND", "3V3", "2", "3", "33", "36", "37"]),
    "J19": ("down", "J19 A16 A17 IO", ["GND", "3V3", "40", "41", "32", "34"]),
    "J22": ("down", "J22 I2C", ["3V3", "GND", "SDA", "SCL"]),
    "J23": ("down", "J23 5V IN", ["5V", "GND"]),
}
PART_SILK = {                       # ref: (side, text)
    "R12": ("down", "100k"), "R13": ("down", "1k"), "R15": ("down", "1k"), "R20": ("down", "330"), "R21": ("down", "100"),
    "R22": ("down", "100"), "R26": ("down", "330"), "D1": ("down", "4148"),
    "D3": ("down", "3V3"), "D2": ("down", "5819"),   # Nov 30 (Fernando): none on U2 / U3, C5 / C6, Q1, BZ1
}
TP_SILK = ["5V", "3V3", "GND", "GND", "CTX", "CRX", "SDA", "SCL"]   # TP1..TP8 (CAN1 TX / RX)
PIN_TXT, NAME_TXT, PART_TXT = 0.8, 1.0, 0.8                      # text heights (mm); OSH Park silk: >= 0.15 mm lines
SILK_GAP = 0.25


def text(board, s, x, y, size, rot=0, h=None, v=None, layer=None, bold=False):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(s)
    t.SetLayer(layer if layer is not None else pcbnew.F_SilkS)
    t.SetTextSize(pcbnew.VECTOR2I(MM(size), MM(size)))
    t.SetTextThickness(MM(0.15 if size < 1.2 else 0.2))
    t.SetBold(bold)
    t.SetHorizJustify(h if h is not None else pcbnew.GR_TEXT_H_ALIGN_CENTER)
    t.SetVertJustify(v if v is not None else pcbnew.GR_TEXT_V_ALIGN_CENTER)
    t.SetTextAngleDegrees(rot)
    t.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
    if layer == pcbnew.B_SilkS:
        t.SetMirrored(True)
    board.Add(t)
    return t


def text_len(board, s, size):
    """a string's length (mm) at this height (KiCad's stroke font)"""
    t = pcbnew.PCB_TEXT(board)
    t.SetText(s)
    t.SetTextSize(pcbnew.VECTOR2I(MM(size), MM(size)))
    t.SetTextThickness(MM(0.15))
    return pcbnew.ToMM(t.GetBoundingBox().GetWidth())


def absolute_courtyard(fp):
    l, r, t, b = courtyard(fp)
    p = fp.GetPosition()
    x, y = pcbnew.ToMM(p.x), pcbnew.ToMM(p.y)
    return x + l, x + r, y + t, y + b


BACK_TXT = 0.8                                   # KiCad / OSH Park minimum


def back_labels(board, fp, name, pins):
    """a column connector's pin names on the back silk, just left of its pads (mirrored, read from below), its name past them"""
    T = pcbnew.ToMM
    deep = max(text_len(board, s, BACK_TXT) for s in pins)
    lefts = []
    for p in fp.Pads():
        bb = p.GetBoundingBox()
        right = T(bb.GetLeft()) - SILK_GAP
        s = pins[int(p.GetNumber()) - 1]
        w = text_len(board, s, BACK_TXT)
        text(board, s, right - w / 2, T(p.GetPosition().y), BACK_TXT, 0, layer=pcbnew.B_SilkS)
        lefts.append(right - deep)
    ys = [T(p.GetPosition().y) for p in fp.Pads()]
    text(board, name, min(lefts) - 0.3 - BACK_TXT / 2, (min(ys) + max(ys)) / 2, BACK_TXT, 90, layer=pcbnew.B_SilkS)


def silk(board, fps):
    L, R = pcbnew.GR_TEXT_H_ALIGN_LEFT, pcbnew.GR_TEXT_H_ALIGN_RIGHT
    T, B = pcbnew.GR_TEXT_V_ALIGN_TOP, pcbnew.GR_TEXT_V_ALIGN_BOTTOM
    for fp in fps.values():                            # the board's own texts replace the footprints' reference / value
        fp.Reference().SetVisible(False)
        fp.Value().SetVisible(False)
    for ref, (side, name, pins) in CONN_SILK.items():
        fp = fps[ref]
        if side == "back":
            back_labels(board, fp, name, pins)
            continue
        l, r, t, b = absolute_courtyard(fp)
        pads = {p.GetNumber(): (pcbnew.ToMM(p.GetPosition().x), pcbnew.ToMM(p.GetPosition().y)) for p in fp.Pads()}
        assert len(pads) == len(pins), ref
        deep = max(text_len(board, s, PIN_TXT) for s in pins)
        for k, s in enumerate(pins):
            px, py = pads[str(k + 1)]
            if side == "down":
                text(board, s, px, b + SILK_GAP, PIN_TXT, 90, h=R)
            elif side == "up":
                text(board, s, px, t - SILK_GAP, PIN_TXT, 90, h=L)
            else:                                       # left
                text(board, s, l - SILK_GAP, py, PIN_TXT, 0, h=R)
        if side == "down":
            text(board, name, (l + r) / 2, b + SILK_GAP + deep + 0.3, NAME_TXT, 0, v=T)
        elif side == "up":
            text(board, name, (l + r) / 2, t - SILK_GAP - deep - 0.3, NAME_TXT, 0, v=B)
        else:
            text(board, name, l - SILK_GAP - deep - 0.3, (t + b) / 2, NAME_TXT, 90, v=B)
    for ref, (side, s) in PART_SILK.items():
        l, r, t, b = absolute_courtyard(fps[ref])
        text(board, s, (l + r) / 2, b + 0.3, PART_TXT, 0, v=T)
    # the test points' names: no room beside them on either side, so a legend on the back under the board's name (Fernando: drop
    # silk that doesn't fit)
    # the board's name on the back, between the Teensy's socket rows (no pads there; the front is full)
    yc = TEENSY_Y - 7.62
    text(board, "omni-robot Teensy 4.1 carrier", 33.0, yc - 2.0, 1.2, layer=pcbnew.B_SilkS)
    text(board, "v1 rev D  2026-11-29  pcb/v1", 33.0, yc + 0.4, 1.0, layer=pcbnew.B_SilkS)
    text(board, "USB end: robot -x (computer)", 33.0, yc + 2.4, 1.0, layer=pcbnew.B_SilkS)
    text(board, "TP by the buzzer, top down: 5V 3V3 GND CTX CRX SDA SCL; GND by the LED", 33.0, yc + 4.4, 0.8,
         layer=pcbnew.B_SilkS)


# OSH Park 2-layer fab limits and the routing classes, in the project file: KiCad 10 keeps a board's design rules in the .kicad_pro, so
# the values set on the BOARD above do not survive board.Save and DRC would use KiCad's defaults (0.2 mm track, 0.5 mm to the edge).
RULES = {"min_clearance": 0.1524, "min_track_width": 0.1524, "min_through_hole_diameter": 0.33, "min_via_diameter": 0.6858,
         "min_via_annular_width": 0.1778, "min_copper_edge_clearance": 0.381, "min_hole_clearance": 0.25,
         "min_hole_to_hole": 0.25}
CLASSES = [{"name": "Default", "track_width": 0.2, "clearance": 0.2, "via_diameter": 0.8, "via_drill": 0.4},
           {"name": "Power", "track_width": 0.3, "clearance": 0.2, "via_diameter": 0.8, "via_drill": 0.4}]
# Nov 29: power 0.4 mm (was 0.5): it passes between the Teensy's 1.7 mm pads (0.84 gap = 0.4 + 2 x 0.2), and carries ~1 A on 1 oz
# outer copper (10 C rise, IPC-2221), over USB's 0.5-0.9 A; GND is the pours
POWER_NETS = ("+5V", "+3V3", "GND")


def project_rules():
    pro = os.path.join(HERE, "omni_carrier.kicad_pro")
    with open(pro, encoding="utf-8") as f:
        d = json.load(f)
    d.setdefault("board", {}).setdefault("design_settings", {}).setdefault("rules", {}).update(RULES)
    ns = d.setdefault("net_settings", {})
    ns["classes"] = CLASSES
    ns["netclass_patterns"] = [{"netclass": "Power", "pattern": n} for n in POWER_NETS]
    with open(pro, "w", encoding="utf-8", newline="\n") as f:
        json.dump(d, f, indent=2)


def main():
    root = ET.parse(NET_XML).getroot()
    board = pcbnew.BOARD()
    ds = board.GetDesignSettings()
    ds.m_TrackMinWidth = MM(0.1524)                   # OSH Park 2-layer: 6 mil trace / space, 13 mil drill, 7 mil ring
    ds.m_MinClearance = MM(0.1524)
    ds.m_MinThroughDrill = MM(0.33)
    ds.m_ViasMinSize = MM(0.33 + 2 * 0.1778)
    ds.m_CopperEdgeClearance = MM(0.381)
    nets = {}
    for net in root.iter("net"):
        name = net.get("name")
        ni = pcbnew.NETINFO_ITEM(board, name)
        board.Add(ni)
        for node in net.iter("node"):
            nets[(node.get("ref"), node.get("pin"))] = ni
    fps = {}
    for comp in root.iter("comp"):
        ref = comp.get("ref")
        fpid = comp.findtext("footprint")
        if not fpid:
            continue
        fp = load_fp(fpid)
        fp.SetReference(ref)
        fp.SetValue(comp.findtext("value"))
        ts = comp.find("tstamps")
        if ts is not None and ts.text:
            fp.SetPath(pcbnew.KIID_PATH("/" + ts.text.strip()))
        for pad in fp.Pads():
            ni = nets.get((ref, pad.GetNumber()))
            if ni is not None:
                pad.SetNet(ni)
        if ref in ("U2", "U3"):                       # the CAN module standing in KiCad's 1x6 socket (gen_sch.CAN_MODEL)
            path, off, rot = gen_sch.CAN_MODEL
            m = pcbnew.FP_3DMODEL()
            m.m_Filename = path
            m.m_Offset = pcbnew.VECTOR3D(*off)
            m.m_Rotation = pcbnew.VECTOR3D(*rot)
            fp.Models().push_back(m)
        board.Add(fp)
        fps[ref] = fp
    place(fps)
    silk(board, fps)
    edge = pcbnew.PCB_SHAPE(board)
    edge.SetShape(pcbnew.SHAPE_T_RECT)
    edge.SetStart(pcbnew.VECTOR2I(0, 0))
    edge.SetEnd(pcbnew.VECTOR2I(MM(W), MM(H)))
    edge.SetLayer(pcbnew.Edge_Cuts)
    edge.SetWidth(MM(0.1))
    board.Add(edge)
    board.Save(OUT)
    project_rules()
    print(f"{len(fps)} footprints placed on {W} x {H} mm -> {os.path.basename(OUT)}")


if __name__ == "__main__":
    main()
