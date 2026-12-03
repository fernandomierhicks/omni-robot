"""Preliminary 2-layer autoroute of the carrier (Nov 18 2026): can the placement study route on two layers?

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" tools/route.py [passes]      (from pcb/v1, after tools/gen_pcb.py)

Reads omni_carrier.kicad_pcb (the placement, untouched), sets the routing rules, exports Specctra DSN, runs the Freerouting CLI
(FREEROUTING env var, else freerouting-cli.exe on PATH; v2.5.0 from github.com/freerouting/freerouting releases, no Java needed), imports
the session, pours GND on both layers and writes omni_carrier_routed.kicad_pcb (a study: the placement board stays the source until the
layout is approved; then the routed board becomes KiCad's). Then run KiCad's DRC on it:
    kicad-cli pcb drc --format json --severity-all -o out/route/drc_routed.json omni_carrier_routed.kicad_pcb

Rules (OSH Park 2-layer: 6 mil trace / space, 13 mil drill, 7 mil ring; the project file's classes, gen_pcb.project_rules): signals
0.25 mm, power (+5V, +3V3, GND) 0.5 mm, clearance 0.2 mm, vias 0.8 mm / 0.4 mm drill, copper 0.5 mm in from the edge. Freerouting's
automatic neckdown is off (it took tracks to 0.125 mm between pins, under OSH Park's 0.152).
"""
import json
import math
import os
import re
import shutil
import subprocess
import sys

import pcbnew

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(HERE, "omni_carrier.kicad_pcb")
OUT = os.path.join(HERE, "omni_carrier_routed.kicad_pcb")
WORK = os.path.join(HERE, "out", "route")
MM = pcbnew.FromMM
SIGNAL_W, POWER_W, CLEAR = 0.2, 0.3, 0.2
VIA_D, VIA_DRILL = 0.8, 0.4
POWER = ("+5V", "+3V3", "GND")


def router():
    """the router command: FREEROUTING_JAR (+ JAVA, a Java 25 java.exe: the jar is class version 69) runs freerouting-2.5.0.jar
    headless. The v2.5.0 native freerouting-cli.exe crashed on Windows in its board-snapshot serialisation (Nov 18), so the jar it is.
    Neckdown stays on: without it the router stalls at 34-37 unrouted on this board (Nov 19); it narrows tracks to 0.12-0.19 mm between
    pads (neck_width_um is not honoured), and NECK_MIN below widens those after import."""
    jar = os.environ.get("FREEROUTING_JAR")
    if jar:
        neck = os.environ.get("FR_NECKDOWN", "true")         # Nov 30 (rev D with GND routed): off leaves TX1 (U1.3-J17.3) unrouted
        return [os.environ.get("JAVA") or shutil.which("java") or "java", "-jar", jar, "--gui.enabled=false",
                f"--router.automatic_neckdown={neck}"]
    exe = os.environ.get("FREEROUTING") or shutil.which("freerouting-cli.exe")
    if not exe:
        sys.exit("set FREEROUTING_JAR to freerouting-2.5.0.jar (and JAVA to a Java 21 java.exe)")
    return [exe]


def power_class(dsn):
    """move the power nets out of kicad_default into a class of their own, POWER_W wide"""
    m = re.search(r"\(class kicad_default (.*?)\n\s*\(circuit", dsn, re.S)
    nets = m.group(1).split()
    rest = [n for n in nets if n not in POWER]
    via = re.search(r'\(use_via "([^"]+)"\)', dsn).group(1)
    um = lambda v: int(round(v * 1000))
    default = "(class kicad_default " + " ".join(rest) + "\n      (circuit"
    dsn = dsn[:m.start()] + default + dsn[m.end():]
    pclass = (f'    (class power {" ".join(n for n in POWER if n in nets)}\n'
              f'      (circuit\n        (use_via "{via}")\n      )\n'
              f'      (rule\n        (width {um(POWER_W)})\n        (clearance {um(CLEAR)})\n      )\n    )\n')
    i = dsn.index("(class kicad_default")
    return dsn[:i] + pclass.lstrip() + "    " + dsn[i:]


EDGE_KEEP = 0.3                             # the router's boundary 0.3 mm inside the board edge: with its 0.2 clearance, copper 0.5 from the edge


def shrink_boundary(dsn):
    """move the DSN's rectangular board boundary EDGE_KEEP inward (Freerouting keeps only its clearance to the boundary)"""
    m = re.search(r"\(boundary\s*\(path pcb 0 ([-\d. ]+)\)", dsn)
    v = [float(x) for x in m.group(1).split()]
    xs, ys = v[0::2], v[1::2]
    k = EDGE_KEEP * 1000
    x0, x1, y0, y1 = min(xs) + k, max(xs) - k, min(ys) + k, max(ys) - k
    path = f"{x1:g} {y0:g}  {x0:g} {y0:g}  {x0:g} {y1:g}  {x1:g} {y1:g}  {x1:g} {y0:g}"
    return dsn[:m.start(1)] + path + dsn[m.end(1):]


POUR_ONLY = ()                              # nets left to the pours alone. Nov 29 this was ("GND",) (routing GND stalled at 33 unrouted
                                            # with the bias columns); on the Nov 30 rev D that left 5 GND pads walled off from both pours by
                                            # tracks (J21.2 on the bottom edge, U2.2, C6, D3, J11.1), past a via's repair. Routed with the
                                            # signals, GND reaches every pad and the pours and stitching join the rest


def drop_nets(dsn, names=POUR_ONLY):
    """take nets out of the DSN's network and classes: their pads stay as obstacles, the router leaves them to the pours"""
    for n in names:
        dsn = re.sub(r"\n\s*\(net %s\n\s*\(pins[^)]*\)\n\s*\)" % re.escape(n), "", dsn)
        dsn = re.sub(r"(\(class [^\n]*?) %s(?=[\s)])" % re.escape(n), r"\1", dsn)
    return dsn


NECK_MIN = 0.153                          # no track under this (OSH Park: 0.1524). Nov 30: 0.16 left an SP_D16 neck 0.1967 from an
                                            # SP_D15 via (rule 0.2); the router's necks are ~0.15, so 0.153 keeps CLEAR


def widen_necks(board):
    n = 0
    for t in board.GetTracks():
        if t.Type() == pcbnew.PCB_TRACE_T and t.GetWidth() < MM(NECK_MIN):
            t.SetWidth(MM(NECK_MIN))
            n += 1
    return n


def gnd_pour(board):
    net = board.FindNet("GND")
    bb = board.GetBoardEdgesBoundingBox()
    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        z = pcbnew.ZONE(board)
        z.SetLayer(layer)
        z.SetNet(net)
        z.SetLocalClearance(MM(0.3))
        z.SetMinThickness(MM(0.25))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        z.SetThermalReliefGap(MM(0.4))
        z.SetThermalReliefSpokeWidth(MM(0.4))
        z.SetIsFilled(False)
        ol = z.Outline()
        ol.NewOutline()
        for x, y in ((bb.GetLeft(), bb.GetTop()), (bb.GetRight(), bb.GetTop()), (bb.GetRight(), bb.GetBottom()), (bb.GetLeft(), bb.GetBottom())):
            ol.Append(x, y)
        board.Add(z)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())


STITCH_STEP, STITCH_CLEAR = 3.0, 0.3        # GND via grid (mm) and its clearance to other copper (the rules' 0.2 + margin)


class Room:
    """where a GND via fits: clear of tracks, pads, other vias and the edge; off courtyards (bar the Teensy's: under it is open board)
    and, unless text=False, off the silk text"""

    def __init__(self, board, text=True):
        T = pcbnew.ToMM
        self.r = r = VIA_D / 2
        self.segs = [(T(t.GetStart().x), T(t.GetStart().y), T(t.GetEnd().x), T(t.GetEnd().y), T(t.GetWidth()))
                     for t in board.GetTracks() if t.Type() == pcbnew.PCB_TRACE_T]
        self.boxes = []                                          # (x0, y0, x1, y1, keep-out distance)
        for fp in board.GetFootprints():
            for p in fp.Pads():
                bb = p.GetBoundingBox()
                self.boxes.append((T(bb.GetLeft()), T(bb.GetTop()), T(bb.GetRight()), T(bb.GetBottom()), r + STITCH_CLEAR))
            if fp.GetReference() != "U1":
                bb = fp.GetCourtyard(pcbnew.F_CrtYd).BBox()
                self.boxes.append((T(bb.GetLeft()), T(bb.GetTop()), T(bb.GetRight()), T(bb.GetBottom()), r))
        for d in board.GetDrawings():
            if text and d.Type() == pcbnew.PCB_TEXT_T and d.GetLayer() in (pcbnew.F_SilkS, pcbnew.B_SilkS):
                bb = d.GetBoundingBox()
                self.boxes.append((T(bb.GetLeft()), T(bb.GetTop()), T(bb.GetRight()), T(bb.GetBottom()), r))
        self.vias = [(T(t.GetPosition().x), T(t.GetPosition().y)) for t in board.GetTracks() if t.Type() == pcbnew.PCB_VIA_T]
        bb = board.GetBoardEdgesBoundingBox()
        self.W, self.H = T(bb.GetWidth()), T(bb.GetHeight())

    @staticmethod
    def seg_dist(px, py, x0, y0, x1, y1):
        dx, dy = x1 - x0, y1 - y0
        L = dx * dx + dy * dy
        u = 0 if L == 0 else max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / L))
        return math.hypot(px - x0 - u * dx, py - y0 - u * dy)

    def free(self, x, y):
        r = self.r
        if x < r + 1.0 or y < r + 1.0 or x > self.W - r - 1.0 or y > self.H - r - 1.0:
            return False
        if any(self.seg_dist(x, y, *s[:4]) < r + s[4] / 2 + STITCH_CLEAR for s in self.segs):
            return False
        if any(x0 - k < x < x1 + k and y0 - k < y < y1 + k for x0, y0, x1, y1, k in self.boxes):
            return False
        return all(math.hypot(x - vx, y - vy) >= 2 * r + STITCH_CLEAR for vx, vy in self.vias)


def gnd_via(board, x, y):
    v = pcbnew.PCB_VIA(board)
    v.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
    v.SetWidth(MM(VIA_D))
    v.SetDrill(MM(VIA_DRILL))
    v.SetNet(board.FindNet("GND"))
    v.SetFrontTentingMode(pcbnew.TENTING_MODE_TENTED)            # masked over: silk may cross it
    v.SetBackTentingMode(pcbnew.TENTING_MODE_TENTED)
    board.Add(v)
    return v


def unconnected(board):
    board.BuildConnectivity()
    return board.GetConnectivity().GetUnconnectedCount(False)


def repair(board, points, reach=7.0, step=0.5, tries=60):
    """a GND pad still cut off (KiCad's DRC, `points`): try GND vias nearest it (over silk text too), keep the first that lowers the
    unconnected count"""
    filler = pcbnew.ZONE_FILLER(board)
    fixed = 0
    for px, py in points:
        room = Room(board, text=False)
        k = int(reach / step)
        cands = sorted(((px + i * step, py + j * step) for i in range(-k, k + 1) for j in range(-k, k + 1)),
                       key=lambda c: math.hypot(c[0] - px, c[1] - py))
        cands = [c for c in cands if room.free(*c)][:tries]
        base = unconnected(board)
        for x, y in cands:
            v = gnd_via(board, x, y)
            filler.Fill(board.Zones())
            if unconnected(board) < base:
                fixed += 1
                break
            board.Remove(v)
        filler.Fill(board.Zones())
    return fixed


def stitch(board):
    """GND vias on a grid wherever there is room, then keep only those both pours reach: the two pours become one ground, so no
    pour island (cut off by tracks) is left floating"""
    room = Room(board)
    added = []
    n = 0
    y = STITCH_STEP / 2
    while y < room.H:
        x = STITCH_STEP / 2
        while x < room.W:
            if room.free(x, y):
                added.append(gnd_via(board, x, y))
                room.vias.append((x, y))
            x += STITCH_STEP
        y += STITCH_STEP
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(board.Zones())
    zones = {z.GetLayer(): z for z in board.Zones()}
    for v in added:                                              # a via only one pour reaches joins nothing
        p = v.GetPosition()
        if all(zones[l].GetFilledPolysList(l).Contains(p) for l in (pcbnew.F_Cu, pcbnew.B_Cu)):
            n += 1
        else:
            board.Remove(v)
    filler.Fill(board.Zones())
    return n


# KiCad's default wants two thermal spokes per pad; tracks next to a few GND pads leave one. Every GND pad is through-hole and joins
# both pours, so one spoke a side is enough (this rule file sits beside each board's project)
DRU = '(version 1)\n(rule "one thermal spoke a side"\n  (condition "A.NetName == \'GND\'")\n  (constraint min_resolved_spokes 1))\n'


def write_dru():
    for name in ("omni_carrier", "omni_carrier_routed"):
        with open(os.path.join(HERE, f"{name}.kicad_dru"), "w", encoding="utf-8", newline="\n") as f:
            f.write(DRU)


def main():
    passes = sys.argv[1] if len(sys.argv) > 1 else "40"
    os.makedirs(WORK, exist_ok=True)
    # LoadBoard locks the project (~omni_carrier.kicad_pro.lck) and does not release it on exit; the next LoadBoard then waits on an
    # invisible "project is locked" prompt (Nov 18). Clear our own stale lock first and ours again at the end. Do not run this while the
    # project is open in KiCad.
    locks = [os.path.join(HERE, f"~{n}.kicad_pro.lck") for n in ("omni_carrier", "omni_carrier_routed")]   # --finish loads the routed one

    def unlock():
        for lock in locks:
            if os.path.exists(lock):
                os.remove(lock)
    unlock()
    try:
        if passes == "--finish":                 # pour and stitch the routed board again without rerouting it
            board = pcbnew.LoadBoard(OUT)
            old = [t for t in board.GetTracks() if t.Type() == pcbnew.PCB_VIA_T and t.GetNetname() == "GND"]
            old += [z for z in board.Zones()]
            for item in old:
                board.Remove(item)
            finish(board)
        else:
            route(passes)
        write_dru()
    finally:
        unlock()


def route(passes):
    board = pcbnew.LoadBoard(SRC)
    nc = board.GetDesignSettings().m_NetSettings.GetDefaultNetclass()
    nc.SetTrackWidth(MM(SIGNAL_W))
    nc.SetClearance(MM(CLEAR))
    nc.SetViaDiameter(MM(VIA_D))
    nc.SetViaDrill(MM(VIA_DRILL))
    dsn = os.path.join(WORK, "omni_carrier.dsn")
    ses = os.path.join(WORK, "omni_carrier.ses")
    assert pcbnew.ExportSpecctraDSN(board, dsn), "DSN export failed"
    with open(dsn, encoding="utf-8") as f:
        text = f.read()
    # the project's net classes (gen_pcb.project_rules) export the power class themselves; power_class only for a board without them
    own = re.search(r"\(class (?!kicad_default)[^\n]*\+5V", text)
    text = drop_nets(shrink_boundary(text if own else power_class(text)))
    with open(dsn, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    if os.path.exists(ses):
        os.remove(ses)
    log = os.path.join(WORK, "freerouting.log")
    with open(log, "w", encoding="utf-8") as f:
        subprocess.run(router() + ["-de", dsn, "-do", ses, "-mp", passes], stdout=f, stderr=subprocess.STDOUT, check=False,
                       timeout=1800)
    if not os.path.exists(ses):
        sys.exit(f"no session written: see {log}")
    assert pcbnew.ImportSpecctraSES(board, ses), "SES import failed"
    widened = widen_necks(board)
    print(f"{widened} necks widened to {NECK_MIN} mm")
    finish(board)


CLI = os.environ.get("KICAD_CLI", r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe")


def cut_off_gnd_pads(path):
    """(x, y) of the GND pads KiCad's DRC still lists as unconnected"""
    rpt = os.path.join(WORK, "drc_islands.json")
    subprocess.run([CLI, "pcb", "drc", "--format", "json", "-o", rpt, path], capture_output=True, check=False)
    with open(rpt, encoding="utf-8") as f:
        d = json.load(f)
    pts = []
    for u in d.get("unconnected_items", []):
        for it in u["items"]:
            if "pad" in it["description"] and "[GND]" in it["description"]:
                pts.append((it["pos"]["x"], it["pos"]["y"]))
    os.remove(rpt)
    return pts


def finish(board):
    gnd_pour(board)
    stitched = stitch(board)
    board.Save(OUT)
    pts = cut_off_gnd_pads(OUT)
    if pts:
        print(f"{len(pts)} GND pads cut off: {pts}; {repair(board, pts)} joined by a via")
        board.Save(OUT)
    tracks = [t for t in board.GetTracks()]
    vias = sum(1 for t in tracks if t.Type() == pcbnew.PCB_VIA_T)
    length = sum(pcbnew.ToMM(t.GetLength()) for t in tracks if t.Type() == pcbnew.PCB_TRACE_T)
    print(f"{len(tracks) - vias} track segments ({length:.0f} mm), {vias} vias ({stitched} GND stitching) -> {os.path.basename(OUT)}")


if __name__ == "__main__":
    main()
