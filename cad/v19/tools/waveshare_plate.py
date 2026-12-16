"""cad/v18, Dec 11 (Fernando: "modify WaveShare_mounting_plate so the part with the holes is 2 mm thicker"): the SO-101 kit's WaveShare
mounting plate (the servo bus adapter's plate on the back of the arm's base) with its holed plate 2 mm thicker.

The vendor part (kept as reference/parts/SO-101_WaveShare_Mounting_Plate_SO101_original.step): a 51 x 42 x 4 plate (z 0..4, R7 corners,
four Ø5 slots at 37 x 28: the adapter board's holes) with a raised middle to z 7.6 that meets the arm's base. Its z 0 face is the board's
face (robot x 109, so101_links.json). The plate grows 2 mm on that free face (z -2..0, the same outline and slots), so the raised part
and its fit on the arm do not move; the board's face moves to robot x 107 (electrical.SERVO_ADAPTER plate_face_x).
Writes reference/parts/SO-101_WaveShare_Mounting_Plate_SO101.step (the name the arm's parts load) and step_export/waveshare_plate/ (to print).

    C:/Users/ferna/.venvs/omni-robot-sim/Scripts/python.exe -B waveshare_plate.py
"""
import shutil
import sys
from pathlib import Path

import build123d as b

ROOT = Path(__file__).resolve().parents[1]
PARTS = ROOT / 'reference' / 'parts'
NAME = 'SO-101_WaveShare_Mounting_Plate_SO101'
ORIG = PARTS / f'{NAME}_original.step'
OUT = PARTS / f'{NAME}.step'
EXTRA = 2.0                                                            # mm added under the holed plate


def build():
    s = b.import_step(str(ORIG))
    bb = s.bounding_box()
    cut = b.Box(bb.size.X + 2, bb.size.Y + 2, EXTRA + 0.5, align=(b.Align.CENTER, b.Align.CENTER, b.Align.MIN)).moved(b.Location((0, 0, 0.0)))
    slab = (s & cut).moved(b.Location((0, 0, -EXTRA)))                 # the plate's own bottom 2.5 mm (outline, R7 corners, slots), moved
    out = s + slab                                                     # down 2 (z -2..0.5): overlapping 0.5 mm, not face to face
    if isinstance(out, b.ShapeList) or not hasattr(out, 'solids'):
        out = b.Compound(list(out))
    if len(out.solids()) != 1 or not out.is_valid:
        raise SystemExit(f'thickened plate: {len(out.solids())} solids, valid {out.is_valid}')
    return s, out


def main():
    if not ORIG.exists():                                              # first run: keep the vendor file
        shutil.copy2(OUT, ORIG)
    s, out = build()
    bb = out.bounding_box()
    print('original vol', round(s.volume, 1), '-> thick', round(out.volume, 1), 'bbox', [round(v, 2) for v in (*bb.min, *bb.max)], flush=True)
    b.export_step(out, str(OUT))
    ex = ROOT / 'step_export' / 'waveshare_plate'
    ex.mkdir(parents=True, exist_ok=True)
    b.export_step(out, str(ex / 'waveshare_mounting_plate_thick.step'))
    print('wrote', OUT, 'and', ex / 'waveshare_mounting_plate_thick.step', flush=True)


if __name__ == '__main__':
    sys.exit(main())
