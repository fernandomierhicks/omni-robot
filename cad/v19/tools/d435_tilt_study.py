"""cad/v19 (Dec 15): could the D435 tilt (an STS3215 on the arm's bus)? The camera swept about the pivot that keeps its highest point
(the body's front-top edge at today's 30 deg), 0..35 deg down, against what is printed and frozen (floor 2, the five fins, the tower) and
the new stereo holders; and what each tilt sees of the floor ahead. A study, not a part: no cradle or servo is drawn (README: the answer).

Run: python d435_tilt_study.py     Writes: validation/stereo/d435_tilt.json
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
import build123d as b

sys.path.insert(0, str(Path(__file__).parent))
import d435_riser as D                                                # noqa: E402
import upper as U                                                     # noqa: E402
import wheel_motor as W                                               # noqa: E402

TILTS = (0, 5, 10, 15, 20, 25, 30, 35)
EDGE = np.array([12.5, 0.0, 12.5])                                   # the body's front-top edge in the camera frame (25 x 25 section)
PIVOT = D.to_r(EDGE)                                                 # robot frame, at today's 30 deg


def centre(t):
    return PIVOT - D.cam_R(t, 0.0) @ EDGE


def main():
    ctx = {}
    for f in sorted((U.OUT / 'parts').glob('*.step')):
        if f.stem.startswith(('floor2_F', 'riser_arm')):
            ctx[f.stem] = b.import_step(str(f))
    for f in sorted((W.ROOT / 'printed' / 'fins_dec7').glob('*.step')):
        ctx['printed_' + f.stem] = b.import_step(str(f))
    for f in sorted((W.ROOT / 'step_export' / 'stereo' / 'parts').glob('*.step')):
        ctx[f.stem] = b.import_step(str(f))
    mesh = D.mesh_of(list(ctx.values()))
    rows = []
    for t in TILTS:
        c = centre(t)
        cam = D.d435_real(D.cam_loc(tuple(c), t))
        bb = cam.bounding_box()
        gaps = {}
        for k, s in ctx.items():
            try:
                gaps[k] = round(float(cam.distance_to(s)), 1)
            except Exception:                                          # noqa: BLE001
                gaps[k] = None
        lens = D.lens_of(c, t, 0.0)
        fs = D.floor_sight(lens, t, 0.0, mesh)
        rows.append(dict(tilt_deg=t, centre_mm=[round(float(v), 1) for v in c],
                         body_mm=dict(x=[round(bb.min.X, 1), round(bb.max.X, 1)], z=[round(bb.min.Z, 1), round(bb.max.Z, 1)]),
                         top_ray_deg=round(D.DEPTH_FOV[1] / 2 - t, 1), lens_z_mm=round(float(lens[2]), 1),
                         nearest_gap_mm=min((v, k) for k, v in gaps.items() if v is not None), gaps_mm=gaps, **fs))
        print(t, rows[-1]['nearest_gap_mm'], rows[-1]['body_mm'], fs, flush=True)
    out = W.ROOT / 'validation' / 'stereo' / 'd435_tilt.json'
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(dict(pivot_mm=[round(float(v), 1) for v in PIVOT], rows=rows), indent=1), encoding='utf-8')
    print('wrote', out)


if __name__ == '__main__':
    main()
