"""v14 stereo: a learned matcher on the dumped pairs (accuracy.py --dump), for "compute is not the constraint".

torchvision's RAFT (large, C_T_SKHT_V2 weights: an optical-flow network trained on FlyingChairs/Things, Sintel, KITTI, HD1K) run on each
rectified pair as flow left -> right; the disparity is -u. It stands in for the stereo networks a stronger computer would run (RAFT-Stereo,
CREStereo, IGEV, FoundationStereo), which are built for this and usually match better, so its scores are a floor, not a ceiling. A pixel
is kept when the right -> left flow agrees within max(1 px, 4 % of d) (occlusions and the image's edges drop out), d > 0.5 px and |v| < 1 px.

Runs in the omni-detect venv (CPU torch + torchvision; nothing installed): C:/Users/ferna/.venvs/omni-detect/Scripts/python.exe
learned.py DUMP_DIR. Writes <pair>_raft.npz (disp, valid) next to each pair; learned_eval.py scores them in the sim venv.
"""
import sys
import time
from pathlib import Path

import numpy as np
import torch
from torchvision.models.optical_flow import Raft_Large_Weights, raft_large

ITERS = 20
LR_TOL = (1.0, 0.04)                 # px, share of d: the left-right check's tolerance (the larger)


def prep(g: np.ndarray) -> torch.Tensor:
    t = torch.from_numpy(g.astype(np.float32))[None, None].repeat(1, 3, 1, 1)
    return t / 255.0 * 2.0 - 1.0


def sample_row(a: np.ndarray, x: np.ndarray) -> np.ndarray:
    """a[row, x] with linear interpolation along each row (x may be fractional or outside: nan there)"""
    h, w = a.shape
    x0 = np.floor(x).astype(np.int64)
    fr = x - x0
    ok = (x0 >= 0) & (x0 + 1 < w)
    x0c = np.clip(x0, 0, w - 2)
    rows = np.arange(h)[:, None]
    v = a[rows, x0c] * (1 - fr) + a[rows, x0c + 1] * fr
    return np.where(ok, v, np.nan)


def main():
    root = Path(sys.argv[1])
    torch.set_num_threads(int(sys.argv[2]) if len(sys.argv) > 2 else 16)
    model = raft_large(weights=Raft_Large_Weights.C_T_SKHT_V2).eval()
    files = sorted(p for p in root.glob("*.npz") if not p.stem.endswith("_raft"))
    t0 = time.time()
    for i, p in enumerate(files):
        out = p.with_name(p.stem + "_raft.npz")
        if out.exists():
            continue
        z = np.load(p)
        L, R = prep(z["left"]), prep(z["right"])
        with torch.no_grad():
            fl = model(L, R, num_flow_updates=ITERS)[-1][0].numpy()
            fr = model(R, L, num_flow_updates=ITERS)[-1][0].numpy()
        dL, vL = -fl[0], fl[1]
        dR = fr[0]                                                     # right -> left: +d
        h, w = dL.shape
        xr = np.arange(w)[None, :] - dL
        back = sample_row(dR, xr)
        valid = (dL > 0.5) & (np.abs(vL) < 1.0) & np.isfinite(back) & (np.abs(back - dL) < np.maximum(LR_TOL[0], LR_TOL[1] * np.abs(dL)))
        np.savez_compressed(out, disp=dL.astype(np.float32), valid=valid)
        print(f"{i + 1}/{len(files)} {p.name} valid {valid.mean():.2f} ({time.time() - t0:.0f} s)", flush=True)


if __name__ == "__main__":
    main()
