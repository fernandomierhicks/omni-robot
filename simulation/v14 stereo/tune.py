"""The matcher's settings for each resolution (Dec 15): a small sweep of StereoSGBM's block size, smoothness penalties and
uniqueness on a few poses at the base condition (room light, MJPEG q85), so neither 640 nor 1280 is judged on the other's
settings.  python tune.py [--poses 6]"""

from __future__ import annotations

import argparse
import itertools
from dataclasses import replace

import numpy as np

import accuracy as A
import pair as P
import stereo as S


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--poses", type=int, default=6)
    a = ap.parse_args()
    p = P.robot_params()
    m, d = P.build(p, P.StereoMount(), P.FULL)
    R = S.PairRenderer(m, d, A.BASE)
    poses = A.free_poses(m, d, a.poses, np.random.default_rng(555))
    frames = []
    for x, y, yaw, _ in poses:
        P.set_pose(m, d, x, y, yaw)
        zt, cls = R.truth_full("fwd_left")
        L, Rr = R.exposure("fwd_left"), R.exposure("fwd_right")
        for b in (1, 2):
            R.cfg = replace(A.BASE, bin=b)
            frames.append((b, R.sensor(L), R.sensor(Rr), *S.bin_truth(zt, cls, b)))
    R.cfg = A.BASE
    grid = list(itertools.product((5, 7, 9, 11, 13), ((8, 32), (4, 64), (2, 96)), (5, 10, 15)))
    for b in (1, 2):
        rows = []
        for bs, (p1, p2), uq in grid:
            mc = S.MatchConfig(block=bs, p1=p1, p2=p2, uniqueness=uq)
            n = g = bad = 0
            for bb, l, r, zt, cls in frames:
                if bb != b:
                    continue
                z, _ = S.match(l, r, A.BASE.f_px / b, 0.136, mc)
                has = (zt > 0) & (cls != S.CLASSES.index("robot"))
                gm = S.good_mask(z, zt) & has
                n += has.sum()
                g += gm.sum()
                bad += ((z > 0) & has & ~gm).sum()
            rows.append((g / n - 2 * bad / n, g / n, bad / n, bs, p1, p2, uq))
        rows.sort(reverse=True)
        print(f"bin {b}: score (good - 2 bad), good, bad, block, P1, P2, uniqueness")
        for r in rows[:6]:
            print("   ", " ".join(f"{v:.3f}" if isinstance(v, float) else str(v) for v in r))


if __name__ == "__main__":
    main()
