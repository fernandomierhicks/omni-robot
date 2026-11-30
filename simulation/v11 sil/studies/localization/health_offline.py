"""Offline localization-health signals from a run's scans (scan_log.py: scans.npz) against the map it localized on.

  python health_offline.py RUN [--map home_loc] [--plot out.png]

For each logged scan, at the robot's own map pose (what it believes) and at the truth: the share of beams "explained"
(their end within 0.10 m of an occupied map cell) and the share that "pass through" (a beam ending more than 0.3 m past
an occupied cell on its way: the map says it should have hit something first). A robot off its map shows few explained
beams and many passing through walls; a moved chair or an opened door only adds unexplained beams in free space or a
few through a door's leaf. Prints how well each signal separates scans with pose error > 0.5 m from < 0.15 m.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np

RUNS = Path("C:/Users/ferna/localization_runs")
MAPS = Path(__file__).resolve().parents[4] / "ros" / "maps"


def load_map(name):
    from PIL import Image
    from scipy.ndimage import distance_transform_edt
    meta = {l.split(":")[0].strip(): l.split(":", 1)[1].strip() for l in (MAPS / f"{name}.yaml").read_text().splitlines()
            if ":" in l}
    img = np.array(Image.open(MAPS / meta["image"]))[::-1]
    res = float(meta["resolution"])
    ox, oy = (float(v) for v in meta["origin"].strip("[]").split(",")[:2])
    occ = img < 50
    dist = distance_transform_edt(~occ) * res
    return dict(occ=occ, dist=dist, res=res, ox=ox, oy=oy, known=img != 205)


def signals(M, pose, ranges, a0, da, laser, rmin=0.2, rmax=12.0, step=0.05):
    """(explained, pass_through) shares of the valid beams at pose (x, y, yaw, map frame)."""
    x, y, yaw = pose
    lx, ly, lyaw = laser
    c, s = math.cos(yaw), math.sin(yaw)
    px, py = x + c * lx - s * ly, y + s * lx + c * ly
    ang = yaw + lyaw + a0 + da * np.arange(len(ranges))
    r = np.asarray(ranges, float)
    ok = np.isfinite(r) & (r > rmin) & (r < rmax)
    if ok.sum() < 20:
        return float("nan"), float("nan")
    r, ang = r[ok], ang[ok]
    ex, ey = px + r * np.cos(ang), py + r * np.sin(ang)
    h, w = M["occ"].shape

    def cell(xx, yy):
        j = np.floor((xx - M["ox"]) / M["res"]).astype(int)
        i = np.floor((yy - M["oy"]) / M["res"]).astype(int)
        inside = (i >= 0) & (j >= 0) & (i < h) & (j < w)
        return i.clip(0, h - 1), j.clip(0, w - 1), inside
    i, j, inside = cell(ex, ey)
    explained = inside & (M["dist"][i, j] <= 0.10)
    # pass-through: an occupied cell on the ray more than 0.3 m before its end
    through = np.zeros(len(r), bool)
    for k in np.arange(0.3, 12.0, step):
        live = r - 0.3 > k
        if not live.any():
            break
        qi, qj, qin = cell(px + k * np.cos(ang[live]), py + k * np.sin(ang[live]))
        hit = qin & M["occ"][qi, qj]
        idx = np.nonzero(live)[0][hit]
        through[idx] = True
    return float(explained.mean()), float(through.mean())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--map", default="home_loc")
    ap.add_argument("--plot")
    a = ap.parse_args()
    d = Path(a.run) if Path(a.run).exists() else RUNS / a.run
    z = np.load(d / "scans.npz")
    M = load_map(a.map)
    laser = tuple(z["laser"])
    a0, da = float(z["angle_min"]), float(z["angle_increment"])
    rows = []
    for t, rg, mp, tp in zip(z["t"], z["ranges"], z["mpose"], z["tpose"]):
        e = math.hypot(mp[0] - tp[0], mp[1] - tp[1])
        em, tm = signals(M, mp, rg, a0, da, laser)
        et, tt = signals(M, tp, rg, a0, da, laser)
        rows.append((t, e, em, tm, et, tt))
    R = np.array(rows)
    good, bad = R[:, 1] < 0.15, R[:, 1] > 0.5
    print(f"{d.name}: {len(R)} scans, {bad.sum()} with pose error > 0.5 m, {good.sum()} < 0.15 m")
    for k, nm in ((2, "explained @ belief"), (3, "through @ belief"), (4, "explained @ truth"), (5, "through @ truth")):
        g, b = R[good, k], R[bad, k]
        gs = f"good p5 {np.nanpercentile(g, 5):.2f} p50 {np.nanmedian(g):.2f}" if len(g) else "good -"
        bs = f"bad p50 {np.nanmedian(b):.2f} p95 {np.nanpercentile(b, 95):.2f}" if len(b) else "bad -"
        print(f"  {nm:20s} {gs}   {bs}")
    np.save(d / "health_offline.npy", R)
    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(14, 7), sharex=True)
        ax[0].plot(R[:, 0], R[:, 1], "k", label="pose error m")
        ax[0].axhline(0.5, color="r", lw=0.5)
        ax[0].legend()
        ax[1].plot(R[:, 0], R[:, 2], label="explained @ belief")
        ax[1].plot(R[:, 0], R[:, 3], label="through @ belief")
        ax[1].plot(R[:, 0], R[:, 4], ":", label="explained @ truth")
        ax[1].legend()
        plt.tight_layout()
        plt.savefig(a.plot, dpi=70)


if __name__ == "__main__":
    main()
