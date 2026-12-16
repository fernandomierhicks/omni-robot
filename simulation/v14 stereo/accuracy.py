"""How well the Arducam pair measures the home (Dec 15): its dense depth against the truth at random poses, condition by
condition, beside the D435's at the same poses.

    python accuracy.py [--baseline 0.136] [--tilt 30] [--poses 40] [--seed 0] [--quick]

One process per (baseline, D435 tilt): the pair at pair.StereoMount(baseline) on v13's robot in the photographed home
(textures.py), the D435 on its cradle at --tilt deg down (its projector's dots and its own depth). At each pose (a free spot
in the rooms the robot works in, a random heading) the robot is still unless a condition moves it, and each condition
changes one thing from BASE (640 x 400 binned, a 200 lux room, MJPEG q85, triggered together, no dots):

  clean        no sensor at all (the render as is): the textures' own limit
  bin1         matching at the full 1280 x 800
  day / lamp / dim     the light (pair.LIGHT)
  raw / q95 / q60      the link: YUY2 (uncompressed), MJPEG quality
  dots / dots_lamp     the D435's projector on (stereo.py), at the room's or a lamp's light
  drive / drive_free   the robot driving 1 m/s straight ahead through the exposure, the cameras triggered together or free
                       running (the right one's exposure up to half a frame later, uniform)
  turn / turn_free     turning 1 rad/s in place, the same
  bin1_lamp    full size in lamp light
  d435         the D435's own depth (v11 depth_noise.d435, its "realistic" model) in its own view

Measures, over every pixel with truth (not the robot itself, not the sky past the windows), by range and surface: matched
(fill), good (within max(3 cm, 3 %)), bad (matched outside it) and the median error; and what a guard needs, in the world:
  obstacle     pixels whose true point is 3-45 cm over the floor (the robot's height) and 0.25-2 m away: the share found
               (good) per range band
  phantom      matched pixels that put a point 5-45 cm over the floor within 2 m where the truth is > max(5 cm, 5 %) away
               along the view: the share of all points the pair puts in that band (a guard must filter these)
Writes results/accuracy_b<baseline>_t<tilt>.json.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import replace
from pathlib import Path

import numpy as np

import pair as P
import stereo as S

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
BASE = replace(P.HALF)
ROOMS = ("family room", "living room", "dining room", "bedroom 1", "bedroom 2", "bedroom 3", "kitchen", "hallway", "entry")
MATCH = {1: S.MatchConfig(), 2: S.MatchConfig()}   # per bin (tune.py)
V_DRIVE, W_TURN = 1.0, 1.0           # m/s, rad/s
DUMP_CONDS = ("base", "lamp", "dim", "drive")   # --dump: the pairs learned.py matches
N_SUB = 3                            # renders across one exposure


def free_poses(m, d, n: int, rng, clear: float = 0.30) -> list:
    """n (x, y, yaw) on free floor in ROOMS, the robot's circle + clear from anything at the lidar's and the arm's height"""
    import home
    from scipy.ndimage import binary_dilation
    grids = [home.occupancy(m, d, z=z)[0] for z in (0.05, 0.163, 0.35)]
    occ = grids[0] | grids[1] | grids[2]
    res = 0.05
    k = int(math.ceil(clear / res))
    yy, xx = np.mgrid[-k:k + 1, -k:k + 1]
    occ = binary_dilation(occ, structure=(xx ** 2 + yy ** 2) <= k * k)
    x0, y0 = -home.AREA[0] / 2, -home.AREA[1] / 2
    out = []
    tries = 0
    while len(out) < n and tries < 100000:
        tries += 1
        room = ROOMS[rng.integers(len(ROOMS))]
        rx0, ry0, rx1, ry1 = home.ROOMS[room]
        x, y = rng.uniform(rx0 + clear, rx1 - clear), rng.uniform(ry0 + clear, ry1 - clear)
        i, j = int((y - y0) / res), int((x - x0) / res)
        if occ[i, j] or home.in_den((x, y), 0.3) or abs(home.floor_z((x, y))) > 0.005:
            continue
        out.append((x, y, float(rng.uniform(-math.pi, math.pi)), room))
    return out


def world_points(z: np.ndarray, K, pos, R) -> np.ndarray:
    """camera depth (along the optical axis) -> world points (H, W, 3); MuJoCo camera frame (x right, y up, -z ahead)"""
    fx, fy, cx, cy = K
    h, w = z.shape
    v, u = np.mgrid[0:h, 0:w].astype(np.float32)
    pc = np.stack([(u - cx) / fx * z, -(v - cy) / fy * z, -z], -1)
    return pos + pc @ R.T


def guard_measures(z, zt, cls, K, pos, R, robot_xy) -> dict:
    has = (zt > 0) & (cls != S.CLASSES.index("robot"))
    Xt = world_points(zt, K, pos, R)
    Xe = world_points(z, K, pos, R)
    rt = np.hypot(Xt[..., 0] - robot_xy[0], Xt[..., 1] - robot_xy[1])
    re = np.hypot(Xe[..., 0] - robot_xy[0], Xe[..., 1] - robot_xy[1])
    good = S.good_mask(z, zt) & has
    obst = has & (Xt[..., 2] >= 0.03) & (Xt[..., 2] <= 0.45)
    out = {}
    for lo, hi in ((0.25, 0.5), (0.5, 1.0), (1.0, 2.0)):
        sel = obst & (rt >= lo) & (rt < hi)
        out[f"obst_{lo}_{hi}"] = (int(sel.sum()), int((sel & good).sum()))
    band = (z > 0) & has & (Xe[..., 2] >= 0.05) & (Xe[..., 2] <= 0.45) & (re < 2.0)
    far = np.abs(z - zt) > np.maximum(0.05, 0.05 * zt)
    out["band"] = (int(band.sum()), int((band & far).sum()))
    floorish = has & (Xt[..., 2] < 0.02) & (rt < 2.0)
    out["floor_phantom"] = (int(floorish.sum()), int((floorish & band & far).sum()))
    # 5 cm voxels of the obstacle band in view (truth) and found (a good point in them), by range band
    vox = {}
    for lo, hi in ((0.25, 1.0), (1.0, 2.0)):
        sel = obst & (rt >= lo) & (rt < hi)
        vox[(lo, hi)] = (_vox(Xt[sel]), _vox(Xt[sel & good]))
    return out, vox


def _vox(X: np.ndarray) -> np.ndarray:
    k = np.floor(X / VOX).astype(np.int64) + 1000
    return np.unique(k[:, 0] * 10 ** 8 + k[:, 1] * 10 ** 4 + k[:, 2])


VOX = 0.05


def add_cover(cov: dict, vox_by_cond: dict):
    """per range band: each condition's found voxels against the union of what the pair (base) and the D435 had in view"""
    for band in ((0.25, 1.0), (1.0, 2.0)):
        allv = np.union1d(*(vox_by_cond[c][band][0] for c in ("base", "d435") if c in vox_by_cond)) \
            if "d435" in vox_by_cond else vox_by_cond["base"][band][0]
        if allv.size == 0:
            continue
        for c, v in vox_by_cond.items():
            t = cov.setdefault(c, {}).setdefault(f"{band[0]}_{band[1]}", [0, 0])
            t[0] += int(allv.size)
            t[1] += int(np.intersect1d(v[band][1], allv).size)


def add(acc: dict, key: str, z, zt, cls, gm: dict):
    a = acc.setdefault(key, {"cells": {}, "guard": {}})
    for r in S.errors(z, zt, cls):
        c = a["cells"].setdefault(f"{r['lo']}-{r['hi']}|{r['cls']}", dict(n=0, matched=0, good=0, bad=0, med=[]))
        c["n"] += r["n"]
        c["matched"] += r["matched"]
        c["good"] += r["good"]
        c["bad"] += r["bad"]
        if r["med"] is not None:
            c["med"].append((r["matched"], r["med"]))
    for k, (n, g) in gm.items():
        t = a["guard"].setdefault(k, [0, 0])
        t[0] += n
        t[1] += g


def summarize(acc: dict) -> dict:
    out = {}
    for key, a in acc.items():
        tot = dict(n=0, matched=0, good=0, bad=0)
        cells = {}
        for ck, c in a["cells"].items():
            if ck.endswith("|robot"):
                continue
            for f in tot:
                tot[f] += c[f]
            w = sum(m for m, _ in c["med"])
            med = sum(m * e for m, e in c["med"]) / w if w else None
            cells[ck] = dict(n=c["n"], fill=c["matched"] / c["n"], good=c["good"] / c["n"], bad=c["bad"] / c["n"],
                             med_cm=None if med is None else 100 * med)
        g = {k: dict(n=n, share=(v / n if n else None)) for k, (n, v) in a["guard"].items()}
        out[key] = dict(fill=tot["matched"] / max(tot["n"], 1), good=tot["good"] / max(tot["n"], 1),
                        bad=tot["bad"] / max(tot["n"], 1), cells=cells, guard=g)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--baseline", type=float, default=0.136)
    ap.add_argument("--tilt", type=float, default=30.0)
    ap.add_argument("--poses", type=int, default=40)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--quick", action="store_true", help="BASE, bin1 and d435 only")
    ap.add_argument("--dump", default=None, help="also save each binned pair of DUMP_CONDS with its truth here (learned.py reads them)")
    a = ap.parse_args()
    import depth_noise
    import mujoco
    from robot_model import D435

    t0 = time.time()
    p = P.robot_params(d435_tilt=a.tilt)
    mount = P.StereoMount() if abs(a.baseline - P.StereoMount().baseline) < 1e-6 else P.mount_for(a.baseline)   # v19's own
    m, d = P.build(p, mount, P.FULL)
    R = S.PairRenderer(m, d, BASE, seed=a.seed)
    rng = np.random.default_rng(100 + a.seed)
    poses = free_poses(m, d, a.poses, rng)
    # the D435's depth camera: its own size and field (the sim's p.d435_wh), v11's noise model
    from robot_model import d435_view
    dw, dh, _, _ = d435_view(p)
    cd = m.camera("d435_depth").id
    ren_dd = mujoco.Renderer(m, dh, dw)
    ren_dd.enable_depth_rendering()
    ren_ds = mujoco.Renderer(m, dh, dw)
    ren_ds.enable_segmentation_rendering()
    fyd = (dh / 2) / math.tan(math.radians(m.cam_fovy[cd]) / 2)
    Kd = (fyd, fyd, dw / 2 - 0.5, dh / 2 - 0.5)
    nz = replace(depth_noise.D435Noise(), z_min=D435["min_z_848"] * max(dw, dh) / 848)
    drng = np.random.default_rng(7 + a.seed)
    print(f"build + poses {time.time() - t0:.1f} s; {len(poses)} poses", flush=True)

    cl, cr = m.camera("fwd_left").id, m.camera("fwd_right").id
    b = a.baseline
    acc: dict = {}
    cov: dict = {}
    conds = ["base", "bin1", "clean", "d435"] if a.quick else \
        ["base", "clean", "bin1", "bin1_lamp", "day", "lamp", "dim", "raw", "q95", "q60", "dots", "dots_lamp",
         "drive", "drive_free", "turn", "turn_free", "d435"]
    E = BASE.exposure_s
    for k, (x, y, yaw, room) in enumerate(poses):
        tp = time.time()
        P.set_pose(m, d, x, y, yaw)
        posL, RL = d.cam_xpos[cl].copy(), d.cam_xmat[cl].reshape(3, 3).copy()
        zt1, cls1 = R.truth_full("fwd_left")
        truths = {1: (zt1, cls1), 2: S.bin_truth(zt1, cls1, 2)}
        L, Rr = R.exposure("fwd_left"), R.exposure("fwd_right")
        need_dots = any(c.startswith("dots") for c in conds)
        if need_dots:
            Ld, Rd = R.exposure("fwd_left", dots=True), R.exposure("fwd_right", dots=True)

        vox_by_cond = {}

        def run(key, left, right, binf):
            zt, cls = truths[binf]
            K = (BASE.f_px / binf, BASE.f_px / binf, zt.shape[1] / 2 - 0.5, zt.shape[0] / 2 - 0.5)
            z, _ = S.match(left, right, BASE.f_px / binf, b, MATCH[binf])
            if a.dump and key in DUMP_CONDS:
                dd = Path(a.dump)
                dd.mkdir(parents=True, exist_ok=True)
                np.savez_compressed(dd / f"{k:02d}_{key}.npz", left=left, right=right, zt=zt, cls=cls, K=np.array(K), f=BASE.f_px / binf,
                                    b=b, pos=posL, R=RL, xy=np.array((x, y)), z_sgbm=z, room=room)
            gm, vox_by_cond[key] = guard_measures(z, zt, cls, K, posL, RL, (x, y))
            add(acc, key, z, zt, cls, gm)

        def sens(lin, cfg=BASE, light=None):
            R.cfg = cfg
            out = R.sensor(lin, light)
            R.cfg = BASE
            return out

        for c in conds:
            if c == "base":
                run(c, sens(L), sens(Rr), 2)
            elif c == "clean":
                import cv2
                cl8 = lambda lin: cv2.resize(np.clip(lin ** (1 / 2.2) * 255 + 0.5, 0, 255).astype(np.uint8),  # noqa: E731
                                             BASE.out_wh, interpolation=cv2.INTER_AREA)
                run(c, cl8(L), cl8(Rr), 2)
            elif c in ("bin1", "bin1_lamp"):
                f1 = replace(BASE, bin=1)
                lt = P.LIGHT["lamp"] if c == "bin1_lamp" else None
                run(c, sens(L, f1, lt), sens(Rr, f1, lt), 1)
            elif c in ("day", "lamp", "dim"):
                run(c, sens(L, light=P.LIGHT[c]), sens(Rr, light=P.LIGHT[c]), 2)
            elif c in ("raw", "q95", "q60"):
                q = replace(BASE, jpeg_q={"raw": None, "q95": 95, "q60": 60}[c])
                run(c, sens(L, q), sens(Rr, q), 2)
            elif c in ("dots", "dots_lamp"):
                lt = P.LIGHT["lamp"] if c == "dots_lamp" else P.LIGHT["room"]
                if c == "dots_lamp":
                    Ld2, Rd2 = R.exposure("fwd_left", dots=True, light=lt), R.exposure("fwd_right", dots=True, light=lt)
                else:
                    Ld2, Rd2 = Ld, Rd
                run(c, sens(Ld2, light=lt), sens(Rd2, light=lt), 2)
            elif c.startswith(("drive", "turn")):
                v, w = (V_DRIVE, 0.0) if c.startswith("drive") else (0.0, W_TURN)

                def pose_at(t):
                    return (x + v * t * math.cos(yaw), y + v * t * math.sin(yaw), yaw + w * t)
                ts = np.linspace(-E / 2, E / 2, N_SUB)
                dt = float(rng.uniform(0, 0.5 / BASE.fps)) if c.endswith("free") else 0.0
                setp = lambda q: P.set_pose(m, d, *q)                          # noqa: E731
                Lm = R.exposure("fwd_left", [pose_at(t) for t in ts], setp)
                Rm = R.exposure("fwd_right", [pose_at(t + dt) for t in ts], setp)
                P.set_pose(m, d, x, y, yaw)                                    # the truth's pose: the left's mid-exposure
                run(c, sens(Lm), sens(Rm), 2)
            elif c == "d435":
                ren_dd.update_scene(d, camera=cd)
                zd = ren_dd.render().astype(np.float64)
                ren_ds.update_scene(d, camera=cd)
                seg = ren_ds.render()
                gid = seg[..., 0].astype(np.int64)
                gid = np.where((gid >= 0) & (seg[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM)), gid, m.ngeom)
                ztd = np.where(gid == m.ngeom, 0.0, zd).astype(np.float32)
                clsd = R.cls[gid]
                zn = depth_noise.d435(np.where(ztd > 0, zd, np.nan), Kd, fyd, D435["baseline"], drng, nz)
                zn = np.nan_to_num(zn, nan=0.0).astype(np.float32)
                gm, vox_by_cond[c] = guard_measures(zn, ztd, clsd, Kd, d.cam_xpos[cd].copy(),
                                                    d.cam_xmat[cd].reshape(3, 3).copy(), (x, y))
                add(acc, c, zn, ztd, clsd, gm)
        add_cover(cov, vox_by_cond)
        print(f"pose {k + 1}/{len(poses)} {room} ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg) {time.time() - tp:.1f} s",
              flush=True)
    OUT.mkdir(exist_ok=True)
    res = dict(baseline=b, tilt=a.tilt, poses=[list(q) for q in poses], seed=a.seed, base=str(BASE),
               match={k: str(v) for k, v in MATCH.items()}, results=summarize(acc))
    for c, bands in cov.items():
        res["results"][c]["cover"] = {k: dict(n=n, share=f / n) for k, (n, f) in bands.items()}
    path = OUT / f"accuracy_b{b:g}_t{a.tilt:g}{'_quick' if a.quick else ''}.json"
    path.write_text(json.dumps(res, indent=1))
    for key, r in res["results"].items():
        g = r["guard"]
        sh = lambda k: g.get(k, {}).get("share")                                # noqa: E731
        fmt = lambda v: "  -  " if v is None else f"{v:5.2f}"                   # noqa: E731
        cv = r.get("cover", {})
        print(f"{key:10s} fill {r['fill']:.2f} good {r['good']:.2f} bad {r['bad']:.2f} | obstacle found "
              f"{fmt(sh('obst_0.25_0.5'))} {fmt(sh('obst_0.5_1.0'))} {fmt(sh('obst_1.0_2.0'))} | phantom share "
              f"{fmt(sh('band'))} | cover {fmt(cv.get('0.25_1.0', {}).get('share'))} {fmt(cv.get('1.0_2.0', {}).get('share'))}")
    print(f"wrote {path} ({time.time() - t0:.0f} s)")


if __name__ == "__main__":
    sys.exit(main())
