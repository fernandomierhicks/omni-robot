"""Rerun omni_arm.grip_fit on a recorded `arm-pen gripcal` session (Windows or WSL, no ROS), and draw each pose:
the depth (grey by range), the depth's points the fit took as the hand (yellow), the arm's model where the config's
camera puts it (red) and where the fitted camera puts it (green).

    python gripfit.py ~/omni_data/pen/gripcal_<stamp> [--png DIR] [--shift-only] [--cube]
"""

from __future__ import annotations

import argparse
import json
import struct
import sys
import zlib
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "ros" / "src" / "omni_arm"))

from omni_arm import grip_fit as gf  # noqa: E402
from omni_arm.kinematics import ArmConfig, ArmKinematics  # noqa: E402
from omni_arm.pick import TidyTask  # noqa: E402

MESH = HERE.parents[1] / "ros" / "src" / "omni_console" / "web" / "models" / "so101.json"
NEAR_M = 0.11


def png(path: Path, img: np.ndarray):
    h, w = img.shape[:2]
    raw = b"".join(b"\x00" + img[r].tobytes() for r in range(h))
    chunk = lambda t, d: struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                     + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def project(Pc, K, w, h):
    fx, fy, cx, cy = K
    ok = Pc[:, 2] > 0.02
    u = np.round(fx * Pc[ok, 0] / Pc[ok, 2] + cx).astype(int)
    v = np.round(fy * Pc[ok, 1] / Pc[ok, 2] + cy).astype(int)
    m = (u >= 0) & (u < w) & (v >= 0) & (v < h)
    return u[m], v[m]


def load(d: Path):
    kin = ArmKinematics(ArmConfig(d / "config.json"))
    T = TidyTask(kin).T_base_cam
    poses = []
    for f in sorted(d.glob("pose_*.npz")):
        z = np.load(f)
        poses.append(dict(name=f.stem, depth=z["depth"].astype(float), K=tuple(z["K"]), q=z["q"], tool=z["tool"]))
    return kin, T, poses


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("dir")
    ap.add_argument("--png", default=None, help="write each pose's picture here")
    ap.add_argument("--shift-only", action="store_true")
    ap.add_argument("--cube", action="store_true", help="the session held the tag cube (gripcal --cube)")
    a = ap.parse_args()
    d = Path(a.dir).expanduser()
    kin, T, poses = load(d)
    mesh = gf.load_mesh(MESH)
    if a.cube:
        sys.path.insert(0, str(HERE))
        import tagcal as tc
        block0, _ = tc.load_cube()
        box = gf.cube_points()

        def model(q):
            return gf.to_base(box, kin.fk(q)["arm_gripper"] @ block0)
    else:
        def model(q):
            return gf.model_points(mesh, kin.fk(q))
    samples, rows = [], []
    view = None
    for p in poses:
        M = model(p["q"])
        P = gf.depth_points(p["depth"], p["K"])
        view = (p["K"], p["depth"].shape[1], p["depth"].shape[0], NEAR_M)
        one = gf.fit([(P, M)], T, rotation=False, view=view)
        rows.append((p, M, P, one))
        samples.append((P, M))
        s = one["poses"][0]["seen_mm"] if one.get("ok") else None
        print(f"{p['name']} tool {np.round(p['tool'], 3).tolist()}: seen {s} mm, {one['poses'][0]['n'] if one.get('ok') else 0} "
              f"points, rms {one.get('before_mm')} -> {one.get('after_mm')}")
    seen = np.array([r[3]["poses"][0]["seen_mm"] for r in rows if r[3].get("ok")])
    print(f"each pose alone: mean {seen.mean(0).round(1).tolist()} mm, sd {seen.std(0).round(1).tolist()}, "
          f"median {np.median(seen, 0).round(1).tolist()}")
    res = gf.fit(samples, T, rotation=not a.shift_only, view=view)
    print(gf.describe(res))
    D = np.asarray(res["D"]) if res.get("ok") else np.eye(4)
    if a.png:
        out = Path(a.png)
        out.mkdir(parents=True, exist_ok=True)
        for p, M, P, one in rows:
            z = p["depth"]
            h, w = z.shape
            g = np.clip(255 - (z - 0.1) / 0.5 * 255, 40, 255).astype(np.uint8)
            img = np.stack([g, g, g], -1)
            img[z <= 0] = 0
            Pa = gf.arm_points(P, M, T, gf.GATE[0])
            u, v = project(Pa, p["K"], w, h)
            img[v, u] = (255, 220, 0)
            for Tc, col in ((T, (255, 60, 60)), (T @ D, (60, 255, 90))):
                V = gf.visible(M, Tc, view=view)
                u, v = project(gf.to_base(V, np.linalg.inv(Tc)), p["K"], w, h)
                img[v, u] = col
            big = np.repeat(np.repeat(img, 2, 0), 2, 1)
            png(out / f"{p['name']}.png", big)
        print(f"pictures: {out}")
    (d / "refit.json").write_text(json.dumps(dict(fit=res), indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
