"""v14 stereo: score learned.py's disparities against the truth, beside SGBM on the same frames (accuracy.py's measures).

Run (sim venv): python learned_eval.py DUMP_DIR [--tag NAME]   Writes results/learned_<tag>.json
"""
import argparse
import json
from pathlib import Path

import numpy as np

import accuracy as A
import stereo as S

HERE = Path(__file__).resolve().parent


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dump")
    ap.add_argument("--tag", default=None)
    a = ap.parse_args()
    root = Path(a.dump)
    acc: dict = {}
    cov: dict = {}
    mc = A.MATCH[2]
    n = 0
    for p in sorted(root.glob("*.npz")):
        if p.stem.endswith("_raft"):
            continue
        q = p.with_name(p.stem + "_raft.npz")
        if not q.exists():
            continue
        z = np.load(p)
        r = np.load(q)
        cond = p.stem.split("_", 1)[1]
        zt, cls, K, f, b = z["zt"], z["cls"], tuple(z["K"]), float(z["f"]), float(z["b"])
        d = r["disp"]
        zr = np.where(r["valid"], f * b / np.maximum(d, 1e-6), 0.0).astype(np.float32)
        zr[zr < mc.z_min] = 0.0
        for key, zz in ((f"sgbm_{cond}", z["z_sgbm"]), (f"raft_{cond}", zr)):
            gm, vox = A.guard_measures(zz, zt, cls, K, z["pos"], z["R"], tuple(z["xy"]))
            A.add(acc, key, zz, zt, cls, gm)
            for band, (tv, fv) in vox.items():
                t = cov.setdefault(key, {}).setdefault(f"{band[0]}_{band[1]}", [0, 0])
                t[0] += int(tv.size)
                t[1] += int(fv.size)
        n += 1
    res = A.summarize(acc)
    for k, bands in cov.items():
        res[k]["cover_own_view"] = {bk: dict(n=t, share=fnd / t if t else None) for bk, (t, fnd) in bands.items()}
    out = HERE / "results" / f"learned_{a.tag or root.name}.json"
    out.write_text(json.dumps(dict(dump=str(root), frames=n, results=res), indent=1))
    fmt = lambda v: "  -  " if v is None else f"{v:5.2f}"                       # noqa: E731
    for key in sorted(res):
        r = res[key]
        g = r["guard"]
        sh = lambda k: g.get(k, {}).get("share")                                # noqa: E731
        cv = r.get("cover_own_view", {})
        print(f"{key:12s} fill {r['fill']:.2f} good {r['good']:.2f} bad {r['bad']:.2f} | obstacle found "
              f"{fmt(sh('obst_0.25_0.5'))} {fmt(sh('obst_0.5_1.0'))} {fmt(sh('obst_1.0_2.0'))} | phantom share {fmt(sh('band'))} | "
              f"cover {fmt(cv.get('0.25_1.0', {}).get('share'))} {fmt(cv.get('1.0_2.0', {}).get('share'))}")
    print(f"wrote {out} ({n} frames)")


if __name__ == "__main__":
    main()
