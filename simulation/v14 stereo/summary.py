"""v14 stereo: markdown tables of the results (hazards_*_clr.json, accuracy_*.json, learned_*.json) for the README.

Run: python summary.py
"""
import json
from pathlib import Path

R = Path(__file__).resolve().parent / "results"
HZ = ("sofa", "table", "bed", "console", "shoe", "wall")
CFG = ("lidar", "d435_30", "stereo", "stereo_d435", "d435_25", "d435_20", "d435_10", "d435_0")


def hazards():
    rows = {}
    for f in sorted(R.glob("hazards_*_t*_clr.json")):
        d = json.loads(f.read_text())
        for r in d["rows"]:
            rows.setdefault((r["hazard"], r["config"]), []).append(r)
    print("| config | " + " | ".join(HZ) + " |")
    print("|---|" + "---|" * len(HZ))
    for c in CFG:
        cells = []
        for h in HZ:
            rs = rows.get((h, c))
            if not rs:
                cells.append("–")
                continue
            hits = [r for r in rs if r["hit_speed"] is not None]
            ok = [r for r in rs if r["hit_speed"] is None]
            s = []
            if hits:
                s.append(f"**{len(hits)}/{len(rs)} hit** (≤ {max(r['hit_speed'] for r in hits):.1f} m/s)")
            if ok:
                cl = [100 * r["clearance"] for r in ok]
                s.append(f"{len(ok)} stop {min(cl):.0f}–{max(cl):.0f} cm")
            cells.append(", ".join(s))
        print(f"| {c} | " + " | ".join(cells) + " |")
    print()
    print("By heading (all hazards, speeds 0.5-2 m/s): hits / runs, and the smallest clearance of the stops (cm)")
    for c in CFG:
        out = []
        for hd in (0.0, 40.0):
            rs = [r for (h, cc), v in rows.items() if cc == c for r in v if r["heading"] == hd]
            if not rs:
                continue
            hits = sum(r["hit_speed"] is not None for r in rs)
            ok = [100 * r["clearance"] for r in rs if r["hit_speed"] is None]
            early = [r["stopped_at"] for r in rs if r["hit_speed"] is None]
            out.append(f"heading {hd:.0f}: {hits}/{len(rs)} hit, min clear {min(ok):.1f}, stops {min(early):.2f}-{max(early):.2f} m"
                       if ok else f"heading {hd:.0f}: {hits}/{len(rs)} hit")
        print(f"  {c:12s} " + " | ".join(out))


def accuracy():
    print()
    print("| file | condition | fill | good | bad | found 0.25-0.5 | 0.5-1 | 1-2 m | phantom | cover 0.25-1 | 1-2 |")
    print("|---|---|---|---|---|---|---|---|---|---|---|")
    for f in sorted(R.glob("accuracy_*.json")) + sorted(R.glob("learned_*.json")):
        if "try" in f.stem:
            continue
        d = json.loads(f.read_text())
        for k, r in d["results"].items():
            g = r["guard"]
            sh = lambda key: g.get(key, {}).get("share")                         # noqa: E731
            cv = r.get("cover", r.get("cover_own_view", {}))
            fm = lambda v: "–" if v is None else f"{v:.2f}"                     # noqa: E731
            print(f"| {f.stem} | {k} | {r['fill']:.2f} | {r['good']:.2f} | {r['bad']:.2f} | {fm(sh('obst_0.25_0.5'))} | "
                  f"{fm(sh('obst_0.5_1.0'))} | {fm(sh('obst_1.0_2.0'))} | {fm(sh('band'))} | "
                  f"{fm(cv.get('0.25_1.0', {}).get('share'))} | {fm(cv.get('1.0_2.0', {}).get('share'))} |")


if __name__ == "__main__":
    hazards()
    accuracy()
