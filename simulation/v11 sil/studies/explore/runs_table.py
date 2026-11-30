"""One line per Explore run: explore + home time, whether it got home, path, standing, goal revisits, room revisits
(entries), floor share, walls within 10 cm, pose error p95, time stuck in limit cycles. Markdown with --md.
python runs_table.py RUN_DIR ... [--md]"""
import csv
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
md = "--md" in sys.argv
dirs = [d for d in sys.argv[1:] if d != "--md"]
if md:
    print("| Run | Explore + home | Home | Path | Standing | U-turns | Goal revisits | Room revisits | Floor / walls / pose p95 |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- | --- |")
for d in dirs:
    R = Path(d)
    s = json.load(open(R / "summary.json"))
    rows = [r for r in csv.DictReader(open(R / "log.csv", encoding="utf-8")) if r["mission"] == "EXPLORE"]
    t = np.array([float(r["t"]) for r in rows])
    xy = np.array([[float(r["tx"]), float(r["ty"])] for r in rows])
    v = np.array([float(r["v"]) for r in rows])
    path = float(np.sum(np.hypot(*np.diff(xy, axis=0).T)))
    stand = float(np.sum(v < 0.1) * 0.05)
    home = "back at the start" in s.get("explore_end", "")
    rv = subprocess.run([sys.executable, str(HERE / "room_visits.py"), str(R)], capture_output=True, text=True).stdout
    gv = subprocess.run([sys.executable, str(HERE / "goals.py"), str(R), "-q"], capture_output=True, text=True).stdout
    import re
    m = re.search(r"room entries (\d+), revisits (\d+)", rv)
    g = re.search(r"goal revisits (\d+)", gv)
    ent, rev = (m.group(1), m.group(2)) if m else ("?", "?")
    grev = g.group(1) if g else "?"
    mp, pe = s["map"], s["pose_err"]
    sys.path.insert(0, str(HERE))
    from goals import reversals
    ut = reversals(xy)
    if md:
        print(f"| {R.name} | {t[-1] - t[0]:.0f} s | {'yes' if home else 'no'} | {path:.0f} m | {stand:.0f} s | {ut} | {grev} | "
              f"{rev} of {ent} | {100 * mp['known_floor']:.1f}% / {100 * mp['walls_within_10cm']:.1f}% / {pe['p95']:.2f} m |")
    else:
        print(f"{R.name:6s} {t[-1] - t[0]:5.0f} s  home {'yes' if home else 'no ':3s}  path {path:4.0f} m  standing "
              f"{stand:3.0f} s  U-turns {ut:2d}  goal revisits {grev:>2s}  room revisits {rev:>2s}/{ent:>2s}  floor {mp['known_floor']:.3f}  "
              f"walls {mp['walls_within_10cm']:.3f}  pose p95 {pe['p95']:.2f}")
