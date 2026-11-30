"""A run's limit cycles (the robot driving back and forth in place): 15 s windows where it drove > 6 m inside a box
under 1.3 m. python limit_cycles.py RUN_DIR ... (ex12: the follower on a folded racing line, 45 s; Nov 28)"""
import csv, sys
import numpy as np
for d in sys.argv[1:]:
    rows = [r for r in csv.DictReader(open(d + "/log.csv", encoding="utf-8")) if r["mission"] == "EXPLORE"]
    t = np.array([float(r["t"]) for r in rows]); xy = np.array([[float(r["tx"]), float(r["ty"])] for r in rows])
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
    out = []; k = 0
    while k < len(t):
        j = np.searchsorted(t, t[k] + 15)
        if j >= len(t): break
        box = np.ptp(xy[k:j], axis=0).max()
        if s[j] - s[k] > 6 and box < 1.3:
            out.append((round(t[k]), round(box, 2), round(s[j] - s[k], 1), xy[k].round(1).tolist())); k = j
        else:
            k += 20
    print(d, out)
