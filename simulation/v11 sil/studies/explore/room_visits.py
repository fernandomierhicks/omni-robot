"""How many times an Explore run entered each room (home.places.json rooms, the map frame = the spawn's), its standing
time by cause, and its time. python room_visits.py NSP_DIR ..."""
import csv, json, sys
from pathlib import Path
import numpy as np
from matplotlib.path import Path as MPath

rooms = json.load(open(Path(__file__).resolve().parents[4] / "ros/maps/home.places.json"))["rooms"]
polys = {k: MPath(np.array(v)) for k, v in rooms.items()}
for d in sys.argv[1:]:
    rows = list(csv.DictReader(open(d + "/log.csv", encoding="utf-8")))
    rows = [r for r in rows if r["mission"] == "EXPLORE"]
    t = np.array([float(r["t"]) for r in rows])
    xy = np.array([[float(r["tx"]), float(r["ty"])] for r in rows])
    v = np.array([float(r["v"]) for r in rows]); nav = np.array([float(r["c_nav"]) for r in rows])
    room = []
    for p in xy:
        hit = [k for k, P in polys.items() if P.contains_point(p)]
        room.append(hit[0] if hit else None)
    segs = []                                          # (room, t0, t1), dropping passes under 1.5 s
    for k, rm in enumerate(room):
        if rm is None:
            continue
        if segs and segs[-1][0] == rm:
            segs[-1][2] = t[k]
        else:
            segs.append([rm, t[k], t[k]])
    segs = [s for s in segs if s[2] - s[1] >= 1.5]
    merged = []
    for s in segs:
        if merged and merged[-1][0] == s[0]:
            merged[-1][2] = s[2]
        else:
            merged.append(list(s))
    entries = {}
    for s in merged:
        entries[s[0]] = entries.get(s[0], 0) + 1
    revisits = sum(n - 1 for n in entries.values())
    path = float(np.sum(np.hypot(*np.diff(xy, axis=0).T)))
    st = v < 0.1
    print(f"== {d}: explore {t[-1] - t[0]:.0f} s, path {path:.0f} m, standing {st.sum() * 0.05:.0f} s "
          f"(nothing commanded {np.sum(st & (nav < 0.05)) * 0.05:.0f} s)")
    print(f"   room entries {sum(entries.values())}, revisits {revisits}: "
          + ", ".join(f"{k} x{n}" for k, n in sorted(entries.items(), key=lambda z: -z[1]) if n > 1))
    print("   order:", " > ".join(s[0] for s in merged))
