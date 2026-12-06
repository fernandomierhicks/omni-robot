"""Read the robot's trip log (omni_console/trip_log.py: what it did once a second, always, without ● Rec).
Fetch it first: bash ros/tools/rec_fetch.sh trip (to C:/Users/ferna/robot_data/triplog). Sim venv:

  python ros/tools/trip_log.py                               the files: when each covers, samples, events, distance
  python ros/tools/trip_log.py show "2026-12-05 14:00" 20m   a table from then for 20 min (s / m / h), with the events
  python ros/tools/trip_log.py show today                    all of today (also: yesterday, last 30m, a date)
  python ros/tools/trip_log.py events [WHEN [SPAN]]          only the events (warnings, faults, messages)
  python ros/tools/trip_log.py csv WHEN SPAN out.csv         flattened, one row a second, for a spreadsheet
  python ros/tools/trip_log.py plot WHEN SPAN [out.png]      speed, pack, motor temperatures, CPU against time

--dir DIR reads another folder (default C:/Users/ferna/robot_data/triplog, or $OMNI_TRIP_DEST). A line names the
recording (rec) or black box dump running then: fetch those for the full rate (rec_fetch.sh fetch NAME / faults).
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import re
import sys
import time
from datetime import datetime, timedelta
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "omni_console"))
from omni_console.trip_log import read  # noqa: E402

DIR = os.environ.get("OMNI_TRIP_DEST", "C:/Users/ferna/robot_data/triplog")


def files(d: Path) -> list:
    return sorted(d.glob("*.jsonl.gz"))


def file_start(p: Path) -> float:
    m = re.match(r"(\d{4}-\d{2}-\d{2}_\d{6})", p.name)
    return time.mktime(time.strptime(m.group(1), "%Y-%m-%d_%H%M%S")) if m else 0.0


def span_s(text: str) -> float:
    m = re.fullmatch(r"(\d+(?:\.\d+)?)([smh]?)", text.strip())
    if not m:
        raise SystemExit(f"a span like 90s, 20m or 2h, not {text!r}")
    return float(m.group(1)) * {"": 1, "s": 1, "m": 60, "h": 3600}[m.group(2)]


def window(when: str | None, span: str | None) -> tuple:
    """(t0, t1) unix s from WHEN [SPAN]: a date / date time, today, yesterday, 'last 30m'."""
    now = datetime.now()
    if not when:
        return -math.inf, math.inf
    w = when.strip().lower()
    if w.startswith("last"):
        return time.time() - span_s(w.split(None, 1)[1] if " " in w else (span or "1h")), math.inf
    if w in ("today", "yesterday"):
        d0 = datetime(now.year, now.month, now.day) - timedelta(days=w == "yesterday")
        return d0.timestamp(), (d0 + timedelta(days=1)).timestamp()
    for fmt in ("%Y-%m-%d %H:%M:%S", "%Y-%m-%d %H:%M", "%Y-%m-%d", "%H:%M:%S", "%H:%M"):
        try:
            t = datetime.strptime(when.strip(), fmt)
        except ValueError:
            continue
        if fmt.startswith("%H"):
            t = t.replace(year=now.year, month=now.month, day=now.day)
        t0 = t.timestamp()
        if span:
            return t0, t0 + span_s(span)
        return t0, t0 + (86400 if fmt == "%Y-%m-%d" else 3600)
    raise SystemExit(f"WHEN: 'YYYY-MM-DD HH:MM', 'HH:MM', today, yesterday or 'last 30m', not {when!r}")


def records(d: Path, t0: float, t1: float) -> list:
    out = []
    fs = files(d)
    for i, p in enumerate(fs):
        a = file_start(p)
        b = file_start(fs[i + 1]) if i + 1 < len(fs) else math.inf
        if b < t0 - 60 or a > t1:
            continue
        out += [r for r in read(p) if t0 <= r.get("t", 0) <= t1]
    return sorted(out, key=lambda r: r.get("t", 0))


def hms(t: float) -> str:
    return time.strftime("%H:%M:%S", time.localtime(t))


def fmt(v, n=2):
    return "-" if v is None else (f"{v:.{n}f}" if isinstance(v, float) else str(v))


def speed(m: dict):
    if not m or m.get("vx") is None:
        return None
    return math.hypot(m.get("vx") or 0.0, m.get("vy") or 0.0)


def cmd_list(d: Path):
    fs = files(d)
    if not fs:
        print(f"no trip log in {d} (fetch it: bash ros/tools/rec_fetch.sh trip)")
        return
    total = 0
    for p in fs:
        recs = read(p)
        ss = [r for r in recs if r.get("type") == "s"]
        ev = [r for r in recs if r.get("type") == "event"]
        dist, last, moving = 0.0, None, 0
        for r in ss:
            pose = r.get("pose")
            if pose and pose[1] is not None:
                if last is not None and last[0] == pose[0]:
                    step = math.hypot(pose[1] - last[1], pose[2] - last[2])
                    dist += step if step < 5.0 else 0.0
                last = pose
            if (speed(r.get("mcu")) or 0.0) > 0.05:
                moving += 1
        missions = sorted({r.get("mission") for r in ss if r.get("mission") not in (None, "IDLE")})
        recs_ = sorted({r["rec"] for r in ss if r.get("rec")})
        warn = sum(1 for e in ev if e.get("level") in ("warn", "error"))
        span = f"{hms(ss[0]['t'])}-{hms(ss[-1]['t'])}" if ss else "-"
        total += p.stat().st_size
        print(f"{p.name:32s} {p.stat().st_size / 1e3:7.0f} kB  {span:17s} {len(ss):5d} s  moving {moving:4d} s  "
              f"{dist:6.1f} m  {len(ev):3d} events ({warn} warn/err)"
              + (f"  {', '.join(missions)}" if missions else "") + (f"  rec: {', '.join(recs_)}" if recs_ else ""))
    print(f"{len(fs)} files, {total / 1e6:.1f} MB in {d}")


def cmd_show(d: Path, t0, t1, events_only=False):
    rs = records(d, t0, t1)
    if not rs:
        print("nothing in that window")
        return
    if not events_only:
        print(f"{'time':8s} {'mission':9s} {'who':6s} {'spd':6s} {'v':5s} {'x':7s} {'y':7s} {'yaw':6s} {'V':6s} "
              f"{'%':4s} {'mcu':10s} {'guard':8s} {'loc':9s} {'load':5s} notes")
    for r in rs:
        if r.get("type") == "event":
            print(f"{hms(r['t'])} ** {r.get('level', '').upper()} [{r.get('source', '')}] {r.get('text', '')}")
            continue
        if r.get("type") == "start":
            print(f"{hms(r['t'])} -- started: {r.get('source')} on {r.get('host')}, map {r.get('map')}, "
                  f"firmware {(r.get('firmware') or {}).get('build')}")
            continue
        if r.get("type") == "header":
            fw = r.get("firmware") or {}
            sw = r.get("software") or {}
            print(f"{hms(r['t'])} -- " + ", ".join(
                x for x in ((f"map {r['map']}" if "map" in r else ""), (f"firmware {fw.get('build')}" if fw else ""),
                            (f"software {sw.get('commit') or sw.get('git') or ''}".strip() if sw else "")) if x))
            continue
        if events_only:
            continue
        m = r.get("mcu") or {}
        p = r.get("pose") or [None, None, None, None]
        notes = []
        if m.get("faults"):
            notes.append("faults " + ",".join(m["faults"]))
        if r.get("rec"):
            notes.append(f"rec {r['rec']}")
        if (r.get("link") or {}).get("blackbox"):
            notes.append(r["link"]["blackbox"])
        if r.get("stuck"):
            notes.append("stuck")
        if r.get("lost"):
            notes.append("lost")
        if r.get("task"):
            notes.append(str(r["task"])[:40])
        print(f"{hms(r['t'])} {str(r.get('mission') or '-')[:9]:9s} {str(r.get('who') or '-')[:6]:6s} "
              f"{str(r.get('speed') or '-')[:6]:6s} {fmt(speed(m)):5s} {fmt(p[1]):7s} {fmt(p[2]):7s} {fmt(p[3]):6s} "
              f"{fmt(m.get('v_bus')):6s} {fmt(m.get('battery_pct')):4s} {str(m.get('mode') or '-')[:10]:10s} "
              f"{str((r.get('guard') or {}).get('status') or '-')[:8]:8s} "
              f"{str((r.get('loc') or {}).get('level') or '-')[:9]:9s} {fmt((r.get('sys') or {}).get('load'), 1):5s} "
              + "; ".join(notes))


def flat(r: dict, prefix="") -> dict:
    out = {}
    for k, v in r.items():
        key = f"{prefix}{k}"
        if isinstance(v, dict):
            out.update(flat(v, key + "."))
        elif isinstance(v, list) and k == "pose":
            for name, x in zip(("frame", "x", "y", "yaw"), v):
                out[f"pose.{name}"] = x
        elif isinstance(v, list) and all(not isinstance(x, (dict, list)) for x in v):
            if k in ("faults", "ch"):
                out[key] = " ".join(str(x) for x in v)
            else:
                for i, x in enumerate(v):
                    out[f"{key}.{i}"] = x
        else:
            out[key] = v
    return out


def cmd_csv(d: Path, t0, t1, path: str):
    rows = [flat(r) for r in records(d, t0, t1) if r.get("type") == "s"]
    if not rows:
        print("nothing in that window")
        return
    cols = []
    for r in rows:
        cols += [k for k in r if k not in cols]
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["time"] + cols)
        w.writeheader()
        for r in rows:
            w.writerow(dict(r, time=time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(r["t"]))))
    print(f"{len(rows)} rows, {len(cols)} columns -> {path}")


def cmd_plot(d: Path, t0, t1, out: str | None):
    import matplotlib
    if out:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rs = records(d, t0, t1)
    ss = [r for r in rs if r.get("type") == "s"]
    if not ss:
        print("nothing in that window")
        return
    t = [datetime.fromtimestamp(r["t"]) for r in ss]
    fig, ax = plt.subplots(4, 1, sharex=True, figsize=(12, 9))
    ax[0].plot(t, [speed(r.get("mcu")) for r in ss], label="measured speed (m/s)")
    ax[0].plot(t, [abs((r.get("mcu") or {}).get("wz") or 0.0) for r in ss], label="|turn| (rad/s)", alpha=0.6)
    ax[1].plot(t, [(r.get("mcu") or {}).get("v_bus") for r in ss], label="pack (V)")
    temps = [r.get("motor_temp") or [] for r in ss]
    for i in range(max((len(x) for x in temps), default=0)):
        ax[2].plot(t, [x[i] if len(x) > i else None for x in temps], label=f"motor {i} (C)")
    ax[3].plot(t, [(r.get("sys") or {}).get("load") for r in ss], label="load average")
    ax[3].plot(t, [(r.get("sys") or {}).get("temp_c") for r in ss], label="CPU (C)")
    for e in (r for r in rs if r.get("type") == "event" and r.get("level") in ("warn", "error")):
        for a in ax:
            a.axvline(datetime.fromtimestamp(e["t"]), color="red" if e["level"] == "error" else "orange", lw=0.6)
    for a in ax:
        a.legend(loc="upper left", fontsize=8)
        a.grid(alpha=0.3)
    fig.suptitle(f"trip log {t[0]:%Y-%m-%d %H:%M:%S} to {t[-1]:%H:%M:%S} (red / orange: errors / warnings)")
    fig.tight_layout()
    if out:
        fig.savefig(out, dpi=110)
        print(f"-> {out}")
    else:
        plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dir", default=DIR)
    ap.add_argument("cmd", nargs="?", default="list", choices=("list", "show", "events", "csv", "plot"))
    ap.add_argument("args", nargs="*")
    a = ap.parse_args()
    d = Path(a.dir)
    rest = list(a.args)
    if a.cmd == "list":
        return cmd_list(d)
    out = None
    if a.cmd in ("csv", "plot") and rest and re.search(r"\.(csv|png|svg|pdf)$", rest[-1]):
        out = rest.pop()
    t0, t1 = window(rest[0] if rest else None, rest[1] if len(rest) > 1 else None)
    if a.cmd == "show":
        cmd_show(d, t0, t1)
    elif a.cmd == "events":
        cmd_show(d, t0, t1, events_only=True)
    elif a.cmd == "csv":
        if not out:
            raise SystemExit("csv WHEN SPAN out.csv")
        cmd_csv(d, t0, t1, out)
    else:
        cmd_plot(d, t0, t1, out)


if __name__ == "__main__":
    main()
