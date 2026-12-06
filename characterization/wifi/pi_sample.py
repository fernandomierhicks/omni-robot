"""The robot computer's load and radio, one JSON row a second, beside any offload test (README.md). Standard library only.

  python3 pi_sample.py OUT.jsonl [--seconds 120] [--period 1] [--top 8] [--iface wlan0]

A row: busy % (all cores and each), load average, iowait, the busiest processes (% of one core, name, pid), the radio
(level dBm from /proc/net/wireless; tx/rx bit rate from `iw` if installed), wlan bytes in and out a second, tx retries
and failures (iw station dump), the SoC temperature. At the end a digest row {"summary": ...}: means and p95s, and each
process's mean share. recorder.py's ProcSampler is the console's own; this one has no omni imports, so it runs
anywhere on the Pi.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import statistics as st
import subprocess
import time

HZ = os.sysconf("SC_CLK_TCK")


def cpu_times():
    rows = {}
    for line in open("/proc/stat"):
        if line.startswith("cpu"):
            f = line.split()
            v = list(map(int, f[1:9]))
            idle = v[3] + v[4]
            rows[f[0]] = (sum(v), idle, v[4])
    return rows


def procs():
    out = {}
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            raw = open(f"/proc/{d}/stat").read()
            name = raw[raw.index("(") + 1:raw.rindex(")")]
            f = raw[raw.rindex(")") + 2:].split()
            out[int(d)] = (name, int(f[11]) + int(f[12]))
        except (OSError, ValueError, IndexError):
            pass
    return out


def cmdline(pid: int) -> str:
    try:
        parts = open(f"/proc/{pid}/cmdline", "rb").read().split(b"\0")
        for p in parts:                                   # a python node: its script or module, not "python3"
            s = p.decode(errors="replace")
            if s.endswith(".py") or "/lib/" in s and "/" in s:
                return os.path.basename(s)
        return os.path.basename(parts[0].decode(errors="replace"))
    except OSError:
        return "?"


def iface_bytes(iface: str):
    try:
        b = "/sys/class/net/" + iface + "/statistics/"
        return int(open(b + "rx_bytes").read()), int(open(b + "tx_bytes").read())
    except OSError:
        return None


def radio(iface: str) -> dict:
    r = {}
    try:
        for line in open("/proc/net/wireless"):
            if line.strip().startswith(iface + ":"):
                r["level_dbm"] = int(float(line.split()[3]))
    except (OSError, ValueError, IndexError):
        pass
    try:
        link = subprocess.run(["iw", "dev", iface, "link"], capture_output=True, text=True, timeout=2).stdout
        for key, pat in (("tx_mbps", r"tx bitrate:\s*([\d.]+)"), ("rx_mbps", r"rx bitrate:\s*([\d.]+)"),
                         ("freq_mhz", r"freq:\s*([\d.]+)")):
            m = re.search(pat, link)
            if m:
                r[key] = float(m.group(1))
        m = re.search(r"Connected to ([0-9a-f:]{17})", link)
        if m:
            r["bssid"] = m.group(1)                      # the access point: a change mid-run is a roam
        dump = subprocess.run(["iw", "dev", iface, "station", "dump"], capture_output=True, text=True,
                              timeout=2).stdout
        for key, pat in (("tx_retries", r"tx retries:\s*(\d+)"), ("tx_failed", r"tx failed:\s*(\d+)")):
            m = re.search(pat, dump)
            if m:
                r[key] = int(m.group(1))
    except (OSError, subprocess.SubprocessError):
        pass
    return r


def temp_c():
    try:
        return round(int(open("/sys/class/thermal/thermal_zone0/temp").read()) / 1000, 1)
    except (OSError, ValueError):
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("out")
    ap.add_argument("--seconds", type=float, default=120)
    ap.add_argument("--period", type=float, default=1.0)
    ap.add_argument("--top", type=int, default=8)
    ap.add_argument("--iface", default="wlan0")
    a = ap.parse_args()
    names = {}
    c0, p0, b0, r0 = cpu_times(), procs(), iface_bytes(a.iface), radio(a.iface)
    t_prev, t_end = time.monotonic(), time.monotonic() + a.seconds
    rows, share = [], {}
    with open(a.out, "w") as f:
      try:
        while time.monotonic() < t_end:
            time.sleep(a.period)
            c1, p1, b1, r1 = cpu_times(), procs(), iface_bytes(a.iface), radio(a.iface)
            t = time.monotonic()
            dt = t - t_prev
            busy = {k: round(100 * (1 - (c1[k][1] - c0[k][1]) / max(1, c1[k][0] - c0[k][0])), 1) for k in c1}
            iowait = round(100 * (c1["cpu"][2] - c0["cpu"][2]) / max(1, c1["cpu"][0] - c0["cpu"][0]), 1)
            top = []
            for pid, (name, ticks) in p1.items():
                if pid in p0 and p0[pid][0] == name:
                    pct = 100 * (ticks - p0[pid][1]) / HZ / dt
                    if pct > 0.5:
                        if pid not in names:
                            names[pid] = cmdline(pid) if name.startswith("python") else name
                        top.append((round(pct, 1), names[pid], pid))
            top.sort(reverse=True)
            for pct, name, _ in top:
                share[name] = share.get(name, 0.0) + pct
            row = {"t": round(time.time(), 2), "busy": busy["cpu"],
                   "cores": [busy[k] for k in sorted(busy) if k != "cpu"], "iowait": iowait,
                   "load1": float(open("/proc/loadavg").read().split()[0]), "top": top[:a.top], "temp_c": temp_c(),
                   **r1}
            if b0 and b1:
                row["rx_kBps"] = round((b1[0] - b0[0]) / 1024 / dt, 1)
                row["tx_kBps"] = round((b1[1] - b0[1]) / 1024 / dt, 1)
            for k in ("tx_retries", "tx_failed"):
                if k in r1 and k in r0:
                    row[k + "_per_s"] = round((r1[k] - r0[k]) / dt, 1)
            f.write(json.dumps(row) + "\n")
            f.flush()
            rows.append(row)
            c0, p0, b0, r0, t_prev = c1, p1, b1, r1, t
      except KeyboardInterrupt:                           # pi_bg.sh stop: still write the digest
        pass
      if rows:
            def m(k):
                v = [r[k] for r in rows if r.get(k) is not None]
                return {"mean": round(st.fmean(v), 2), "p95": sorted(v)[int(0.95 * (len(v) - 1))]} if v else None
            n = len(rows)
            summ = {"rows": n, "busy": m("busy"), "load1": m("load1"), "iowait": m("iowait"),
                    "level_dbm": m("level_dbm"), "tx_mbps": m("tx_mbps"), "rx_kBps": m("rx_kBps"),
                    "tx_kBps": m("tx_kBps"), "tx_retries_per_s": m("tx_retries_per_s"),
                    "bssids": sorted({r["bssid"] for r in rows if "bssid" in r}),
                    "procs_pct_core": dict(sorted(((k, round(v / n, 1)) for k, v in share.items()),
                                                  key=lambda kv: -kv[1])[:15])}
            f.write(json.dumps({"summary": summ}) + "\n")
            print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
