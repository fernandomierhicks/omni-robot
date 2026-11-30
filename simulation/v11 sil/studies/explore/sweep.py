"""python sweep.py SEEDS 'label|args' ... : each config over seeds 0..SEEDS-1 in parallel; mean/max time, path, revisits.
Run with the sim venv (each run is explore_sim.py beside this file)."""
import re
import statistics as st
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

PY = sys.executable
SIM = str(Path(__file__).with_name("explore_sim.py"))
n = int(sys.argv[1]); cfgs = [c.split("|") for c in sys.argv[2:]]


def run(c, s):
    o = subprocess.run([PY, SIM, "--quiet", "--seed", str(s)] + c[1].split(), capture_output=True, text=True).stdout
    m = re.search(r"time (\d+) s, path (\d+) m, goals (\d+), floor ([\d.]+), revisits (\d+), goal revisits (\d+), U-turns (\d+)", o)
    return c[0], tuple(float(v) for v in m.groups()) if m else None


with ThreadPoolExecutor(8) as ex:
    res = list(ex.map(lambda cs: run(*cs), [(c, s) for c in cfgs for s in range(n)]))
for c in cfgs:
    r = [v for k, v in res if k == c[0] and v]
    T, P, G, F, R, GR, U = zip(*r)
    print(f"{c[0]:28s} n={len(r)} time {st.mean(T):5.0f} (max {max(T):4.0f})  path {st.mean(P):4.0f}  goals {st.mean(G):4.1f}  floor {st.mean(F):.3f} (min {min(F):.3f})  revisits {st.mean(R):4.1f} (max {max(R):.0f})  goal revisits {st.mean(GR):4.1f}  U-turns {st.mean(U):4.1f}")
