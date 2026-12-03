"""Load mcu_log.py CSV tables into dicts of numpy arrays (no pandas)."""
import csv
import numpy as np


def load(path):
    with open(path, newline="") as f:
        r = csv.reader(f)
        head = next(r)
        rows = list(r)
    out = {}
    for j, h in enumerate(head):
        col = [row[j] if j < len(row) else "" for row in rows]
        try:
            out[h] = np.array([float(v) if v != "" else np.nan for v in col])
        except ValueError:
            out[h] = np.array(col, dtype=object)
    return out
