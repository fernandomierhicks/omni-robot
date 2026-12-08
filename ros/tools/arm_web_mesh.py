"""The SO-101's detailed model for the console's Arm page: cad/v17's official parts, per kinematic body, decimated.

Reads cad/v17/reference/so101_links.json (every official part placed on the planner's bodies: arm_base ..
arm_gripper, arm_jaw; the same body frames as omni_arm's kinematics, which the page's fk() follows) and the parts'
triangles (reference/fov_meshes/<product>.npz, mm, part frame). Each part goes into its body's frame, is decimated
by vertex clustering (a grid of --cell mm: the vertices in one cell merge, triangles that collapse are dropped) and
grouped by body and colour (the STS3215 servos dark, the printed parts white: the arm's colours, cad/v16
palette.py). Writes ros/src/omni_console/web/models/so101.json: per group the body, an RGB colour and an indexed
mesh (vertices int16 in units of 0.02 mm in the body frame, triangle indices uint32; both base64, little endian).
The page draws it with WebGL (armview.js); without the file it draws the capsules.

    C:\\Users\\ferna\\.venvs\\omni-robot-sim\\Scripts\\python.exe ros/tools/arm_web_mesh.py [--cell 1.2]

Rerun when the arm's parts or so101_links.json change (it's a drawing only: the planner's capsules decide).
"""

from __future__ import annotations

import argparse
import base64
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
REF = ROOT / "cad" / "v17" / "reference"
OUT = ROOT / "ros" / "src" / "omni_console" / "web" / "models" / "so101.json"
UNIT = 0.02                      # mm per int16 step: +-655 mm in a body's frame
SERVO = [0.17, 0.17, 0.18]       # the STS3215s (near black)
PRINTED = [0.92, 0.92, 0.90]     # the printed parts (the arm's white)


def cluster(tri: np.ndarray, cell: float) -> tuple[np.ndarray, np.ndarray]:
    """Vertex clustering: (vertices (n, 3), triangles (m, 3) indices)."""
    v = tri.reshape(-1, 3).astype(np.float64)
    key = np.floor(v / cell).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.reshape(-1)
    n = inv.max() + 1
    acc = np.zeros((n, 3))
    np.add.at(acc, inv, v)
    cnt = np.bincount(inv, minlength=n)[:, None]
    verts = acc / cnt
    f = inv.reshape(-1, 3)
    keep = (f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])
    f = f[keep]
    f = np.unique(np.sort(f, axis=1), axis=0, return_index=True)[1]
    f = inv.reshape(-1, 3)[keep][np.sort(f)]       # one of each triangle, its winding kept
    used, f = np.unique(f, return_inverse=True)
    return verts[used], f.reshape(-1, 3)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cell", type=float, default=1.2, help="mm: the clustering grid (larger: fewer triangles)")
    a = ap.parse_args()
    groups: dict[tuple[str, str], list] = {}
    n_in = n_out = 0
    for bd in json.loads((REF / "so101_links.json").read_text()):
        Fi = np.linalg.inv(np.array(bd["frame"], float))
        for p in bd["parts"]:
            tri = np.load(REF / "fov_meshes" / f"{p['product']}.npz")["tri"].astype(np.float64)
            n_in += len(tri)
            M = Fi @ np.array(p["matrix"], float)                       # part -> body (mm)
            v = tri.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3]
            verts, faces = cluster(v.reshape(-1, 3, 3), a.cell)
            kind = "servo" if "STS3215" in p["product"] else "printed"
            groups.setdefault((bd["body"], kind), []).append((verts, faces))
    out = []
    for (body, kind), parts in groups.items():
        V, F, off = [], [], 0
        for verts, faces in parts:
            V.append(verts)
            F.append(faces + off)
            off += len(verts)
        V, F = np.vstack(V), np.vstack(F)
        n_out += len(F)
        q = np.round(V / UNIT)
        assert np.abs(q).max() < 32767, f"{body}: a vertex beyond +-655 mm of its body"
        out.append({"body": body, "color": SERVO if kind == "servo" else PRINTED,
                    "verts": base64.b64encode(q.astype("<i2").tobytes()).decode(),
                    "faces": base64.b64encode(F.astype("<u4").tobytes()).decode()})
    OUT.parent.mkdir(parents=True, exist_ok=True)
    doc = {"source": "cad/v17/reference (so101_links.json, fov_meshes), ros/tools/arm_web_mesh.py",
           "unit_mm": UNIT, "cell_mm": a.cell, "groups": out}
    OUT.write_text(json.dumps(doc, separators=(",", ":")))
    print(f"{n_in} triangles -> {n_out} in {len(out)} groups; {OUT} ({OUT.stat().st_size / 1e6:.2f} MB)")


if __name__ == "__main__":
    main()
