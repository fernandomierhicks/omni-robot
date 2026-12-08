"""The arm as the depth camera sees it (Dec 7): where the D435's depth puts the gripper against where the encoders and
the arm's model put it, and the camera's pose that makes them agree. ROS-free.

Why: a pick places the fingers where the arm's model says (the encoders through the chain) at an object the depth
camera saw. The tag calibration (omni_calib arm_calib) fits the colour camera; the depth's own errors (its scale and
offset at short range, the factory depth-to-colour extrinsic) stay in. The gripper in the same depth frames as the
objects measures exactly the error a pick suffers, and a camera pose fitted to it removes it whichever side is wrong.

- `load_mesh(path)`: the SO-101's parts per body (the console's web/models/so101.json: cad/v17's official parts,
  ros/tools/arm_web_mesh.py), as surface points (vertices and face centres) in each body's frame.
- `model_points(mesh, fk)`: the hand (forearm, wrist, gripper, jaw) in base_link at the joints' fk.
- `depth_points(depth, K)`: the depth image as points in its optical frame.
- `arm_points(...)`: which of those are the arm (near its model, off the floor).
- `fit(samples, T_base_cam)`: ICP of the seen points onto the model over one or more poses: the correction D of the
  camera (T_base_cam @ D), translation only or with rotation; per pose, how far the gripper was seen from the model.
- `apply_camera(raw, D_base)`: a robot_arm json with the camera's link and named camera moved by D_base
  (base_link frame: T_new = D_base @ T_old)."""

from __future__ import annotations

import base64
import copy
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

HAND = ("arm_lower_arm", "arm_wrist", "arm_gripper", "arm_jaw")
FLOOR_CLEAR = 0.010            # m: points this close to the floor are the floor
GATE = (0.030, 0.006)          # m: the ICP's match distance, first and last iteration
TRIM = 0.85                    # the share of the matches kept (the worst dropped: edges, flying pixels)


def load_mesh(path) -> dict[str, np.ndarray]:
    """{body: (n, 3) surface points in its frame (m)} from so101.json."""
    d = json.loads(Path(path).read_text())
    u = d["unit_mm"] / 1000.0
    out: dict[str, list] = {}
    for g in d["groups"]:
        v = np.frombuffer(base64.b64decode(g["verts"]), "<i2").reshape(-1, 3).astype(float) * u
        f = np.frombuffer(base64.b64decode(g["faces"]), "<u4").reshape(-1, 3)
        out.setdefault(g["body"], []).append(np.vstack([v, v[f].mean(1)]))
    return {k: np.vstack(v) for k, v in out.items()}


def cube_points(half: float = 0.020, step: float = 0.002) -> np.ndarray:
    """A cube's surface (centred, its frame) on a step grid: the tag cube (characterization/arm/tag_cube) clamped in
    the jaw, a second target with a known shape beside the hand's own parts."""
    g = np.arange(-half, half + 1e-9, step)
    a, b = np.meshgrid(g, g)
    a, b = a.ravel(), b.ravel()
    faces = []
    for ax in range(3):
        for s in (-half, half):
            f = np.zeros((len(a), 3))
            f[:, ax] = s
            f[:, (ax + 1) % 3], f[:, (ax + 2) % 3] = a, b
            faces.append(f)
    return np.unique(np.round(np.vstack(faces), 6), axis=0)


def model_points(mesh: dict, fk: dict, bodies=HAND) -> np.ndarray:
    """The bodies' surface points in base_link at fk (kinematics.fk's dict)."""
    return np.vstack([mesh[b] @ fk[b][:3, :3].T + fk[b][:3, 3] for b in bodies if b in mesh and b in fk])


def depth_points(depth: np.ndarray, K, stride: int = 2, near: float = 0.10, far: float = 0.70) -> np.ndarray:
    """(n, 3) points in the optical frame from a depth image (m; 0 / nan none), every stride-th pixel."""
    fx, fy, cx, cy = K
    z = depth[::stride, ::stride]
    v, u = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
    ok = np.isfinite(z) & (z > near) & (z < far)
    return np.stack([(u[ok] - cx) / fx * z[ok], (v[ok] - cy) / fy * z[ok], z[ok]], 1)


def to_base(P: np.ndarray, T: np.ndarray) -> np.ndarray:
    return P @ T[:3, :3].T + T[:3, 3]


def arm_points(P_cam: np.ndarray, M_base: np.ndarray, T_base_cam: np.ndarray, gate: float = GATE[0],
               floor_z: float = 0.0) -> np.ndarray:
    """The seen points that are the arm: within gate of its model and off the floor (optical frame). The floor is the
    plane fitted to this frame's own low points (a camera that is off sees it tilted: a fixed height would let it in)."""
    B = to_base(P_cam, T_base_cam)
    low = B[:, 2] < floor_z + 0.03
    keep = B[:, 2] > floor_z + FLOOR_CLEAR
    if low.sum() > 200:
        Q = P_cam[low]
        for _ in range(3):                                            # a plane, refitted without its outliers
            c = Q.mean(0)
            n = np.linalg.svd(Q - c, full_matrices=False)[2][2]
            r = np.abs((Q - c) @ n)
            if len(Q) < 100:
                break
            Q = Q[r < max(0.004, np.quantile(r, 0.8))]
        keep = np.abs((P_cam - c) @ n) > FLOOR_CLEAR
    d, _ = cKDTree(M_base).query(B[keep], distance_upper_bound=gate)
    return P_cam[keep][np.isfinite(d)]


def visible(M_base: np.ndarray, T_base_cam: np.ndarray, cell_m: float = 0.0035, depth_tol: float = 0.004,
            view=None) -> np.ndarray:
    """The model's points the camera can see: a z-buffer on cells about cell_m across at the model's range (coarser
    than the mesh's ~1.2 mm spacing, or every point is alone in its cell), each keeping its points within depth_tol of
    its nearest. Seen points matched to the hidden side of a part pull the fit a wall's depth wrong. view: (K, w, h,
    near): only what falls inside the picture and past the camera's near limit (the pen's D435 sees the fingers' lower
    part only: a model with its upper part lets the fit slide along the fingers)."""
    P = to_base(M_base, np.linalg.inv(T_base_cam))
    front = P[:, 2] > 0.02
    if view is not None:
        (fx, fy, cx, cy), w, h, near = view
        with np.errstate(divide="ignore", invalid="ignore"):
            u, v = fx * P[:, 0] / P[:, 2] + cx, fy * P[:, 1] / P[:, 2] + cy
        front &= (P[:, 2] > near) & (u >= 1) & (u < w - 1) & (v >= 1) & (v < h - 1)
    P, Mf = P[front], M_base[front]
    if not len(P):
        return Mf
    cell = cell_m / float(np.median(P[:, 2]))
    key = np.floor(P[:, 0] / P[:, 2] / cell).astype(np.int64) * 100003 + np.floor(P[:, 1] / P[:, 2] / cell).astype(np.int64)
    order = np.argsort(key, kind="stable")
    k, z = key[order], P[order, 2]
    start = np.r_[0, np.flatnonzero(np.diff(k)) + 1]
    zmin = np.minimum.reduceat(z, start)
    zmin_each = np.repeat(zmin, np.diff(np.r_[start, len(k)]))
    keep = np.zeros(len(P), bool)
    keep[order] = z <= zmin_each + depth_tol
    return Mf[keep]


def _normals(M: np.ndarray, tree: cKDTree, k: int = 12) -> np.ndarray:
    """Each model point's surface normal from its k nearest (the smallest axis of their spread; its sign is moot)."""
    _, idx = tree.query(M, k=min(k, len(M)))
    Q = M[idx] - M[idx].mean(1, keepdims=True)
    return np.linalg.eigh(np.einsum("nki,nkj->nij", Q, Q))[1][:, :, 0]


def _matches(P, tree, M, T, gate, trim):
    d, i = tree.query(to_base(P, T), distance_upper_bound=gate)
    ok = np.isfinite(d)
    if ok.sum() < 20:
        return None
    dd = d[ok]
    keep = dd <= np.quantile(dd, trim)
    return P[ok][keep], M[i[ok][keep]], dd[keep]


def fit(samples, T_base_cam: np.ndarray, rotation: bool = True, iters: int = 30, gate=GATE, trim: float = TRIM,
        floor_z: float = 0.0, view=None) -> dict:
    """samples: [(P_cam (n, 3) the depth's points, M_base (m, 3) the arm's model points)] per pose, same camera.
    view: (K, w, h, near) the depth picture's, to match only the model the camera can see (visible()).
    The correction D (4 x 4, the camera's frame: T_base_cam @ D) that puts the seen arm on its model, and:
      before_mm / after_mm   the matched points' rms distance to the model at the last gate, with I and with D
      D_base                 the same correction in base_link (T_new = D_base @ T_base_cam)
      moved_mm, turned_deg   how far the camera moves and turns
      poses                  per pose: seen_mm, where the depth saw the hand against the model (base_link x, y, z:
                             + = the camera puts it that much farther along the axis), from a translation-only fit of
                             that pose alone; n its points; after_mm its rms with D"""
    T0 = np.asarray(T_base_cam, float)
    pts, full = [], [np.asarray(M, float) for _, M in samples]
    for (P, _), M in zip(samples, full):
        P = arm_points(P, M, T0, gate[0], floor_z)
        pts.append((P, M, cKDTree(M)))
    used = [k for k, (P, _, _) in enumerate(pts) if len(P) >= 40]
    if not used:
        return dict(ok=False, why="the arm wasn't seen (no depth points near its model)", poses=[])

    normals = {}

    def icp(D, rot, g0, g1, n):
        """Point-to-plane ICP (point-to-point slides badly along the parts' flat faces): each step the small turn w and
        shift t, in the old camera's frame, that best put the seen points on the model's tangent planes."""
        for k in used:                                                # the model's side the camera sees, from here
            V = visible(full[k], T0 @ D, view=view)
            pts[k] = (pts[k][0], V, cKDTree(V))
            normals[k] = _normals(V, pts[k][2])
        R0, t0 = T0[:3, :3], T0[:3, 3]
        for it in range(n):
            g = g0 + (g1 - g0) * min(1.0, it / max(1.0, 0.6 * n))
            S, Mc, Nc = [], [], []
            for k in used:
                P = pts[k][0] @ D[:3, :3].T + D[:3, 3]                # the seen points, corrected, camera frame
                d, i = pts[k][2].query(to_base(P, T0), distance_upper_bound=g)
                ok = np.isfinite(d)
                if ok.sum() < 20:
                    continue
                keep = d[ok] <= np.quantile(d[ok], trim)
                j = i[ok][keep]
                S.append(P[ok][keep])
                Mc.append((pts[k][1][j] - t0) @ R0)
                Nc.append(normals[k][j] @ R0)
            if not S:
                break
            S, Mc, Nc = np.vstack(S), np.vstack(Mc), np.vstack(Nc)
            r = np.einsum("ij,ij->i", Mc - S, Nc)                     # each point's distance to its plane
            A = np.c_[np.cross(S, Nc), Nc] if rot else Nc
            x = np.linalg.lstsq(A, r, rcond=None)[0]
            w, t = (x[:3], x[3:]) if rot else (np.zeros(3), x)
            step = np.eye(4)
            step[:3, :3] = Rotation.from_rotvec(w).as_matrix()
            step[:3, 3] = t
            D = step @ D
        return D

    # the shift first (wide gate: the parts' thin walls snap wrong when far), then the turn as well (narrowing gate)
    D = icp(np.eye(4), False, gate[0], gate[1] * 2, iters)
    if rotation:
        D = icp(D, True, gate[1] * 3, gate[1], iters)
        D = icp(D, True, gate[1], gate[1], max(5, iters // 3))

    trees = {k: cKDTree(full[k]) for k in used}                      # the fit's quality: against the whole model

    def rms(T, k):
        m = _matches(pts[k][0], trees[k], full[k], T, gate[1] * 2, 1.0)
        return None if m is None else float(1000 * np.sqrt(np.mean(m[2] ** 2)))

    def rms_all(T):
        v = [rms(T, k) for k in used]
        v = [x for x in v if x is not None]
        return None if not v else round(float(np.sqrt(np.mean(np.square(v)))), 2)

    poses = []
    for k, (P, _, _) in enumerate(pts):
        row = dict(n=int(len(P)), seen_mm=None, after_mm=None)
        if k in used:
            one = fit([(P, full[k])], T0, rotation=False, iters=iters, gate=gate, trim=trim, floor_z=-1e9, view=view) \
                if len(samples) > 1 or rotation else None
            Dk = one["D"] if one else D
            off = -(T0[:3, :3] @ np.asarray(Dk)[:3, 3])                  # the seen hand minus the model (base_link)
            row.update(seen_mm=[round(float(1000 * v), 1) for v in off], after_mm=rms(T0 @ D, k))
        poses.append(row)
    D_base = T0 @ D @ np.linalg.inv(T0)
    return dict(ok=True, D=D.tolist(), D_base=D_base.tolist(), rotation=rotation, used=len(used),
                before_mm=rms_all(T0), after_mm=rms_all(T0 @ D),
                moved_mm=round(float(1000 * np.linalg.norm(D[:3, 3])), 1),
                turned_deg=round(float(np.degrees(Rotation.from_matrix(D[:3, :3]).magnitude())), 2), poses=poses)


# -- the result into a robot_arm json ---------------------------------------------------------------------------------

def _T(R, p) -> np.ndarray:
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = np.asarray(R, float), np.asarray(p, float)
    return M


def frame_pose(raw: dict, child: str) -> np.ndarray:
    """base_link -> child from a robot_arm json's frames (quat x y z w)."""
    fr = {f["child"]: f for f in raw["frames"]}
    path = []
    while child in fr:
        path.append(fr[child])
        child = fr[child]["parent"]
    M = np.eye(4)
    for f in reversed(path):
        M = M @ _T(Rotation.from_quat(f["quat"]).as_matrix(), f["xyz"])
    return M


def apply_camera(raw: dict, D_base, link: str = "d435_link", camera: str = "d435", note: str = "") -> dict:
    """A copy with the camera's link frame and the named camera (MuJoCo pos / R) moved by D_base (base_link)."""
    D_base = np.asarray(D_base, float)
    out = copy.deepcopy(raw)
    fr = {f["child"]: f for f in out["frames"]}[link]
    T_new = D_base @ frame_pose(raw, link)
    T_pl = np.linalg.inv(frame_pose(raw, fr["parent"])) @ T_new
    fr["xyz"] = [float(v) for v in T_pl[:3, 3]]
    fr["quat"] = [float(v) for v in Rotation.from_matrix(T_pl[:3, :3]).as_quat()]
    if note:
        fr["note"] = fr.get("note", "") + f" [{note}]"
    for c in out["cameras"]:
        if c["name"] == camera:
            Tn = D_base @ _T(c["R"], c["pos"])
            c["pos"] = [float(v) for v in Tn[:3, 3]]
            c["R"] = [[float(v) for v in row] for row in Tn[:3, :3]]
    return out


def describe(res: dict) -> str:
    if not res.get("ok"):
        return res.get("why", "no fit")
    D = np.asarray(res["D_base"])
    return (f"{res['used']} poses: the camera moves {res['moved_mm']} mm, turns {res['turned_deg']} deg "
            f"(base_link shift {np.round(1000 * D[:3, 3], 1).tolist()} mm); the hand's points "
            f"{res['before_mm']} -> {res['after_mm']} mm rms from the model")
