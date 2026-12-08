"""The D435's depth against its own colour, on the tag cube (Dec 8): no arm model in between. ROS-free.

A tagcal session (pen.py tagcal, since Dec 8) keeps each still pose's depth beside its colour frame. At each pose the
colour's tags put the cube in the colour camera (a PnP on every tag's corners, the colour's own lens); the config's
depth <- colour extrinsic (the factory's) puts it in the depth camera; the depth's points on each cube face the camera
sees are then measured against that face: how far, along its normal, the depth puts the face from where the colour
does. Over all faces and poses one least-squares fit splits that into
  shift   a constant offset of the depth frame from the colour's (mm, in the depth optical frame: x right, y down,
          z along the view): the extrinsic, or a calibration that carries the colour but not the depth;
  scale   the depth's range error as a share of the range (%: z_true = z_depth / (1 + scale)).
Over the cube's 0.13-0.30 m a shift along the view and a scale look alike (the self-test: each 1-2 mm off, their sum
right to 0.1 mm), so the report gives what a pick feels: the error along the view at 150 and 250 mm.
Why (Dec 7-8): picks landed ~1 cm short; the tag calibration (colour) and the depth disagreed on the hand by ~10 mm,
but the bare hand gives little depth at 13-21 cm. A 40 mm white face is what the depth measures best.

    python tagcal_depth.py ~/omni_data/pen/tagcal_<stamp>      # the report (and <dir>/depth_check.json)
    python tagcal_depth.py selftest                             # a ray cast cube with a known shift and scale
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(REPO / "ros" / "src" / "omni_calib"))
sys.path.insert(0, str(HERE))

from omni_calib import arm_calib as ac  # noqa: E402
from omni_calib.geometry import Camera, T, inv, planar_pose, rodrigues  # noqa: E402
from omni_calib.targets import tag_corners  # noqa: E402

HALF = 0.020                     # the cube's half side (m)
INSET = 0.003                    # a face's points this far inside its edges (the edges' depth is smeared)
BAND = 0.010                     # a depth point within this of the colour's face plane counts for that face
MIN_FACE_POINTS = 30
FACING = 0.3                     # a face counts when it faces the camera at least this much (cos)
# the faces the riser D435 sees (tag_cube.py: the outer face and the two sides carry the tags); the entry face has the
# finger in its socket and the jaw-side face the jaw on it: not used
FACES = {"+y": (1, +1), "-y": (1, -1), "-x": (0, -1)}


def cube_in_colour(cam: Camera, seen: dict, tags: dict):
    """The cube's pose in the colour optical frame from its tags' corners ({id: (4, 2) px}), each tag at its T_block_tag
    (tagcal.load_cube): a homography start, then all corners at once. (T_col_block, rms px)."""
    ids = [i for i in seen if i in tags]
    if not ids:
        return None, None
    Tbt, size = tags[ids[0]]
    R, t = planar_pose(cam, tag_corners(size), np.asarray(seen[ids[0]], float))
    T0 = T(R, t) @ inv(Tbt)
    obj = np.vstack([(tags[i][0] @ np.c_[tag_corners(tags[i][1]), np.ones(4)].T).T[:, :3] for i in ids])
    uv = np.vstack([np.asarray(seen[i], float) for i in ids])

    def pose(x):
        return T(rodrigues(x[:3]), x[3:]) @ T0

    def res(x):
        M = pose(x)
        return (cam.project(obj @ M[:3, :3].T + M[:3, 3]) - uv).ravel()
    r = least_squares(res, np.zeros(6), loss="huber", f_scale=1.0)
    return pose(r.x), float(np.sqrt(np.mean(r.fun ** 2)))


def depth_points(depth: np.ndarray, K, near: float = 0.08, far: float = 0.8) -> np.ndarray:
    fx, fy, cx, cy = K
    v, u = np.mgrid[0:depth.shape[0], 0:depth.shape[1]]
    z = depth
    ok = np.isfinite(z) & (z > near) & (z < far)
    return np.stack([(u[ok] - cx) / fx * z[ok], (v[ok] - cy) / fy * z[ok], z[ok]], 1)


def face_offsets(P: np.ndarray, T_dep_block: np.ndarray) -> list:
    """For each cube face facing the depth camera: its points (within BAND of the plane the colour puts it on, inside
    its edges) and their median signed distance from that plane (+ = the depth sees the face farther out along its
    normal, i.e. nearer the camera for a face turned to it). [dict(face, n (3, depth frame), c (3), d (m), k)]"""
    Ti = inv(T_dep_block)
    B = P @ Ti[:3, :3].T + Ti[:3, 3]                  # the depth's points in the cube's frame
    out = []
    for name, (ax, s) in FACES.items():
        n_b = np.zeros(3)
        n_b[ax] = s
        n = T_dep_block[:3, :3] @ n_b
        c = T_dep_block[:3, :3] @ (n_b * HALF) + T_dep_block[:3, 3]
        if -(n @ (c / np.linalg.norm(c))) < FACING:  # turned away from (or edge on to) the camera
            continue
        d = B[:, ax] * s - HALF
        others = [a for a in range(3) if a != ax]
        inside = np.all(np.abs(B[:, others]) < HALF - INSET, axis=1)
        sel = inside & (np.abs(d) < BAND)
        if sel.sum() < MIN_FACE_POINTS:
            continue
        # the face's own plane in the depth (a neighbour's points near the shared edge come in with a shifted depth:
        # a plane fit keeps the points on it, and must lie within 15 deg of the face)
        Q = P[sel]
        keep = np.ones(len(Q), bool)
        for _ in range(4):
            m = Q[keep].mean(0)
            nn = np.linalg.svd(Q[keep] - m, full_matrices=False)[2][2]
            nn = nn if nn @ n > 0 else -nn
            r = (Q - m) @ nn
            keep = np.abs(r) < max(0.0015, 2.5 * np.std(r[keep]))
            if keep.sum() < MIN_FACE_POINTS:
                break
        if keep.sum() < MIN_FACE_POINTS or nn @ n < math.cos(math.radians(15)):
            continue
        pm = Q[keep].mean(0)                          # where on the face the points are (the scale's lever)
        out.append(dict(face=name, n=n, c=pm, d=float(n @ (pm - c)), k=int(keep.sum()),
                        spread=float(np.std(r[keep]))))
    return out


def solve(rows: list) -> dict:
    """shift (3, m, depth frame) and scale from every face's offset: a point p seen by the depth at
    p (1 + scale) + shift moves a face with normal n by n . (shift + scale p)."""
    A = np.array([np.r_[r["n"], r["n"] @ r["c"]] for r in rows])
    b = np.array([r["d"] for r in rows])
    w = np.sqrt(np.minimum([r["k"] for r in rows], 400) / 400.0)
    out = {}
    for name, cols in (("shift_and_scale", [0, 1, 2, 3]), ("shift_only", [0, 1, 2]), ("scale_only", [3])):
        x, *_ = np.linalg.lstsq(A[:, cols] * w[:, None], b * w, rcond=None)
        full = np.zeros(4)
        full[cols] = x
        r = b - A @ full
        out[name] = dict(shift_mm=(full[:3] * 1000).round(2).tolist(), scale_pct=round(float(full[3] * 100), 2),
                         rms_mm=round(float(np.sqrt(np.mean(r ** 2)) * 1000), 2))
    return out


def analyse(d: Path) -> dict:
    import tagcal as tc
    sess = json.loads((d / "session.json").read_text())
    raw = tc.with_factory_colour(json.loads((d / "config.json").read_text()), sess.get("colour"))
    cam = tc.camera_from_info(sess["colour"])
    _, tags = tc.load_cube(d / "tag_cube_geometry.json" if (d / "tag_cube_geometry.json").exists() else tc.CUBE)
    T_dep_col = inv(ac.frame_pose(raw, "d435_depth_optical_frame")) @ ac.frame_pose(raw, "d435_color_optical_frame")
    rows, poses = [], []
    for js in sorted(d.glob("pose_*.json")):
        rec = json.loads(js.read_text())
        if not rec.get("depth") or not (d / rec["depth"]).exists() or rec.get("moved_deg", 0) > 0.1:
            continue
        seen = {}
        for i, hits in (rec.get("tags") or {}).items():
            cs = [np.array(h["corners"], float) for h in hits if h.get("margin") is None or h["margin"] > 30]
            if int(i) in tags and cs:
                seen[int(i)] = np.mean(cs, 0)
        if not seen:
            continue
        T_col_block, px = cube_in_colour(cam, seen, tags)
        z = np.load(d / rec["depth"])
        T_dep_block = T_dep_col @ T_col_block
        fo = face_offsets(depth_points(z["depth"], tuple(z["K"])), T_dep_block)
        rng = float(np.linalg.norm(T_dep_block[:3, 3]))
        poses.append(dict(name=js.stem, range_mm=round(rng * 1000, 1), tags_rms_px=round(px, 2),
                          faces={f["face"]: dict(d_mm=round(f["d"] * 1000, 2), points=f["k"],
                                                 spread_mm=round(f["spread"] * 1000, 2)) for f in fo}))
        rows += fo
    if len(rows) < 6:
        return dict(ok=False, why=f"{len(rows)} cube faces measured (is there depth in the session? pen.py tagcal "
                                  f"keeps it since Dec 8)", poses=poses)
    res = dict(ok=True, faces=len(rows), poses=poses, **solve(rows))
    return res


def report(res: dict) -> str:
    if not res.get("ok"):
        return f"  depth check: {res.get('why')}"
    L = [f"  depth against colour on the cube: {res['faces']} faces over {len(res['poses'])} poses"]
    for k in ("shift_and_scale", "shift_only", "scale_only"):
        r = res[k]
        along = [r["shift_mm"][2] + r["scale_pct"] / 100 * m for m in (150, 250)]
        L.append(f"    {k.replace('_', ' '):16s} shift {r['shift_mm']} mm (x right, y down, z along the view), "
                 f"scale {r['scale_pct']:+.2f} %, rms {r['rms_mm']:.2f} mm: along the view {along[0]:+.1f} mm at "
                 f"150 mm, {along[1]:+.1f} at 250 (+: the depth puts things farther than the colour)")
    for p in res["poses"][:60]:
        f = "  ".join(f"{k} {v['d_mm']:+.1f} ({v['points']})" for k, v in p["faces"].items())
        L.append(f"    {p['name']} at {p['range_mm']:.0f} mm, tags {p['tags_rms_px']:.2f} px: {f}")
    return "\n".join(L)


def three_ways(d: Path, obs: list, raw: dict, cam: Camera, tags: dict, models: dict) -> dict:
    """The cube's centre three ways at each pose, in the depth camera's frame (Dec 8; Fernando: the cube should show up
    the same in the camera, the tags and the CAD): the arm model's (each of `models`, name -> fn(q) -> T_depth_block:
    the joints through a model and its camera), the tags' (the colour's PnP carried by the config's depth <- colour)
    and the depth's (the cube's faces fitted from the tags' pose, target_cal.refine_in_depth). Pairwise differences:
    mean (x right, y down, z along the view), median, p90 (mm)."""
    import target_cal as tcal
    P = []
    g = np.arange(-HALF, HALF + 1e-9, 0.002)
    a, b = [v.ravel() for v in np.meshgrid(g, g)]
    for ax in range(3):
        for s in (-HALF, HALF):
            f = np.zeros((len(a), 3))
            f[:, ax], f[:, (ax + 1) % 3], f[:, (ax + 2) % 3] = s, a, b
            P.append(f)
    P = np.vstack(P)
    N = np.zeros_like(P)
    k = np.argmax(np.abs(P), 1)
    N[np.arange(len(P)), k] = np.sign(P[np.arange(len(P)), k])
    cube = dict(P=P, N=N)
    T_dep_col = inv(ac.frame_pose(raw, "d435_depth_optical_frame")) @ ac.frame_pose(raw, "d435_color_optical_frame")
    pairs = {f"{m}_vs_tags": [] for m in models}
    pairs.update({f"{m}_vs_depth": [] for m in models})
    pairs["tags_vs_depth"] = []
    for o in obs:
        T_col, _ = cube_in_colour(cam, o["tags"], tags)
        if T_col is None:
            continue
        T_tag = T_dep_col @ T_col
        T_dep = None
        z = d / f"{o['name']}_depth.npz"
        if z.exists():
            zz = np.load(z)
            T_dep, _, _ = tcal.refine_in_depth(zz["depth"], tuple(zz["K"]), T_tag, cube, floor_cut=None)
        for m, fn in models.items():
            c = fn(o["q"])[:3, 3]
            pairs[f"{m}_vs_tags"].append(c - T_tag[:3, 3])
            if T_dep is not None:
                pairs[f"{m}_vs_depth"].append(c - T_dep[:3, 3])
        if T_dep is not None:
            pairs["tags_vs_depth"].append(T_tag[:3, 3] - T_dep[:3, 3])
    out = {}
    for k, v in pairs.items():
        if v:
            A = np.array(v) * 1000
            n = np.linalg.norm(A, axis=1)
            out[k] = dict(n=len(A), mean_mm=A.mean(0).round(1).tolist(), median_mm=round(float(np.median(n)), 2),
                          p90_mm=round(float(np.percentile(n, 90)), 2))
    return out


def three_ways_report(r: dict) -> str:
    L = ["  the cube three ways (its centre; mean x right, y down, z along the view):"]
    for k, v in r.items():
        L.append(f"    {k.replace('_', ' '):24s} median {v['median_mm']:5.1f} mm, 90% within {v['p90_mm']:5.1f}, "
                 f"mean {v['mean_mm']} ({v['n']} poses)")
    return "\n".join(L)


# -- self-test: a ray cast cube seen by a depth camera with a known shift and scale ------------------------------------
def _render_cube(T_dep_block, K, W, H, shift, scale):
    """The depth a camera with the error (shift, scale) reports for the cube at T_dep_block over a floor 0.12 m below."""
    fx, fy, cx, cy = K
    v, u = np.mgrid[0:H, 0:W]
    rays = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u, float)], -1)
    s_best = np.full((H, W), np.inf)
    Tb = T_dep_block.copy()
    Tb[:3, 3] = Tb[:3, 3] + shift                     # an offset frame sees the cube offset (a depth image has no
    Ti = inv(Tb)                                      # room for points moved sideways at the same pixel)
    o, Rr = Ti[:3, 3], rays @ Ti[:3, :3].T            # rays in the cube's frame
    for ax in range(3):
        for sgn in (-1, 1):
            s = (sgn * HALF - o[ax]) / np.where(np.abs(Rr[..., ax]) > 1e-12, Rr[..., ax], 1e-12)
            p = o + Rr * s[..., None]
            others = [a for a in range(3) if a != ax]
            hit = (s > 0) & np.all(np.abs(p[..., others]) <= HALF, axis=-1)
            s_best = np.where(hit & (s < s_best), s, s_best)
    z = np.where(np.isfinite(s_best), s_best, 0.0)    # rays have z = 1: s is the optical z
    return z * (1 + scale)                            # the range error


def selftest() -> int:
    from scipy.spatial.transform import Rotation
    K, W, H = (240.0, 240.0, 240.0, 135.0), 480, 270
    rng = np.random.default_rng(3)
    shift, scale = np.array([0.0015, -0.001, 0.008]), 0.02
    rows = []
    for k in range(40):
        R = Rotation.from_euler("xyz", rng.uniform(-50, 50, 3), degrees=True).as_matrix()
        t = np.array([rng.uniform(-0.05, 0.05), rng.uniform(-0.03, 0.04), rng.uniform(0.16, 0.30)])
        Tb = T(R, t)
        z = _render_cube(Tb, K, W, H, shift, scale)
        z = np.where(z > 0, z + rng.normal(0, 0.001, z.shape), 0)
        rows += face_offsets(depth_points(z, K), Tb)
    res = solve(rows)
    r = res["shift_and_scale"]
    print(f"  {len(rows)} faces; true shift {shift * 1000} mm scale {scale * 100} %; found {r}")
    # over 0.16-0.30 m a constant shift along the view and a scale look alike: what a pick feels is their sum there
    at = lambda sh, sc, rng_m: sh[2] + sc * rng_m * 1000
    ok = np.allclose(r["shift_mm"][:2], shift[:2] * 1000, atol=0.5) and all(
        abs(at(r["shift_mm"], r["scale_pct"] / 100, m) - at(shift * 1000, scale, m)) < 0.8 for m in (0.15, 0.25))
    print("  selftest", "passed" if ok else "FAILED")
    return 0 if ok else 1


def main() -> int:
    if len(sys.argv) > 1 and sys.argv[1] == "selftest":
        return selftest()
    d = Path(sys.argv[1]).expanduser()
    res = analyse(d)
    print(report(res))
    (d / "depth_check.json").write_text(json.dumps(res, indent=1, default=float))
    return 0 if res.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
