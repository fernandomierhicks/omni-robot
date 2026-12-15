"""The arm <-> D435 calibration on the touch target (Dec 8; cal_target/): ROS-free. pen.py `target` captures, this
solves.

A session (~/omni_data/pen/target_<stamp>/): the target laid on the floor in front of the arm at a few places; at each
(`look`) the D435's colour (the tags) and depth; then (`touch`: P15, P20, P35, P50) the fixed fingertip seated in a
post's cone socket and the joints read (/arm/joint_states, the servos' angles: the config's joint correction maps them
to the true ones, as arm_node does). Then:
  1  the target in the depth camera: its tags in the colour (a PnP, the colour's own lens) carried into the depth by the
     config's depth <- colour extrinsic, then fitted to the depth's points on its flat faces (point-to-plane ICP on the
     target's mesh); how far apart the two are is the depth-against-colour check on big flat faces;
  2  each touch: the socket's apex in the depth camera (step 1) and in base_link (the arm's fk at the joints, the seat
     point cal_target.py computed from the finger's mesh);
  3  the depth camera's pose in base_link that puts every apex where the arm touched it (least squares, rigid): what a
     pick needs (an object the depth sees -> where the arm goes), whichever of camera, depth or arm model is off;
  4  the floor in the arm's frame: each placement's three touches give the target's pose in base_link, so its bottom
     face, the floor, as the arm finds it (height and tilt), against the config's z 0.

    python target_cal.py ~/omni_data/pen/target_<stamp> [--apply]      # the report; --apply writes the camera
    python target_cal.py selftest                                         # synthetic sessions: a known camera error
"""

from __future__ import annotations

import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(REPO / "ros" / "src" / "omni_calib"))
sys.path.insert(0, str(REPO / "ros" / "src" / "omni_arm"))
sys.path.insert(0, str(HERE))

from omni_calib import arm_calib as ac  # noqa: E402
from omni_calib.geometry import T, inv  # noqa: E402

GEOM = HERE / "cal_target" / "out" / "cal_target_geometry.json"
MESH = HERE / "cal_target" / "out" / "cal_target.stl"
PASS_MM = 2.0                    # the touches' rms after the fit: applied below this
FLOOR_CUT = 0.0012               # m: depth points this near the target's bottom plane are the floor, not the target
# where the picks are: the floor grasps' reach (fingers down, x 0.26-0.365 m) and the D435's floor ahead, 2 cm up
PICKS = np.array([[x, y, 0.02] for x in (0.28, 0.33, 0.38) for y in (-0.06, 0.0, 0.06)])


def load_target(geom: Path = GEOM, mesh: Path = MESH) -> dict:
    """The target: its tags {id: (T_target_tag, size)}, sockets {name: apex (m)}, the seat point S_G (m, the gripper's
    frame), and its surface as points with normals (m, its frame)."""
    g = json.loads(geom.read_text())
    tri = read_stl(mesh)
    pts, nrm = sample_surface(tri, 60000)
    return dict(tags={int(i): (np.array(t["T_target_tag"], float), float(t["size_m"])) for i, t in g["tags"].items()},
                sockets={n: np.array(s["apex"], float) for n, s in g["sockets"].items()},
                S_G=np.array(g["seat"]["S_G_mm"], float) / 1000.0, P=pts / 1000.0, N=nrm, raw=g)


def read_stl(path: Path) -> np.ndarray:
    """(n, 3, 3) triangles of a binary or ASCII STL (numpy only: the WSL venv has no trimesh)."""
    b = Path(path).read_bytes()
    if len(b) >= 84:
        n = int(np.frombuffer(b[80:84], "<u4")[0])
        if len(b) == 84 + 50 * n:
            rec = np.frombuffer(b[84:], np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
            return rec["v"].astype(float)
    v = [line.split()[1:4] for line in b.decode("ascii", "ignore").splitlines() if line.strip().startswith("vertex")]
    return np.array(v, float).reshape(-1, 3, 3)


def sample_surface(tri: np.ndarray, n: int, seed: int = 0):
    """n points spread over the triangles by area, and each one's face normal."""
    rng = np.random.default_rng(seed)
    c = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area = np.linalg.norm(c, axis=1)
    ok = area > 1e-12
    tri, c, area = tri[ok], c[ok], area[ok]
    f = rng.choice(len(tri), n, p=area / area.sum())
    u, v = rng.random(n), rng.random(n)
    flip = u + v > 1
    u[flip], v[flip] = 1 - u[flip], 1 - v[flip]
    t = tri[f]
    return t[:, 0] + u[:, None] * (t[:, 1] - t[:, 0]) + v[:, None] * (t[:, 2] - t[:, 0]), c[f] / area[f, None]


def rigid(A: np.ndarray, B: np.ndarray) -> np.ndarray:
    """The rigid T with T A ~ B (Kabsch; rows are points)."""
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    R = Vt.T @ np.diag([1.0, 1.0, np.linalg.det(Vt.T @ U.T)]) @ U.T
    return T(R, cb - R @ ca)


def visible(P: np.ndarray, N: np.ndarray, T_cam_obj: np.ndarray, K, shape, cell_px: int = 3) -> np.ndarray:
    """Which of the object's surface points the camera sees: facing it and nearest in a coarse z-buffer."""
    Q = P @ T_cam_obj[:3, :3].T + T_cam_obj[:3, 3]
    n = N @ T_cam_obj[:3, :3].T
    face = np.einsum("ij,ij->i", n, Q) < 0
    fx, fy, cx, cy = K
    z = np.maximum(Q[:, 2], 1e-6)
    u = ((fx * Q[:, 0] / z + cx) // cell_px).astype(int)
    v = ((fy * Q[:, 1] / z + cy) // cell_px).astype(int)
    h, w = shape[0] // cell_px + 1, shape[1] // cell_px + 1
    inside = face & (Q[:, 2] > 0.05) & (u >= 0) & (u < w) & (v >= 0) & (v < h)
    zb = np.full((h, w), np.inf)
    np.minimum.at(zb, (v[inside], u[inside]), Q[inside, 2])
    out = np.zeros(len(P), bool)
    out[inside] = Q[inside, 2] <= zb[v[inside], u[inside]] + 0.003
    return out


def refine_in_depth(depth: np.ndarray, K, T0: np.ndarray, tgt: dict, iters: int = 25,
                    floor_cut: float | None = FLOOR_CUT):
    """The target's pose in the depth camera from its depth points (point-to-plane ICP on its visible surface), from
    T0 (the colour's). floor_cut: depth points under this height in the object's frame are dropped (None: kept).
    (T, rms m, points)."""
    import tagcal_depth as td
    D = td.depth_points(depth, K)
    Tc = T0.copy()
    gate = 0.012
    vis = visible(tgt["P"], tgt["N"], Tc, K, depth.shape)
    M, MN = tgt["P"][vis], tgt["N"][vis]
    tree = cKDTree(M)
    rms, n_used = None, 0
    for it in range(iters):
        Ti = inv(Tc)
        Q = D @ Ti[:3, :3].T + Ti[:3, 3]                     # the depth's points in the target's frame
        d, j = tree.query(Q, distance_upper_bound=gate)
        ok = np.isfinite(d)
        if floor_cut is not None:
            ok &= Q[:, 2] > floor_cut                        # the floor beside the plate would pull its near wall
        if ok.sum() < 200:
            return None, None, int(ok.sum())
        q, m, nn = Q[ok], M[j[ok]], MN[j[ok]]
        r = np.einsum("ij,ij->i", q - m, nn)
        keep = np.abs(r) < max(0.0015, 2.5 * np.median(np.abs(r)) * 1.4826)
        q, nn, r = q[keep], nn[keep], r[keep]
        # small motion of the points (in the target's frame): r + n . (w x q + t) = 0
        A = np.c_[np.cross(q, nn), nn]
        x, *_ = np.linalg.lstsq(A, -r, rcond=None)
        dT = T(_rot(x[:3]), x[3:])
        Tc = Tc @ inv(dT)                                    # the points moved by dT = the target moved by dT^-1
        rms, n_used = float(np.sqrt(np.mean(r ** 2))), len(r)
        gate = max(0.004, gate * 0.8)
        if np.linalg.norm(x[3:]) < 2e-5 and np.linalg.norm(x[:3]) < 2e-5:
            break
    return Tc, rms, n_used


def _rot(w) -> np.ndarray:
    th = float(np.linalg.norm(w))
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * Kx + (1 - math.cos(th)) * Kx @ Kx


def seat_in_base(kin, q, S_G) -> np.ndarray:
    """The seat point in base_link at the measured joints q (/arm/joint_states: what the servos read): the config's
    joint correction first (omni_arm to_true, as arm_brain does; Dec 8), then fk."""
    G = kin.fk(kin.to_true(np.asarray(q, float)))["arm_gripper"]
    return G[:3, :3] @ S_G + G[:3, 3]


def analyse(d: Path, tgt: dict | None = None) -> dict:
    import tagcal as tc
    import tagcal_depth as td
    from omni_arm.kinematics import ArmConfig, ArmKinematics
    tgt = tgt or load_target(d / "cal_target_geometry.json" if (d / "cal_target_geometry.json").exists() else GEOM)
    sess = json.loads((d / "session.json").read_text())
    raw = tc.with_factory_colour(json.loads((d / "config.json").read_text()), sess.get("colour"))
    kin = ArmKinematics(ArmConfig(tc._tmp_cfg(raw)))
    cam = tc.camera_from_info(sess["colour"]) if sess.get("colour") else None
    T_base_dep = ac.frame_pose(raw, "d435_depth_optical_frame")
    T_dep_col = inv(T_base_dep) @ ac.frame_pose(raw, "d435_color_optical_frame")
    places, pairs = [], []
    for pj in sorted(d.glob("place_*.json")):
        rec = json.loads(pj.read_text())
        row = dict(name=pj.stem, touches={})
        T_dep_tgt = None
        if rec.get("T_dep_target") is not None:              # a synthetic session gives it
            T_dep_tgt = np.array(rec["T_dep_target"], float)
        elif cam is not None and rec.get("tags"):
            seen = {int(i): np.array(c, float) for i, c in rec["tags"].items() if int(i) in tgt["tags"]}
            T_col, px = td.cube_in_colour(cam, seen, tgt["tags"])
            row["tags_px"] = round(px, 2)
            T_dep_tgt = T_dep_col @ T_col
        if T_dep_tgt is None:
            row["why"] = "no tags seen"
            places.append(row)
            continue
        if rec.get("depth") and (d / rec["depth"]).exists():
            z = np.load(d / rec["depth"])
            Tr, rms, n = refine_in_depth(z["depth"], tuple(z["K"]), T_dep_tgt, tgt)
            if Tr is not None:
                dd = inv(T_dep_tgt) @ Tr
                row.update(depth_rms_mm=round(rms * 1000, 2), depth_points=n,
                           depth_vs_colour_mm=(T_dep_tgt[:3, :3] @ dd[:3, 3] * 1000).round(2).tolist(),
                           depth_vs_colour_deg=round(math.degrees(math.acos(np.clip((np.trace(dd[:3, :3]) - 1) / 2,
                                                                                     -1, 1))), 2))
                T_dep_tgt = Tr
        row["T_dep_target"] = T_dep_tgt.tolist()
        arm_pts, tgt_pts = [], []
        for name, t in (rec.get("touches") or {}).items():
            if name not in tgt["sockets"]:
                continue
            apex_t = tgt["sockets"][name]
            p_dep = T_dep_tgt[:3, :3] @ apex_t + T_dep_tgt[:3, 3]
            p_arm = seat_in_base(kin, t["q"], tgt["S_G"])
            p_cfg = T_base_dep[:3, :3] @ p_dep + T_base_dep[:3, 3]
            row["touches"][name] = dict(arm_mm=(p_arm * 1000).round(1).tolist(),
                                        camera_mm=(p_cfg * 1000).round(1).tolist(),
                                        arm_minus_camera_mm=((p_arm - p_cfg) * 1000).round(1).tolist())
            pairs.append((p_dep, p_arm, pj.stem, name))
            arm_pts.append(p_arm)
            tgt_pts.append(apex_t)
        if len(arm_pts) >= 3:                                 # the target (so the floor) where the arm found it
            Ta = rigid(np.array(tgt_pts), np.array(arm_pts))
            n = Ta[:3, 2]
            row["floor_by_arm"] = dict(z_mm=round(float(Ta[2, 3]) * 1000, 1),
                                       tilt_deg=round(math.degrees(math.acos(min(1.0, abs(n[2])))), 2),
                                       fit_mm=round(float(np.sqrt(np.mean(np.sum(
                                           (np.array(tgt_pts) @ Ta[:3, :3].T + Ta[:3, 3] - np.array(arm_pts)) ** 2,
                                           1)))) * 1000, 2))
        Tb = T_base_dep @ T_dep_tgt                           # the target's bottom by the config's camera
        row["floor_by_camera_mm"] = round(float(Tb[2, 3]) * 1000, 1)
        places.append(row)
    out = dict(places=places, touches=len(pairs))
    if len(pairs) < 3:
        out.update(ok=False, why=f"{len(pairs)} touches: at least 3, on two places or more for the camera's turn")
        return out
    A = np.array([p[0] for p in pairs])
    B = np.array([p[1] for p in pairs])
    before = B - (A @ T_base_dep[:3, :3].T + T_base_dep[:3, 3])        # arm - camera
    T_new = rigid(A, B)
    after = B - (A @ T_new[:3, :3].T + T_new[:3, 3])
    D = T_new @ inv(T_base_dep)
    g = PICKS
    moved = g @ D[:3, :3].T + D[:3, 3] - g
    out.update(ok=True, rms_before_mm=round(float(np.sqrt(np.mean(np.sum(before ** 2, 1)))) * 1000, 2),
               rms_after_mm=round(float(np.sqrt(np.mean(np.sum(after ** 2, 1)))) * 1000, 2),
               mean_before_mm=(before.mean(0) * 1000).round(2).tolist(),
               per_touch_after_mm={f"{p[2]} {p[3]}": (a * 1000).round(1).tolist() for p, a in zip(pairs, after)},
               D_base=D.tolist(), T_base_dep=T_new.tolist(),
               camera_moved_mm=round(float(np.linalg.norm(D[:3, 3])) * 1000, 2),
               camera_turned_deg=round(math.degrees(math.acos(np.clip((np.trace(D[:3, :3]) - 1) / 2, -1, 1))), 2),
               at_the_picks_mm=dict(mean=(moved.mean(0) * 1000).round(1).tolist(),
                                    max=round(float(np.linalg.norm(moved, axis=1).max()) * 1000, 1)))
    out["passed"] = out["rms_after_mm"] < PASS_MM and len({p[2] for p in pairs}) >= 2
    return out


def report(r: dict) -> str:
    L = []
    for p in r["places"]:
        s = f"  {p['name']}: "
        if "why" in p:
            L.append(s + p["why"])
            continue
        if "tags_px" in p:
            s += f"tags {p['tags_px']} px; "
        if "depth_rms_mm" in p:
            s += (f"depth fit {p['depth_rms_mm']} mm rms ({p['depth_points']} points), the depth puts it "
                  f"{p['depth_vs_colour_mm']} mm / {p['depth_vs_colour_deg']} deg from the colour; ")
        s += f"floor by the camera z {p['floor_by_camera_mm']} mm"
        if "floor_by_arm" in p:
            f = p["floor_by_arm"]
            s += f", by the arm z {f['z_mm']} mm tilt {f['tilt_deg']} deg (sockets fit {f['fit_mm']} mm)"
        L.append(s)
        for n, t in p["touches"].items():
            L.append(f"      {n}: the arm {t['arm_mm']}, the camera {t['camera_mm']}: arm - camera "
                     f"{t['arm_minus_camera_mm']} mm")
    if not r.get("ok"):
        L.append(f"  no fit: {r.get('why')}")
        return "\n".join(L)
    L.append(f"  {r['touches']} touches: arm - camera {r['mean_before_mm']} mm on average, rms {r['rms_before_mm']} mm "
             f"-> {r['rms_after_mm']} mm with the camera moved {r['camera_moved_mm']} mm, turned "
             f"{r['camera_turned_deg']} deg; at the picks (the floor ahead) things move {r['at_the_picks_mm']['mean']} "
             f"mm (up to {r['at_the_picks_mm']['max']}) -> {'PASS' if r['passed'] else 'not passed'}")
    return "\n".join(L)


def apply_camera_files(d: Path, D_pen: np.ndarray, note: str, here: Path = HERE) -> list:
    """The camera moved by D_pen in robot_arm_pen.json, and in robot_arm_cal.json (the robot's height: the same move
    in a frame the pen's drop higher); the old ones kept in the session."""
    import tagcal as tc
    from omni_arm import grip_fit as gf
    done = []
    pen = here / "robot_arm_pen.json"
    drop = tc.pen_drop(json.loads(pen.read_text()))
    S = np.eye(4)
    S[2, 3] = drop                                        # the cal config is the pen's raised by the drop
    for name, D in (("robot_arm_pen.json", D_pen), ("robot_arm_cal.json", S @ D_pen @ inv(S))):
        p = here / name
        if not p.exists():
            continue
        shutil.copy(p, d / f"before_{name}")
        p.write_text(json.dumps(gf.apply_camera(json.loads(p.read_text()), D, note=note), indent=1) + "\n")
        done.append(name)
    return done


# -- self-test: synthetic sessions with a known camera error ----------------------------------------------------------
def synth_session(d: Path, err: np.ndarray, rng,
                  places=((0.35, 0.0, 0.0), (0.35, 0.05, 0.4), (0.34, -0.05, -0.4), (0.36, 0.0, 0.2)),
                  touch_noise_m: float = 0.0005, tgt: dict | None = None):
    """A session whose camera really is at err @ (the config's): the depth rendered from the true camera, the touches
    the arm's true joints at each apex (IK), the config wrong by err. T_dep_target written as the colour would give it
    (no colour images in a synthetic session)."""
    from omni_arm.kinematics import ArmConfig, ArmKinematics
    import tagcal as tc
    d.mkdir(parents=True, exist_ok=True)
    cfg = HERE / "robot_arm_pen.json"
    shutil.copy(cfg, d / "config.json")
    raw = json.loads(cfg.read_text())
    (d / "session.json").write_text(json.dumps(dict(colour=None)))
    kin = ArmKinematics(ArmConfig(tc._tmp_cfg(raw)))
    T_cfg = ac.frame_pose(raw, "d435_depth_optical_frame")
    T_true = err @ T_cfg
    tgt = tgt or load_target()
    K, W, H = (243.0, 243.0, 240.0, 135.0), 480, 270
    for k, (x, y, yaw) in enumerate(places):
        T_base_tgt = T(np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]]),
                       np.array([x, y, 0.0]))
        T_dep_tgt_true = inv(T_true) @ T_base_tgt
        # the depth: the target's surface seen from the true camera (dense points, nearest wins), plus the floor
        P = tgt["P"] @ T_dep_tgt_true[:3, :3].T + T_dep_tgt_true[:3, 3]
        g = np.mgrid[0.2:0.7:0.0015, -0.3:0.3:0.0015].reshape(2, -1).T
        F = np.c_[g, np.zeros(len(g))]
        Ti = inv(T_true)
        P = np.vstack([P, F @ Ti[:3, :3].T + Ti[:3, 3]])
        P = P[P[:, 2] > 0.05]
        u = np.round(K[0] * P[:, 0] / P[:, 2] + K[2]).astype(int)
        v = np.round(K[1] * P[:, 1] / P[:, 2] + K[3]).astype(int)
        ok = (u >= 0) & (u < W) & (v >= 0) & (v < H)
        z = np.full((H, W), np.inf)
        np.minimum.at(z, (v[ok], u[ok]), P[ok, 2])
        z[~np.isfinite(z)] = 0.0
        z = np.where(z > 0, z + rng.normal(0, 0.001, z.shape), 0.0).astype(np.float32)
        np.savez_compressed(d / f"place_{k}_depth.npz", depth=z, K=np.array(K))
        # what the colour would say (the target seen by the true camera, read with the config's): a little off too
        dT = T(_rot(rng.normal(0, 0.003, 3)), rng.normal(0, 0.0015, 3))
        touches = {}
        for name, apex in tgt["sockets"].items():
            p = T_base_tgt[:3, :3] @ apex + T_base_tgt[:3, 3]
            q = _ik_seat(kin, p + rng.normal(0, touch_noise_m, 3), tgt["S_G"])   # a finger not quite home
            if q is None:
                continue
            touches[name] = dict(q=q.tolist())
        rec = dict(T_dep_target=(T_dep_tgt_true @ dT).tolist(), depth=f"place_{k}_depth.npz", touches=touches)
        (d / f"place_{k}.json").write_text(json.dumps(rec))
    return d


def _ik_seat(kin, p, S_G):
    """Measured joints (what the servos would read) that put the seat point S_G at p with the fingers straight down."""
    target = np.asarray(p, float).copy()
    q = None
    for _ in range(6):
        q = kin.ik_pose(target, math.radians(90.0), 0.0, seed=np.r_[np.zeros(5), 0.3])
        if q is None:
            return None
        q = kin.to_servo(np.asarray(q, float))          # ik gives true angles
        e = seat_in_base(kin, q, S_G) - p
        if np.linalg.norm(e) < 1e-5:
            break
        target = target - e
    return q


def selftest() -> int:
    import tempfile
    from scipy.spatial.transform import Rotation
    rng = np.random.default_rng(5)
    tgt = load_target()
    err = T(Rotation.from_euler("xyz", [0.8, -0.6, 1.2], degrees=True).as_matrix(), np.array([0.009, -0.003, 0.002]))
    with tempfile.TemporaryDirectory() as td_:
        d = synth_session(Path(td_) / "s", err, rng, tgt=tgt)
        r = analyse(d, tgt)
        print(report(r))
    if not r.get("ok"):
        print("  selftest FAILED: no fit")
        return 1
    D = np.array(r["D_base"])
    g = PICKS
    e = (g @ D[:3, :3].T + D[:3, 3]) - (g @ err[:3, :3].T + err[:3, 3])
    worst = float(np.linalg.norm(e, axis=1).max()) * 1000
    ok = worst < 1.5 and r["rms_after_mm"] < 1.5          # touches 0.5 mm off each way: 8 draws, median 0.46, max 0.65
    print(f"  the camera found against the truth at the picks: worst {worst:.2f} mm -> selftest "
          + ("passed" if ok else "FAILED"))
    return 0 if ok else 1


def main() -> int:
    if len(sys.argv) > 1 and sys.argv[1] == "selftest":
        return selftest()
    d = Path(sys.argv[1]).expanduser()
    r = analyse(d)
    print(report(r))
    if "--apply" in sys.argv and r.get("ok"):
        if r["passed"]:
            done = apply_camera_files(d, np.array(r["D_base"]), f"target_cal {d.name}: the touch target")
            r["applied"] = done
            print(f"  applied to {done} (the old ones in {d})")
        else:
            print("  not applied: not passed")
    (d / "result.json").write_text(json.dumps(r, indent=1, default=float))
    return 0 if r.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
