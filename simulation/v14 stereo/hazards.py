"""Hazards the lidar can't see (Dec 15): does a camera in the guard keep the robot >= its clearance off them?

    python hazards.py --hazard sofa [--tilt 30] [--speeds 0.5 1.0 1.5] [--headings 0 40]

The robot (v13's, in the home with its furniture taken out: walls, doors and fixtures as the background, the photographed
surfaces of textures.py) drives straight at one hazard from 2.6 m, asking a constant speed, and the drive guard brakes it
as omni_cpp's DriveGuard does (drive_guard.cpp): the robot a circle of guard_radius 0.229 + guard_clearance 0.02, the
speed law v = -a tau + sqrt((a tau)^2 + 2 a (free - buffer)) with a creep touch_speed x free / buffer, buffer 0.10 m,
latency 0.15 s, a = half the firmware's braking table (2.1 m/s^2 ahead, 1.45 diagonally: robot.yaml). The robot itself
brakes 4/3 harder than the law assumes (robot.yaml's Dec 2 black box) after 0.10 s, speeds up at 2 m/s^2.

What the guard sees (config):
  lidar        the RPLIDAR's plane (z 0.163, 0.5 deg, 10 Hz, 1 cm noise), the latest scan only: today's guard
  d435_30      + the D435 at its fixed 30 deg (v11 depth_noise.d435, 15 Hz)
  d435_25/20   + the D435 at a fixed 25 / 20 deg (the pivot of pair.tilt_pose: a re-angled fixed bracket)
  d435_10      + the D435 on the tilt cradle at 10 deg down while driving
  d435_0       + the D435 level
  stereo       + the Arducam pair (pair.HALF, a 200 lux room, MJPEG q85, triggered; 15 Hz; SGBM: stereo.match)
  stereo_d435  + both, the D435 at 30
Camera depth becomes guard points as a robot would make them: back to the world (perfect odometry), points 5-45 cm over
the floor and 0.235-3 m from the robot's centre, 5 cm voxels with >= MIN_PTS points, a voxel kept once seen in 2 frames
and remembered for the run (an overhang that rises out of view stays known); each frame's points arrive 0.10 s after its
exposure (the lidar's 0.05 s). --clearing (the README's runs): a remembered voxel that a later frame sees through (its
pixel measures > 10 cm beyond it) twice, and more often than it saw it, is dropped (far noisy voxels otherwise stop the robot
early forever).

Measured per run: the least 3D clearance between the robot's geoms and the hazard's (mj_geomDistance) and, on contact, the
speed then; where it stopped. A hazard is in HAZARDS (all est: common furniture, not measured):
  sofa       a sofa on 18 cm legs: its frame 0.18-0.45 m, the legs at its corners 1.9 m apart (the lidar sees only them)
  table      a coffee table, its top's underside at 0.36 m on four corner legs 1.14 m apart
  bed        a bed's side rail 0.20-0.35 m with the mattress over it, its legs 0.1 m in and 1.9 m apart
  console    a wall-hung (floating) TV console 0.22-0.55 m, 0.40 deep, plain panelled fronts, the wall behind it
  shoe       a shoe 0.10 m tall lying across the way (under the lidar's plane)
  wall       a plain painted wall the lidar sees: the cost of the cameras (a phantom stops the robot early)
Writes results/hazards_<hazard>_t<tilt>[_clr].json; summary.py tabulates them.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from dataclasses import dataclass, replace
from pathlib import Path

import mujoco
import numpy as np

import pair as P
import stereo as S

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
START = (-4.6, -5.3)                   # the living room (furniture out), driving +x
D0 = 2.6                               # m: the robot's centre to the hazard's near face at the start
LIDAR_Z = 0.163
MIN_PTS = 6
BAND = (0.05, 0.45)
FRAME_HZ = 15.0
CLEARING = False                       # --clearing: remembered voxels the camera later sees through are dropped
LIDAR_HZ = 10.0


@dataclass(frozen=True)
class Guard:
    radius: float = 0.229
    clearance: float = 0.02
    buffer: float = 0.10
    latency: float = 0.15
    touch: float = 0.05
    self_margin: float = 0.01

    def law_a(self, ang_deg: float) -> float:
        """half the firmware's table (robot.yaml): 2.1 ahead, ~1.45 at 45 deg, 1.85 sideways"""
        a = abs(((ang_deg + 180) % 360) - 180)
        a = min(a, 180 - a) if a > 90 else a
        pts = [(0, 2.1), (45, 1.45), (90, 1.85)]
        for (a0, v0), (a1, v1) in zip(pts, pts[1:]):
            if a <= a1:
                return v0 + (v1 - v0) * (a - a0) / (a1 - a0)
        return pts[-1][1]

    def free(self, pts: np.ndarray, ux: float, uy: float) -> float:
        """drive_guard.cpp free_distance: pts (N, 2) in the robot frame"""
        if len(pts) == 0:
            return 1e9
        R = self.radius + self.clearance
        inner = self.radius - self.self_margin
        r2 = (pts ** 2).sum(1)
        along = pts[:, 0] * ux + pts[:, 1] * uy
        lat = pts[:, 0] * uy - pts[:, 1] * ux
        ok = (r2 >= inner * inner) & (along > 0) & (lat * lat < R * R)
        if not ok.any():
            return 1e9
        return float(np.maximum(along[ok] - np.sqrt(R * R - lat[ok] ** 2), 0.0).min())

    def allowed(self, free: float, a: float) -> float:
        d = free - self.buffer
        law = -a * self.latency + math.sqrt((a * self.latency) ** 2 + 2 * a * d) if d > 0 else 0.0
        touch = self.touch * min(max(free / self.buffer, 0.0), 1.0)
        return max(law, touch)


# ---- the hazards (hazard frame: x away from the robot from the near face, y left; boxes (x0, x1, y0, y1, z0, z1, mat)) ----
def _legs(xs, ys, h, s=0.04, mat="hm_wood_dark"):
    return [(x - s / 2, x + s / 2, y - s / 2, y + s / 2, 0.0, h, mat) for x in xs for y in ys]


HAZARDS = {
    "sofa": [(0.0, 0.90, -1.0, 1.0, 0.18, 0.45, "hm_fabric"), (0.70, 0.90, -1.0, 1.0, 0.45, 0.85, "hm_fabric"),
             (0.0, 0.90, 0.85, 1.0, 0.45, 0.62, "hm_fabric"), (0.0, 0.90, -1.0, -0.85, 0.45, 0.62, "hm_fabric")]
    + _legs((0.05, 0.85), (-0.95, 0.95), 0.18),
    "table": [(0.0, 0.60, -0.60, 0.60, 0.36, 0.40, "hm_wood")] + _legs((0.03, 0.57), (-0.57, 0.57), 0.36, mat="hm_wood"),
    "bed": [(0.0, 0.05, -1.0, 1.0, 0.20, 0.35, "hm_wood"), (0.0, 1.5, -1.0, 1.0, 0.35, 0.60, "hm_bedding")]
    + _legs((0.10,), (-0.95, 0.95), 0.20, s=0.05),
    "console": [(0.0, 0.40, -0.80, 0.80, 0.22, 0.55, "hm_cabinet"), (0.40, 0.50, -1.6, 1.6, 0.0, 1.6, "hm_wall")],
    "shoe": [(0.0, 0.10, -0.14, 0.14, 0.0, 0.10, "hm_fabric3")],
    "wall": [(0.0, 0.10, -1.6, 1.6, 0.0, 1.6, "hm_wall")],
}


def hazard_xml(name: str) -> str:
    x0, y0 = START[0] + D0, START[1]
    out = []
    for k, (a, b, c, d, e, f, mat) in enumerate(HAZARDS[name]):
        cx, cy, cz = x0 + (a + b) / 2, y0 + (c + d) / 2, (e + f) / 2
        out.append(f'<geom name="hz_{k}" type="box" pos="{cx:.4f} {cy:.4f} {cz:.4f}" size="{(b - a) / 2:.4f} '
                   f'{(d - c) / 2:.4f} {(f - e) / 2:.4f}" material="{mat}" contype="0" conaffinity="0" group="1"/>')
    return "".join(out)


# The stowed arm as cad/v18 folds it (the sim's coarse arm "stow" holds its gripper out to x 0.376, 15 cm past the
# circle; the real stow, taught on the robot Dec 14, folds over the tower): the sim's arm is hidden (geom group 5: no
# render, no lidar return, no clearance) and this box stands in for it (robot frame: x 0.10-0.205, y +-0.10, z 0.218-0.41)
ARM_ENVELOPE = '<geom name="arm_envelope" type="box" pos="0.1525 0 0.314" size="0.0525 0.10 0.096" rgba="0.9 0.9 0.9 1" ' \
    'contype="0" conaffinity="0" group="1"/>'
HIDDEN = 5


def build(hazard: str, tilt: float):
    import home
    keep = home._furniture
    home._furniture = lambda G, p=None: None            # the house emptied: the course's background only
    try:
        p = P.robot_params(d435_tilt=tilt)
        import robot_model
        orig = robot_model.build_xml

        def with_env(pp):
            xml = orig(pp)
            k = xml.find('<geom name="d435"')
            return xml[:k] + ARM_ENVELOPE + xml[k:]
        robot_model.build_xml = with_env
        try:
            m, d = P.build(p, P.StereoMount(), P.FULL, extra_xml=hazard_xml(hazard))
        finally:
            robot_model.build_xml = orig
    finally:
        home._furniture = keep
    for g in range(m.ngeom):
        b = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or ""
        if b.startswith("arm_"):
            m.geom_group[g] = HIDDEN
    opt = mujoco.MjvOption()
    opt.geomgroup[HIDDEN] = 0
    S.SCENE = opt
    return p, m, d


class Sensors:
    def __init__(self, m, d, p, use: set, seed: int):
        self.m, self.d, self.use = m, d, use
        self.rng = np.random.default_rng(seed)
        self.cls = S.geom_classes(m)
        self.robot_geoms = np.flatnonzero(self.cls[:-1] == S.CLASSES.index("robot"))
        self.is_robot = self.cls[:-1] == S.CLASSES.index("robot")
        if "d435" in use:
            import depth_noise
            from robot_model import D435, d435_view
            dw, dh, _, _ = d435_view(p)
            self.cd = m.camera("d435_depth").id
            self.ren_d = mujoco.Renderer(m, dh, dw)
            self.ren_d.enable_depth_rendering()
            fy = (dh / 2) / math.tan(math.radians(m.cam_fovy[self.cd]) / 2)
            self.Kd = (fy, fy, dw / 2 - 0.5, dh / 2 - 0.5)
            self.nz = replace(depth_noise.D435Noise(), z_min=D435["min_z_848"] * max(dw, dh) / 848)
            self.b435 = D435["baseline"]
            self.dn = depth_noise
        if "stereo" in use:
            self.pr = S.PairRenderer(m, d, P.HALF, seed=seed)
            self.cl = m.camera("fwd_left").id
        n = 720
        a = np.arange(n) * 2 * math.pi / n
        self.lidar_dirs = np.stack([np.cos(a), np.sin(a), np.zeros(n)], 1)
        self.vox: dict = {}

    def lidar(self, pose) -> np.ndarray:
        """robot-frame (N, 2) returns of one scan (none on the robot's own parts)"""
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        org = np.array([x + 0.12 * c, y + 0.12 * s, LIDAR_Z])
        n = len(self.lidar_dirs)
        dirs = self.lidar_dirs.copy()
        dirs[:, :2] = self.lidar_dirs[:, :2] @ np.array([[c, s], [-s, c]])
        # each ray from the lidar's centre; a ray that meets the robot's own parts first (its housing, the fins: the real scan
        # sees between them, the sim's housing encloses the origin) goes on from just past them
        total = np.zeros(n)
        hit = np.full(n, -1, np.int32)
        todo = np.arange(n)
        start = np.repeat(org[None, :], n, 0)
        for _ in range(8):
            if len(todo) == 0:
                break
            gid = np.zeros(len(todo), np.int32)
            dist = np.zeros(len(todo))
            g1 = np.zeros(1, np.int32)
            for k, i in enumerate(todo):
                dist[k] = mujoco.mj_ray(self.m, self.d, start[i], dirs[i], None, 1, -1, g1)
                gid[k] = g1[0]
            nxt = []
            for k, i in enumerate(todo):
                g = gid[k]
                if g < 0 or dist[k] < 0:
                    continue
                if self.is_robot[g] or self.m.geom_group[g] == HIDDEN:
                    total[i] += dist[k] + 0.002
                    start[i] = start[i] + dirs[i] * (dist[k] + 0.002)
                    nxt.append(i)
                else:
                    total[i] += dist[k]
                    hit[i] = g
            todo = np.array(nxt, int)
        ok = (hit >= 0) & (total < 12.0)
        r = total[ok] + self.rng.normal(0, 0.01, ok.sum())
        pts = org[:2] + dirs[ok, :2] * r[:, None]
        return self.to_robot(pts, pose)

    @staticmethod
    def to_robot(pts: np.ndarray, pose) -> np.ndarray:
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = pts[:, 0] - x, pts[:, 1] - y
        return np.stack([c * dx + s * dy, -s * dx + c * dy], 1)

    def _world(self, z, K, cam):
        fx, fy, cx, cy = K
        h, w = z.shape
        v, u = np.mgrid[0:h, 0:w].astype(np.float32)
        pc = np.stack([(u - cx) / fx * z, -(v - cy) / fy * z, -z], -1)[z > 0]
        return self.d.cam_xpos[cam] + pc @ self.d.cam_xmat[cam].reshape(3, 3).T

    def camera_points(self, pose, t: float, which: str):
        """this frame's world points in the band (N, 3), into the voxel memory; with CLEARING, remembered voxels this
        frame sees through are dropped"""
        if which == "d435":
            self.ren_d.update_scene(self.d, camera=self.cd, scene_option=S.SCENE)
            z = self.ren_d.render().astype(np.float64)
            z = self.dn.d435(np.where(z > 0, z, np.nan), self.Kd, self.Kd[0], self.b435, self.rng, self.nz)
            z = np.nan_to_num(z, nan=0.0).astype(np.float32)
            K, cam = self.Kd, self.cd
        else:
            L = self.pr.sensor(self.pr.exposure("fwd_left"))
            R = self.pr.sensor(self.pr.exposure("fwd_right"))
            z, _ = S.match(L, R, P.HALF.f_out, P.StereoMount().baseline)
            K, cam = P.HALF.K(), self.cl
        if CLEARING:
            self._clear(which, z, K, cam)
        X = self._world(z, K, cam)
        r = np.hypot(X[:, 0] - pose[0], X[:, 1] - pose[1])
        X = X[(X[:, 2] >= BAND[0]) & (X[:, 2] <= BAND[1]) & (r >= 0.235) & (r <= 3.0)]
        if len(X) == 0:
            return
        k = np.floor(X / 0.05).astype(np.int64)
        key = (k[:, 0] + 10000) * 10 ** 10 + (k[:, 1] + 10000) * 10 ** 5 + (k[:, 2] + 100)
        u, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
        sx = np.bincount(inv, X[:, 0])
        sy = np.bincount(inv, X[:, 1])
        sz = np.bincount(inv, X[:, 2])
        for j in np.flatnonzero(cnt >= MIN_PTS):
            kk = (which, int(u[j]))
            n, _, _, _, miss = self.vox.get(kk, (0, 0, 0, 0, 0))
            self.vox[kk] = (n + 1, sx[j] / cnt[j], sy[j] / cnt[j], sz[j] / cnt[j], miss)

    def _clear(self, which: str, z: np.ndarray, K, cam):
        """raytrace clearing by projection: a remembered voxel in this view whose pixel measures > 10 cm beyond it was
        seen through (a miss); one with more misses than half its hits (and >= 2) is dropped"""
        keys = [k for k in self.vox if k[0] == which]
        if not keys:
            return
        W = np.array([self.vox[k][1:4] for k in keys])
        R = self.d.cam_xmat[cam].reshape(3, 3)
        pc = (W - self.d.cam_xpos[cam]) @ R
        zv = -pc[:, 2]
        fx, fy, cx, cy = K
        h, w = z.shape
        ok = zv > 0.1
        u = np.where(ok, np.round(pc[:, 0] / np.maximum(zv, 1e-6) * fx + cx), -1).astype(int)
        v = np.where(ok, np.round(-pc[:, 1] / np.maximum(zv, 1e-6) * fy + cy), -1).astype(int)
        ok &= (u >= 0) & (u < w) & (v >= 0) & (v < h)
        for i in np.flatnonzero(ok):
            zm = z[v[i], u[i]]
            if zm > 0 and zm > zv[i] + 0.10:
                n, x, y, zz, miss = self.vox[keys[i]]
                miss += 1
                if miss >= 2 and miss > n / 2:
                    del self.vox[keys[i]]
                else:
                    self.vox[keys[i]] = (n, x, y, zz, miss)

    def memory(self) -> np.ndarray:
        """world (N, 2) of voxels seen in >= 2 frames"""
        v = [(x, y) for (n, x, y, _, _) in self.vox.values() if n >= 2]
        return np.array(v) if v else np.zeros((0, 2))


def clearance(m, d, robot_geoms, hz_geoms) -> float:
    best = 1e9
    ft = np.zeros(6)
    for g in hz_geoms:
        for r in robot_geoms:
            best = min(best, mujoco.mj_geomDistance(m, d, int(r), int(g), 0.3, ft))
    return best


def run(m, d, p, config: str, speed: float, heading_deg: float, seed: int, guard=Guard()) -> dict:
    use = set()
    if "d435" in config:
        use.add("d435")
    if "stereo" in config:
        use.add("stereo")
    sen = Sensors(m, d, p, use, seed)
    hz = [m.geom(f"hz_{k}").id for k in range(sum(1 for i in range(m.ngeom) if (m.geom(i).name or "").startswith("hz_")))]
    # robot geoms that can touch (not the decor without size)
    rg = [g for g in sen.robot_geoms if m.geom_size[g].max() > 0 and m.geom_group[g] != HIDDEN]
    hd = math.radians(heading_deg)
    x, y, v = START[0], START[1], 0.0
    yaw = hd                                            # the robot faces heading_deg off the drive direction (+x)
    ux, uy = math.cos(-hd), math.sin(-hd)               # the drive direction in the robot frame
    a_law = guard.law_a(-heading_deg)
    a_real = a_law / 0.75
    dt = 0.02
    t = 0.0
    queue = []                                          # (t_ready, kind, data)
    scan = np.zeros((0, 2))
    mem_world = np.zeros((0, 2))
    next_lidar, next_frame = 0.0, 0.0
    hist = []                                           # (t, v_target) for the actuator delay
    min_clear, hit_speed, stop_t = 1e9, None, None
    front = START[0] + D0
    while t < 25.0:
        pose = (x, y, yaw)
        P.set_pose(m, d, x, y, yaw)
        if t >= next_lidar:
            queue.append((t + 0.05, "lidar", sen.lidar(pose)))
            next_lidar += 1.0 / LIDAR_HZ
        if use and t >= next_frame:
            for wch in use:
                sen.camera_points(pose, t, wch)
            queue.append((t + 0.10, "mem", sen.memory()))
            next_frame += 1.0 / FRAME_HZ
        ready = [q for q in queue if q[0] <= t]
        queue = [q for q in queue if q[0] > t]
        for _, kind, data in ready:
            if kind == "lidar":
                scan = data
            else:
                mem_world = data
        pts = scan
        if len(mem_world):
            pts = np.vstack([scan, Sensors.to_robot(mem_world, pose)])
        free = guard.free(pts, ux, uy)
        v_t = min(speed, guard.allowed(free, a_law))
        hist.append((t, v_t))
        # the wheels act on the target 0.10 s old
        v_cmd = next((vv for tt, vv in reversed(hist) if tt <= t - 0.10), 0.0)
        v = min(v + 2.0 * dt, v_cmd) if v_cmd > v else max(v - a_real * dt, v_cmd)
        x += v * dt
        # 3D clearance near the hazard
        if front - (x + 0.30) < 0.6:
            c = clearance(m, d, rg, hz)
            if c < min_clear:
                min_clear = c
            if c <= 0.0 and hit_speed is None:
                hit_speed = v
                break
        if v < 0.002 and v_t < 0.004 and t > 1.0:
            stop_t = t
            break
        t += dt
    return dict(config=config, speed=speed, heading=heading_deg, clearance=min_clear, hit_speed=hit_speed,
                stopped_at=front - x, t=t, stopped=stop_t is not None, voxels=len(sen.vox))


CONFIGS = {30: ("lidar", "d435_30", "stereo", "stereo_d435"), 25: ("d435_25",), 20: ("d435_20",), 10: ("d435_10",), 0: ("d435_0",)}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--hazard", required=True, choices=sorted(HAZARDS))
    ap.add_argument("--tilt", type=int, default=30, choices=sorted(CONFIGS))
    ap.add_argument("--speeds", type=float, nargs="+", default=[0.5, 1.0, 1.5])
    ap.add_argument("--headings", type=float, nargs="+", default=[0.0, 40.0])
    ap.add_argument("--configs", nargs="+", default=None)
    ap.add_argument("--clearing", action="store_true", help="drop remembered voxels a later frame sees through")
    ap.add_argument("--tag", default="")
    a = ap.parse_args()
    global CLEARING
    CLEARING = a.clearing
    t0 = time.time()
    p, m, d = build(a.hazard, a.tilt)
    rows = []
    for cfg in a.configs or CONFIGS[a.tilt]:
        for sp in a.speeds:
            for hd in a.headings:
                tr = time.time()
                r = run(m, d, p, cfg, sp, hd, seed=int(sp * 10 + hd))
                r["hazard"] = a.hazard
                rows.append(r)
                hit = f"HIT at {r['hit_speed']:.2f} m/s" if r["hit_speed"] is not None else \
                    f"clear {100 * r['clearance']:.1f} cm"
                r["clearing"] = CLEARING
                print(f"{a.hazard:8s} {cfg:12s} {sp:.1f} m/s heading {hd:3.0f}: {hit}, stopped {r['stopped_at']:.2f} m "
                      f"before its face ({time.time() - tr:.0f} s)", flush=True)
    OUT.mkdir(exist_ok=True)
    path = OUT / f"hazards_{a.hazard}_t{a.tilt}{'_clr' if a.clearing else ''}{a.tag}.json"
    path.write_text(json.dumps(dict(hazard=a.hazard, tilt=a.tilt, guard=str(Guard()), rows=rows), indent=1))
    print(f"wrote {path} ({time.time() - t0:.0f} s)")


if __name__ == "__main__":
    main()
