"""The arm robot tidying up, in one process (design.md 11, Oct 24): the world with small things on the floor, the robot
with its C++ firmware (sil_robot.SilRobot) and its SO-101 on the servo bus as the servos behave (arm_bus), and the
robot's code as arm_driver and arm_brain run it (omni_cpp's C++ driver; ros/src/omni_arm: floor and wrist vision, the tidy task; omni_catch's mode
mux in PICK with the arm-out caps; omni_mcu's link):

  physics 0.5 ms -- CAN / sensors --> firmware (C++, 1 kHz) -- USB bytes --> mode mux (PICK) <-- twist --+
       |                                                                                                  |
       +-- servo bus bytes (STS3215 x 6) <-- the robot's C++ arm driver (50 Hz) <-- motions -- tidy task --+
       +-- renders: the left camera's depth (a stereo matcher's error), the wrist camera's colour -------->+

The cameras (PickCameras): the nose pods' left camera rendered as depth at 640 x 400 with a stereo matcher's error
(disparity noise 0.25 px on the full 1280 x 800 pair, est; 3% of pixels unmatched) from a camera off its calibration
by cam_err_deg (the robot's code assumes the calibrated pose); the wrist camera rendered in colour at 320 x 240 with
2 levels of noise. The servos are off their calibration by joint_err_deg each (est: a hand calibration with LeRobot's
procedure; VERIFY). Frames are rendered when the task asks (sim time: rendering is not real time).

    python sil_pick.py                       4 toys around the robot, verbose
    python sil_pick.py --n 6 --set clutter --seed 3
    python sil_pick.py --camera d435         the RealSense D435 on the arm riser gives the depth (design.md 4.11)
    python sil_pick.py --view                MuJoCo's window, real time (slower while it renders a look)
"""

from __future__ import annotations

import argparse
import copy
import math
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

import arm_objects
from arm_bus import ServoBusSim
from robot_export import arm_params
from robot_model import build_model
from sil_link import ROS_SRC, SimLink  # noqa: F401  (SimLink: importing it puts ros/src on the path)
from sil_robot import SilRobot
from omni_arm.brain_core import HEALTH_GRACE, HOLD, MotionSync, state_from_joints  # noqa: E402
from omni_arm.floor_vision import DepthFrame  # noqa: E402
from omni_arm.kinematics import ArmConfig, ArmKinematics, config_path  # noqa: E402
from omni_arm.pick import Inputs, PickParams, TidyTask, wrist_frame  # noqa: E402
from omni_catch.modes import ModeMux  # noqa: E402
from omni_mcu.protocol import State  # noqa: E402

sys.path.insert(0, str(ROS_SRC / "omni_cpp" / "sil"))     # ROS_SRC: under ros/omni.sh this file runs from ~/omni_ws/sim
from arm_sil import CppArmDriver  # noqa: E402  (the robot's C++ arm driver, omni_cpp's ArmDriverCore)

HOME = (1.0, 0.0)


def _quat_mat(q) -> np.ndarray:
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, np.asarray(q, float))
    return R.reshape(3, 3)


def _mat_quat(R) -> np.ndarray:
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).reshape(-1))
    return q


class PickCameras:
    """Renders on request: the left nose camera as a stereo matcher's depth (or the D435's, design.md 4.11), the wrist
    camera in colour, and the depth camera in colour (color(): the same camera, calibration error and pixels as its
    depth, as a D435's depth aligned to its colour; ai_robot_architecture.md 5.2).

    The D435 (p.depth_camera "d435"): its own matcher on the streamed mode (p.d435_wh, 480 x 270), 49.85 mm baseline,
    with depth_noise.d435's errors (noise "realistic", the default since Nov 5: smooth and iid disparity noise, a range
    scale error, grazing-angle noise and dropout, flying pixels at depth steps, stereo occlusion, IR-dark dropout; all
    est until rs_depth_plane.py measures the unit) or the Nov 4 model (noise "ideal": iid disparity noise 0.1 px, 2%
    dropout), nothing nearer than its min-Z (the datasheet's 0.195 m at 848 px, scaled with the width: 0.11 m at 480;
    VERIFY) or past 10 m, 1 mm steps (its 16-bit millimetres)."""

    DEPTH_WH, WRIST_WH = (640, 400), (320, 240)

    def __init__(self, m, d, p, seed: int = 0, cam_err_deg: float = 0.3, disp_sigma: float | None = None,
                 dropout: float | None = None, noise: str = "realistic"):
        self.m, self.d, self.p = m, d, p
        self.rng = np.random.default_rng(seed + 31)
        self.mr = mr = copy.deepcopy(m)
        self.dr = mujoco.MjData(mr)
        self.d435 = p.depth_camera == "d435"
        self.cl = m.camera("d435_depth" if self.d435 else "stereo_left").id
        if self.d435:
            from robot_model import d435_view
            self.DEPTH_WH = d435_view(p)[:2]            # portrait (p.d435_roll_deg 90): on its side
        self.cw = m.camera("arm_wrist").id
        # the left camera off its calibration (a small rotation about a random axis)
        ax = self.rng.normal(size=3)
        ax /= np.linalg.norm(ax)
        ang = math.radians(cam_err_deg) * self.rng.uniform(0.5, 1.0)
        Rerr = np.zeros(9)
        mujoco.mju_quat2Mat(Rerr, np.array([math.cos(ang / 2), *(math.sin(ang / 2) * ax)]))
        mr.cam_quat[self.cl] = _mat_quat(_quat_mat(m.cam_quat[self.cl]) @ Rerr.reshape(3, 3))
        W, H = self.DEPTH_WH
        Ww, Hw = self.WRIST_WH
        for wh in (self.DEPTH_WH, self.WRIST_WH):
            mr.vis.global_.offwidth = max(mr.vis.global_.offwidth, wh[0])
            mr.vis.global_.offheight = max(mr.vis.global_.offheight, wh[1])
        self.ren_d = mujoco.Renderer(mr, H, W)
        self.ren_d.enable_depth_rendering()
        self.ren_w = mujoco.Renderer(mr, Hw, Ww)
        self.ren_c = None                               # the depth camera in colour: made on first use
        fy = (H / 2) / math.tan(math.radians(m.cam_fovy[self.cl]) / 2)
        self.Kd = (fy, fy, W / 2, H / 2)
        fyw = (Hw / 2) / math.tan(math.radians(m.cam_fovy[self.cw]) / 2)
        self.Kw = (fyw, fyw, Ww / 2, Hw / 2)
        self.noise = None                               # depth_noise.D435Noise for the D435
        if self.d435:
            from dataclasses import replace
            import depth_noise
            from robot_model import D435
            self.f_match, self.b = fy, D435["baseline"]     # it matches at the mode it streams
            self.z_min, self.z_max = D435["min_z_848"] * max(W, H) / 848, 10.0
            disp_sigma, dropout = 0.1 if disp_sigma is None else disp_sigma, 0.02 if dropout is None else dropout
            if noise not in ("realistic", "ideal"):
                raise ValueError(f"noise: realistic or ideal, not {noise!r}")
            base = depth_noise.D435Noise() if noise == "realistic" else depth_noise.IDEAL
            self.noise = replace(base, disp_sigma=disp_sigma, dropout=dropout, z_min=self.z_min, z_max=self.z_max)
            self.scale = self.rng.normal(0.0, self.noise.scale_sd) if self.noise.scale_sd > 0 else 0.0
            # the dark-surface term: each geom's albedo (its material's colour, else its own), by a segmentation render
            self.ren_s = None
            if self.noise.dark_p > 0:
                # a plain colour renderer drawn with MuJoCo's segment / ID-colour flags (Nov 26): Renderer's own
                # segmentation mode rebuilds its segment-id table in Python from every scene geom each frame (80-130
                # ms a frame, more than the render); the table only changes with the scene's geom list, so it is
                # kept (_seg_lut) and the albedo read straight through it
                self.ren_s = mujoco.Renderer(mr, H, W)
                rgba = np.where((mr.geom_matid >= 0)[:, None], mr.mat_rgba[np.maximum(mr.geom_matid, 0)], mr.geom_rgba)
                self.albedo = np.r_[rgba[:, :3].mean(axis=1), 1.0]     # the last: no geom (background)
                self._lut, self._lut_key = None, None
        else:
            self.f_match = 2 * fy                       # the matcher runs on the full 1280 x 800 pair
            self.b = p.camera_baseline
            disp_sigma, dropout = 0.25 if disp_sigma is None else disp_sigma, 0.03 if dropout is None else dropout
        self.disp_sigma, self.dropout = disp_sigma, dropout
        self.n_depth = self.n_wrist = 0
        self.ms: list = []

    def _sync(self, qpos=None):
        self.dr.qpos[:] = self.d.qpos if qpos is None else qpos
        mujoco.mj_kinematics(self.mr, self.dr)
        mujoco.mj_camlight(self.mr, self.dr)

    # Nov 26: the renders before any noise. The noise (self.rng) is always applied here, so a remote renderer (the ROS
    # bridge's Windows render server, sim_render.py: WSL renders on the CPU) gives the same frames, draw for draw
    remote = None                                       # an object with raw(kind, qpos), or None: render here
    RAW = ("depth", "albedo", "wrist", "color")

    def raw(self, kind: str, qpos=None) -> np.ndarray:
        """kind "depth" (float32 m, DEPTH_WH), "albedo" (float64, the dark-surface term's), "wrist" / "color" (uint8
        rgb), rendered at qpos (default: the sim's now), here or by self.remote (dropped if it fails)."""
        if self.remote is not None and qpos is None:
            try:
                return self.remote.raw(kind, self.d.qpos)
            except (OSError, ValueError) as e:
                print(f"sil_pick: remote render failed ({e}); rendering here", flush=True)
                self.remote = None
        self._sync(qpos)
        if kind == "depth":
            self.ren_d.update_scene(self.dr, camera=self.cl)
            return self.ren_d.render()
        if kind == "albedo":
            return self.seg_albedo()
        if kind == "wrist":
            self.ren_w.update_scene(self.dr, camera=self.cw)
            return self.ren_w.render()
        if kind == "color":
            if self.ren_c is None:
                W, H = self.DEPTH_WH
                self.ren_c = mujoco.Renderer(self.mr, H, W)
            self.ren_c.update_scene(self.dr, camera=self.cl)
            return self.ren_c.render()
        raise ValueError(f"raw: {kind!r} is not one of {self.RAW}")

    def depth(self) -> np.ndarray:
        w0 = time.perf_counter()
        z = self.raw("depth").astype(np.float64)
        fb = self.f_match * self.b
        if self.d435:
            import depth_noise
            albedo = None
            if self.ren_s is not None:
                albedo = self.raw("albedo")
            z = depth_noise.d435(z, self.Kd, self.f_match, self.b, self.rng, self.noise, albedo, self.scale,
                                 portrait=self.DEPTH_WH[0] < self.DEPTH_WH[1])
        else:
            disp = fb / np.maximum(z, 1e-3) + self.rng.normal(0, self.disp_sigma, z.shape)
            z = np.where(disp > 2.0, fb / np.maximum(disp, 1e-3), np.nan)
            z[self.rng.random(z.shape) < self.dropout] = np.nan
        self.n_depth += 1
        self.ms.append(1000 * (time.perf_counter() - w0))
        return z.astype(np.float32)

    def _seg_lut(self, scn) -> np.ndarray:
        """Segment id (as the ID colour packs it: scene geom index + 1, 0 = background) -> albedo; rebuilt when the
        scene's geom list changes (its count, or the first and last geoms' ids)."""
        n = scn.ngeom
        key = (n, (scn.geoms[0].objtype, scn.geoms[0].objid) if n else None,
               (scn.geoms[n - 1].objtype, scn.geoms[n - 1].objid) if n else None)
        if key != self._lut_key:
            lut = np.full(n + 2, self.albedo[-1])
            G = int(mujoco.mjtObj.mjOBJ_GEOM)
            for g in scn.geoms[:n]:
                if g.segid != -1 and g.objtype == G and g.objid >= 0:
                    lut[g.segid + 1] = self.albedo[g.objid]
            self._lut, self._lut_key = lut, key
        return self._lut

    def seg_albedo(self) -> np.ndarray:
        """The albedo of the geom under each depth pixel (the dark-surface term), from an ID-colour render."""
        r = self.ren_s
        r.update_scene(self.dr, camera=self.cl)
        scn = r.scene
        flags = scn.flags.copy()
        scn.flags[mujoco.mjtRndFlag.mjRND_SEGMENT] = True
        scn.flags[mujoco.mjtRndFlag.mjRND_IDCOLOR] = True
        img = r.render()
        np.copyto(scn.flags, flags)
        segid = img[..., 0].astype(np.int64) | (img[..., 1].astype(np.int64) << 8) | (img[..., 2].astype(np.int64) << 16)
        lut = self._seg_lut(scn)
        return lut[np.minimum(segid, len(lut) - 1)]

    def wrist(self) -> np.ndarray:
        w0 = time.perf_counter()
        img = self.raw("wrist").astype(np.float32)
        img += self.rng.normal(0, 2.0, img.shape)
        self.n_wrist += 1
        self.ms.append(1000 * (time.perf_counter() - w0))
        return np.clip(img, 0, 255).astype(np.uint8)

    def color(self) -> np.ndarray:
        """The depth camera's view in colour (rgb8 at DEPTH_WH, 2 levels of noise): pixel for pixel its depth's."""
        w0 = time.perf_counter()
        img = self.raw("color").astype(np.float32)
        img += self.rng.normal(0, 2.0, img.shape)
        self.ms.append(1000 * (time.perf_counter() - w0))
        return np.clip(img, 0, 255).astype(np.uint8)

    def close(self):
        self.ren_d.close()
        self.ren_w.close()
        if getattr(self, "ren_s", None) is not None:
            self.ren_s.close()
        if self.ren_c is not None:
            self.ren_c.close()


class SilPick:
    def __init__(self, n: int = 4, objects: str = "toys", seed: int = 0, cam_err_deg: float = 0.3,
                 joint_err_deg: float = 1.0, verbose: bool = False, params: PickParams | None = None,
                 spread: float = 1.2, world: str = "arena", arm_config: str | None = None, placed=None,
                 fixed_base: bool = False, arm_touch: bool = False, **param_kw):
        """placed: [(name, x, y, yaw deg)] the things exactly there in the robot's frame at the start (x ahead, y left;
        the arena only) instead of n scattered from the set. fixed_base: the task's (PickParams.fixed_base: the base
        never drives). arm_touch: every arm link touches the things, not only the finger pads (a palm or wrist that
        knocks a neighbour or a tall thing's top does here; studies/grasp_bench.py)."""
        self.verbose = verbose
        names = list(arm_objects.SETS[objects]) * 3
        rng = np.random.default_rng(seed)
        names = names[:n] if objects in arm_objects.EXACT else [names[k] for k in rng.permutation(len(names))[:n]]
        if placed is not None:
            names, n = [pl[0] for pl in placed], len(placed)
        if placed is not None and world == "house":
            raise ValueError("placed: the arena only")
        if world == "house":
            # the ROS bridge's arm world (bridge_core.ARM_AREA): the v7 house, the robot at its start facing +x, the
            # things in the hallway and the living room ahead (rugs, a runner, the floors' edges)
            import house
            from bridge_core import ARM_AREA
            from robot_export import arm_robot
            objs = arm_objects.scatter(names, ARM_AREA[0], ARM_AREA[1], seed=seed, keep_out=(house.START[:2], 0.5))
            self.p = p = house.house_params("v7", **{**arm_robot("d435" if param_kw.get("depth_camera") == "d435" else "stereo"),
                                                      **param_kw}, floor_objects=objs)
            start = house.START
        else:
            # the robot at HOME facing -x (thrower_xy sets its heading); the things scattered ahead and around it
            ahead = (HOME[0] - 0.9, HOME[1])
            if placed is not None:                      # the robot faces -x: its frame's (x, y) is the world's (-x, -y)
                objs = arm_objects.objects_for(names, [(HOME[0] - x, HOME[1] - y) for _, x, y, _ in placed],
                                               [180.0 + yaw for *_, yaw in placed])
            else:
                objs = arm_objects.scatter(names, ahead, spread, seed=seed, keep_out=(HOME, 0.45))
            # the arena's netting (its ropes 5 cm up look like things on the floor) well outside the tidy's 2 m
            self.p = p = arm_params(home_xy=HOME, thrower_xy=(-2.0, 0.0), area_size=(9.0, 9.0), floor_objects=objs,
                                    **param_kw)
            start = None
        self.m = build_model(p)
        if arm_touch:                                   # the arm's links (contype 2) on the things too
            for k in range(len(p.floor_objects)):
                for g in range(self.m.ngeom):
                    nm = mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
                    if nm == f"obj{k}" or nm.startswith(f"obj{k}_"):
                        self.m.geom_conaffinity[g] |= 2
        self.d = mujoco.MjData(self.m)
        if start is not None:
            adr = self.m.joint("base").qposadr[0]
            yaw = math.radians(start[2])
            self.d.qpos[adr:adr + 7] = [start[0], start[1], 0.004, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        mujoco.mj_forward(self.m, self.d)
        self.robot = r = SilRobot(self.m, self.d, p, seed=seed)
        self.pose0 = r.pose().copy()
        self.names = names
        self.link = SimLink(r, seed=seed)
        self.bus_sim = ServoBusSim(r.arm, joint_err_deg=joint_err_deg, seed=seed)
        # the robot's own config for its depth camera (robot_export: robot_arm.json, or robot_arm_d435.json; a study's
        # arm_config for a camera elsewhere, robot_export.arm_json of its params)
        self.kin = ArmKinematics(ArmConfig(arm_config or config_path("d435" if p.depth_camera == "d435" else "")))
        # the arm as on the robot (design.md 11): omni_cpp's C++ driver on the servo bus plays whole motions;
        # the task's wants reach it as arm_brain sends them (brain_core.MotionSync)
        self.driver = CppArmDriver(self.bus_sim, self.kin.cfg.path)
        missing = self.driver.connect()
        if missing:
            raise RuntimeError(f"arm servos {missing} didn't answer")
        self.sync = MotionSync()
        self.t_healthy = 0.0
        self.cams = PickCameras(self.m, self.d, p, seed=seed, cam_err_deg=cam_err_deg)
        self.task = TidyTask(self.kin, params, log=self._log, fixed_base=fixed_base)
        ao = self.kin.cfg.arm_out
        self.mux = ModeMux("PICK", arm_out_caps=(ao["speed_cap"], ao["a_cap"]))
        self.pose = (0.0, 0.0, 0.0)
        self.out = None
        self.t_cmd = self.t_task = 0.0
        self.depth = self.wrist = None
        self.n_objects = n
        self.wall = 0.0
        self.max_tilt = 0.0

    def _log(self, msg: str):
        if self.verbose:
            print(f"[{self.d.time:7.2f}s] {msg}")

    def step(self):
        d = self.d
        t = d.time
        for msg in self.link.poll(t):
            if isinstance(msg, State):
                self.pose = (msg.x, msg.y, msg.yaw)
        if t >= self.t_task - 1e-9:
            self.t_task = t + 0.02
            # the driver's cycle (read, play, write), then the brain's step on its joint states, as on the robot
            hw = self.driver.cycle(t)
            st = state_from_joints(t, hw.q, hw.dq, hw.load)
            if hw.ok:
                self.t_healthy = t
            elif t - self.t_healthy > HEALTH_GRACE and self.task.state != "DONE":
                self.task.state, self.task.done_reason = "DONE", "servo feedback"   # arm_brain: stop, hold
                self.driver.command(HOLD)
            if self.out is not None and self.out.want_depth:
                self.depth = DepthFrame(t, self.cams.depth(), self.cams.Kd, self.task.T_base_cam)
            if self.out is not None and self.out.want_wrist:
                self.wrist = wrist_frame(self.kin, t, self.cams.wrist(), self.cams.Kw, st.q)
            self.out = self.task.step(t, Inputs(self.pose, st, self.depth, self.wrist))
            for cmd, times, wps, linear in self.sync.commands(self.task, t):
                self.driver.command(cmd, times, wps, linear)
            self.mux.arm_out = hw.tool_out                   # the driver's /arm/out
        if t >= self.t_cmd - 1e-9:
            self.t_cmd = t + 0.01
            self.link.send(self.mux.command(self.link.host.sync, pick=self.out.twist if self.out else None), t)
        self.robot.step()
        if int(t * 2000) % 100 == 0:
            qb = d.sensor("base_quat").data
            self.max_tilt = max(self.max_tilt, math.degrees(math.acos(min(1.0, 1 - 2 * (qb[1] ** 2 + qb[2] ** 2)))))

    def odom_xy(self, P) -> np.ndarray:
        """World points in the odom frame (the robot's start)."""
        x0, y0, a = self.pose0
        d = np.asarray(P)[:, :2] - (x0, y0)
        c, s = math.cos(a), math.sin(a)
        return np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], axis=1)

    def in_bin(self) -> list:
        """Each object: in the bin (the truth, robot frame)?"""
        b = self.m.body("base").id
        R, pb = self.d.xmat[b].reshape(3, 3), self.d.xpos[b]
        cx, cy, cz = self.kin.cfg.bin["centre"]
        L, W, H = self.kin.cfg.bin["size"]
        out = []
        for P in arm_objects.positions(self.m, self.d):
            x, y, z = R.T @ (P - pb)
            out.append(bool(abs(x - cx) < L / 2 and abs(y - cy) < W / 2 and cz < z < cz + H + 0.03))
        return out

    def run(self, t_max: float = 400.0, view: bool = False):
        w0 = time.perf_counter()
        viewer = None
        if view:
            import mujoco.viewer
            viewer = mujoco.viewer.launch_passive(self.m, self.d, show_left_ui=False, show_right_ui=False)
        self.task.start(self.d.time)
        if self.verbose:
            od = self.odom_xy(arm_objects.positions(self.m, self.d))
            print("objects (odom, truth): " + ", ".join(f"{n} ({x:.2f}, {y:.2f})" for n, (x, y) in zip(self.names, od)))
        s0, w_view = self.d.time, 0.0
        while self.task.state != "DONE" and self.d.time < t_max:
            self.step()
            if viewer is not None:
                if not viewer.is_running():
                    break
                now = time.perf_counter()
                if now - w_view > 1 / 30:
                    w_view = now
                    viewer.sync()
                ahead = (self.d.time - s0) - (now - w0)
                if ahead > 0.002:
                    time.sleep(ahead)
        self.wall = time.perf_counter() - w0
        if viewer is not None:
            self.cams.close()
            viewer.close()
        return self.summary()

    def summary(self) -> dict:
        ib = self.in_bin()
        return dict(objects=self.n_objects, in_bin=int(sum(ib)), task_picked=self.task.picked, task_failed=self.task.failed,
                    task_skipped=self.task.skipped,
                    reason=self.task.done_reason, t=round(self.d.time, 1), wall=round(self.wall, 1),
                    depth_frames=self.cams.n_depth, wrist_frames=self.cams.n_wrist,
                    render_ms=round(float(np.median(self.cams.ms)), 1) if self.cams.ms else None,
                    max_tilt_deg=round(self.max_tilt, 2), bus_errors=self.bus_sim.n_errors, events=self.task.events)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=4)
    ap.add_argument("--set", default="toys", choices=list(arm_objects.SETS))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--view", action="store_true")
    ap.add_argument("--t-max", type=float, default=400.0)
    ap.add_argument("--world", default="arena", choices=("arena", "house"))
    ap.add_argument("--camera", default="d435", choices=("stereo", "d435"),
                    help="the depth camera: the RealSense D435 on the arm riser (the arm robot's, design.md 4.11), or the "
                         "head's stereo pair (the parked catch robot's; earlier arm results)")
    a = ap.parse_args()
    kw = dict(depth_camera="d435") if a.camera == "d435" else {}
    g = SilPick(a.n, a.set, a.seed, verbose=True, world=a.world, **kw)
    s = g.run(a.t_max, a.view)
    print({k: v for k, v in s.items() if k != "events"})


if __name__ == "__main__":
    main()
