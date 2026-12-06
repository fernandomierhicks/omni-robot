"""The PC's SLAM job (Dec 5, Fernando: "add the capability now: when I enable PC SLAM it overrides the robot's; if the
robot doesn't hear from the PC's SLAM it falls back to its own"). omni_console's host_agent (role pc) runs it on the
robot's request (/omni/pc/request, the console's "SLAM on: PC"):

  pc_relay (pc_relay_node.py) + slam_toolbox named /offload/slam, with /tf, /tf_static remapped to /offload/*, its map
  on /offload/map, from the robot's own parameter files (omni_bringup stack.slam_params: the same scan, range and
  profile), localizing on the same saved map at the robot's pose, or mapping from the same start

A saved map is read from maps_dir (in the sim, the same machine's); on a real robot it is copied from the robot over
ssh first (robot_ssh, e.g. omni-cam: its ~/omni_ws/maps) into cache_dir. A job that can't start says why (state
"failed", detail) and the robot keeps its own SLAM. Processes run in their own sessions, stopped with SIGINT then
SIGKILL, like the console's slam_toolbox.
"""
from __future__ import annotations

import os
import signal
import subprocess
import threading
import time
from pathlib import Path

NODE = "/offload/slam"


def same(a, b) -> bool:
    """Two requests for the same job (the pose may move on: only the map and mode count, and on/off)."""
    if not a or not b:
        return not a and not b
    return (a.get("mode"), a.get("map"), bool(a.get("sim_time"))) == (b.get("mode"), b.get("map"), bool(b.get("sim_time")))


def slam_param_doc(text: str, mode: str, map_base: str | None, pose, sim_time: bool) -> dict:
    """The PC's slam_toolbox parameters from the robot's file text (a slam_toolbox: ros__parameters: document)."""
    import yaml
    doc = yaml.safe_load(text)
    p = dict(doc["slam_toolbox"]["ros__parameters"])
    p.update(use_sim_time=bool(sim_time), enable_interactive_mode=False, map_name="/offload/map")
    if mode == "localization":
        x, y, yaw = (float(v) for v in (pose or (0.0, 0.0, 0.0)))
        p.update(map_file_name=str(map_base), map_start_pose=[round(x, 3), round(y, 3), round(yaw, 4)])
    return {NODE: {"ros__parameters": p}}


class PcSlam:
    def __init__(self, log, run_dir, maps_dir, cache_dir, robot_ssh: str = "", robot_maps: str = "~/omni_ws/maps",
                 profile: str = "full", scan_range: float = 6.0, lifecycle_up=None):
        self.log = log
        self.run_dir, self.maps_dir, self.cache_dir = Path(run_dir), Path(maps_dir), Path(cache_dir)
        self.robot_ssh, self.robot_maps = robot_ssh, robot_maps
        self.profile, self.scan_range = profile, scan_range
        self.lifecycle_up = lifecycle_up            # (node, timeout_s) -> bool: configure + activate
        self.req = None                             # the job asked for (None: off)
        self.status, self.detail = "off", ""
        self.procs = {}
        self.t_start = None
        self.lock = threading.Lock()
        self.run_dir.mkdir(parents=True, exist_ok=True)

    # -- the robot's request ---------------------------------------------------------------------------------------
    def want(self, req: dict | None):
        req = req if req and req.get("on") else None
        if same(req, self.req) and (req is None or self.status in ("starting", "running")):
            return
        self.req = req
        threading.Thread(target=self._apply, args=(req,), daemon=True).start()

    def _apply(self, req):
        with self.lock:
            self._stop()
            if req is None:
                self.status, self.detail = "off", ""
                return
            self.status, self.detail, self.t_start = "starting", "", time.time()
            try:
                self._start(req)
                self.status = "running"
                self.log(f"PC SLAM running: {req.get('mode')}{' on ' + req['map'] if req.get('map') else ''}")
            except Exception as e:                  # noqa: BLE001 (any failure is reported, the robot keeps its own)
                self.status, self.detail = "failed", str(e)
                self.log(f"PC SLAM failed: {e}")
                self._stop()

    def map_base(self, name: str) -> Path:
        """The saved map's files on this PC (fetched from the robot when not here)."""
        local = self.maps_dir / name
        if (local.with_suffix(".posegraph")).is_file() and (local.with_suffix(".data")).is_file():
            return local
        cached = self.cache_dir / name
        if not self.robot_ssh:
            raise RuntimeError(f"no copy of map '{name}' on the PC ({self.maps_dir}) and no robot_ssh to fetch it")
        self.cache_dir.mkdir(parents=True, exist_ok=True)
        for ext in (".posegraph", ".data"):
            src = f"{self.robot_ssh}:{self.robot_maps}/{name}{ext}"
            r = subprocess.run(["scp", "-q", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", src,
                                str(cached.with_suffix(ext))], capture_output=True, text=True, timeout=60)
            if r.returncode != 0:
                raise RuntimeError(f"couldn't copy {src}: {(r.stderr or r.stdout).strip()[-200:]}")
        return cached

    def _start(self, req):
        import yaml
        from omni_bringup import stack
        mode = req.get("mode") or "localization"
        base = self.map_base(req["map"]) if mode == "localization" else None
        tmp = stack.slam_params(f"slam_{mode}.yaml", "/scan_filtered", self.scan_range, self.profile)
        text = Path(tmp).read_text()
        os.unlink(tmp)
        params = self.run_dir / "pc_slam.yaml"
        params.write_text(yaml.safe_dump(slam_param_doc(text, mode, base, req.get("pose"), req.get("sim_time")),
                                         sort_keys=False))
        sim = f"use_sim_time:={'true' if req.get('sim_time') else 'false'}"
        self._launch("relay", ["ros2", "run", "omni_slam", "pc_relay", "--ros-args", "-p", sim])
        exe = "localization_slam_toolbox_node" if mode == "localization" else "async_slam_toolbox_node"
        self._launch("slam", ["ros2", "run", "slam_toolbox", exe, "--ros-args", "-r", "__ns:=/offload",
                              "-r", "__node:=slam", "--params-file", str(params), "--disable-rosout-logs",
                              "-r", "/tf:=/offload/tf", "-r", "/tf_static:=/offload/tf_static"])
        time.sleep(1.0)
        for name, p in self.procs.items():
            if p.poll() is not None:
                raise RuntimeError(f"{name} exited at start (log {self.run_dir / (name + '.log')})")
        if self.lifecycle_up is not None and not self.lifecycle_up(NODE, 30.0):
            raise RuntimeError("slam_toolbox didn't activate in 30 s (log " + str(self.run_dir / "slam.log") + ")")

    def _launch(self, name, cmd):
        out = open(self.run_dir / f"{name}.log", "ab")
        self.procs[name] = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                            start_new_session=True)

    def _stop(self):
        procs, self.procs = self.procs, {}
        for p in procs.values():
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        t_end = time.monotonic() + 8.0
        for p in procs.values():
            try:
                p.wait(timeout=max(0.1, t_end - time.monotonic()))
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass

    # -- what the robot sees ---------------------------------------------------------------------------------------
    def state(self) -> dict:
        if self.status == "running":
            dead = [n for n, p in self.procs.items() if p.poll() is not None]
            if dead:
                self.status, self.detail = "failed", f"{', '.join(dead)} exited"
        r = self.req or {}
        return dict(state=self.status, detail=self.detail, mode=r.get("mode"), map=r.get("map"),
                    up_s=None if self.status != "running" or self.t_start is None
                    else round(time.time() - self.t_start))

    def shutdown(self):
        with self.lock:
            self._stop()
        self.status = "off"
