"""Calibration (calibration.py) and the launcher fit, part of missions.Console. ROS-free."""

from __future__ import annotations

import numpy as np

from omni_console.console_defs import (LAUNCHER_RPMS, Reply)  # noqa: F401

MOUNTED = ("laser", "imu_link", "d435_link")    # the sensors the mounts run places (mount_cal.DEFAULT_PRIORS)


class CalibMixin:
    def calib_state(self) -> dict:
        c = self.calib_run
        if c is not None and c.proc in ("mounts", "board"):
            c = None                                             # its sensors section shows those (mounts_state)
        return dict(results=self.calib_results, shots=self.calib_shots, rpms=list(LAUNCHER_RPMS),
                    run=None if c is None else dict(proc=c.proc, phase=c.phase, text=c.text(), odom=c.odom,
                                                    result=c.result))

    def _calib_save(self, proc: str, result: dict):
        self.calib_results.setdefault(proc, []).append(dict(result, t=round(self.wall_time(), 1)))
        self.calib_results[proc] = self.calib_results[proc][-20:]
        self.calib_changed = True
        self.event("info", f"Calibration ({proc}): {result.get('summary', 'saved')}")

    def wall_time(self) -> float:
        import time
        return time.time()

    # -- sensors and odometry (mount_cal.py: the Calibrate tab's first section) ------------------------------------
    mounts_dir = "~/.omni/calibration"      # omni_calib's store; the node sets <state_dir>/calibration
    mounts_raw_dir = "~/omni_data/mounts"   # every run's raw data, for a second look on the PC

    def _mounts_store(self):
        from omni_calib.results import Store
        return Store(self.mounts_dir)

    def mounts_priors(self) -> dict:
        from omni_console.mount_cal import DEFAULT_PRIORS
        import json
        from pathlib import Path
        f = Path(self.mounts_dir).expanduser() / "mount_priors.json"
        try:
            d = json.loads(f.read_text())
            return {k: d.get(k, v) for k, v in DEFAULT_PRIORS.items()}
        except (OSError, ValueError):
            return {k: dict(v) for k, v in DEFAULT_PRIORS.items()}

    def mounts_state(self) -> dict:
        c = self.calib_run
        mine = c is not None and getattr(c, "proc", "") in ("mounts", "board")
        boards = getattr(self, "mount_boards", [])
        try:
            st = self._mounts_store()
            runs = {k: st.runs(f"{k}_mount")[-8:] for k in MOUNTED}
            runs["odometry"] = st.runs("odometry")[-8:]
        except Exception as e:                                   # noqa: BLE001
            runs, st = {}, None
            self.event("warn", f"Sensor mounts: the store can't be read ({e})")
        plane = getattr(self, "mount_plane", None)
        return dict(priors=self.mounts_priors(), runs=runs,
                    boards=[dict(gap_mm=[round(1000 * g, 1) for g in b["gap_m"]], wall_m=b["wall_m"], foot=b["foot"],
                                 top=b["top"], t=b["t"]) for b in boards],
                    plane=None if plane is None else {k: plane[k] for k in ("z", "roll", "pitch", "rms_m", "n",
                                                                           "places", "sigma_z_m", "sigma_tilt_deg")},
                    applied=getattr(self, "mounts_applied", None),
                    run=None if not mine else dict(proc=c.proc, phase=c.phase, text=c.text(),
                                                   progress=round(c.progress(), 3), error=c.error))

    def _mounts_finish(self):
        """Called from drive_output each tick while a mounts / board run is on: starts the solve, saves what it gave."""
        c = self.calib_run
        if c.proc == "mounts" and c.phase == "solving" and c._thread is None:
            c.board_plane = getattr(self, "mount_plane", None)
            c.start_solve()
        if c.phase in ("done", "failed") and not getattr(c, "saved", False):
            c.saved = True
            if c.phase == "failed":
                self.event("warn", f"Sensor mounts: {c.error}")
                return
            if c.proc == "board":
                self.mount_boards = getattr(self, "mount_boards", []) + [c.result]
                self._mounts_fit_plane()
                return
            try:
                c.save_raw(self.mounts_raw_dir)
            except Exception as e:                               # noqa: BLE001
                self.event("warn", f"Sensor mounts: raw data not saved ({e})")
            st = self._mounts_store()
            for child in MOUNTED:
                f = c.result.get(child)
                if f is None:                                    # the D435 without depth: said, not failed
                    if child == "d435_link":
                        self.event("info", f"Sensor mounts: D435 not measured ({c.result.get('camera_note', '')})")
                    continue
                m = f["measured"]
                if child == "laser":
                    metrics = dict(circle_rms_mm=max(s["circle_rms_mm"] for s in m["spins"]),
                                   centre_spread_mm=m["centre_spread_mm"], legs_spread_deg=m["legs_spread_deg"],
                                   icp_rms_mm=m["icp_rms_mm"])
                elif child == "d435_link":
                    # the floor flat and the same at every heading; the walls on the lidar's lines, both halves agreeing
                    # (a run with no walls in view keeps the drawing's x, y, yaw and fails on the wall terms)
                    metrics = dict(floor_rms_mm=m["floor_rms_mm"], tilt_rms_deg=m["tilt_rms_deg"],
                                   height_spread_mm=m["height_spread_mm"],
                                   wall_rms_mm=m.get("wall_rms_mm", float("nan")),
                                   halves_apart_mm=max(m.get("halves_apart_mm", [float("nan")])),
                                   halves_apart_deg=m.get("halves_apart_deg", float("nan")))
                else:
                    # judged on its heading's uncertainty (one leg can be several degrees off) and its rest fit; a
                    # lever arm too uncertain keeps the drawing's x, y instead of failing the run (mounts.solve_imu)
                    metrics = dict(rest_rms=m["rest_rms"], yaw_sigma_deg=f["sigma"].get("yaw_deg") or float("nan"),
                                   gyro_scale_err=abs(m.get("gyro_scale", float("nan")) - 1.0))
                prior = self.mounts_priors()[child]
                st.add(f"{child}_mount", f"{child}_mount", dict(frame=f, drawing=prior), metrics,
                       method=f"console sensor mounts run, {c.result['stations']} stations")
            od = c.result.get("odometry")
            if od:
                nums = {k: od[k] for k in ("k_x_spread", "k_y_spread", "k_turn_spread", "rms_mm")
                        if isinstance(od.get(k), (int, float))}
                st.add("odometry", "odometry", od, nums, method="console calibration run: legs and turns against the lidar")
                self.event("info", f"Odometry: {od['summary']}")
            self.event("info", "Sensor mounts: " + "; ".join(
                f"{k} at ({', '.join(f'{1000 * v:.0f}' for v in c.result[k]['xyz'])}) mm, "
                + (f"pitch {c.result[k]['rpy_deg'][1]:+.1f}, " if k == "d435_link" else "")
                + f"yaw {c.result[k]['rpy_deg'][2]:+.1f} deg" for k in MOUNTED if c.result.get(k)))

    def _mounts_fit_plane(self):
        from omni_calib import mounts as M
        obs = [o for b in getattr(self, "mount_boards", []) for o in b["obs"]]
        dists = {round(float(np.median(o["range"])), 1) for o in obs}
        if len(obs) >= 4 and len(dists) >= 2:
            self.mount_plane = M.scan_plane(obs)
        else:
            self.mount_plane = None

    def _mounts(self, verb: str, a: dict) -> Reply:
        import json
        import math
        from pathlib import Path
        from omni_console.mount_cal import BoardRun, MountRun
        if verb == "calib_mounts":
            return Reply(True, "", self.mounts_state())
        if verb == "calib_mounts_start":
            if self.odom_pose is None:
                return Reply(False, "No odometry from the robot yet")
            r = self._enter("CALIBRATE", "Calibrating: sensor mounts", "info")
            self.calib_run = MountRun(self.mounts_priors())
            return Reply(True, r.message, self.mounts_state(), r.effects)
        if verb == "calib_board":
            if self.odom_pose is None:
                return Reply(False, "No odometry from the robot yet")
            laser = self._mounts_store().latest("laser_mount")
            yaw = math.radians((laser["value"]["frame"]["rpy_deg"] if laser else
                                self.mounts_priors()["laser"]["rpy_deg"])[2])
            try:
                run = BoardRun(float(a["foot"]), float(a["top"]), yaw)
            except (KeyError, ValueError) as e:
                return Reply(False, str(e))
            r = self._enter("CALIBRATE", "Calibrating: the scan plane", "info")
            self.calib_run = run
            return Reply(True, r.message, self.mounts_state(), r.effects)
        if verb == "calib_board_clear":
            self.mount_boards, self.mount_plane = [], None
            return Reply(True, "Board measurements cleared", self.mounts_state())
        if verb == "calib_priors":
            pri = self.mounts_priors()
            for k in MOUNTED:
                if k in a:
                    v = a[k]
                    xyz, rpy = [float(x) for x in v["xyz"]], [float(x) for x in v["rpy_deg"]]
                    if len(xyz) != 3 or len(rpy) != 3 or max(abs(x) for x in xyz) > 1.0:
                        return Reply(False, f"{k}: x, y, z in metres (within 1 m of base_link) and roll, pitch, yaw")
                    pri[k] = dict(xyz=xyz, rpy_deg=rpy)
            f = Path(self.mounts_dir).expanduser() / "mount_priors.json"
            f.parent.mkdir(parents=True, exist_ok=True)
            f.write_text(json.dumps(pri, indent=1))
            return Reply(True, "Drawn poses saved", self.mounts_state())
        if verb == "calib_mounts_use":
            # the last passed run of each, with the drawing it was compared to, for robot_frames (its next start)
            st = self._mounts_store()
            out = {}
            for child in MOUNTED:
                r = st.latest(f"{child}_mount")
                if r:
                    fr = r["value"]["frame"]
                    d = r["value"].get("drawing")
                    out[child] = dict(xyz=fr["xyz"], quat=fr["quat"], sigma=fr.get("sigma", {}),
                                      drawing=None if d is None else dict(xyz=d["xyz"], rpy_deg=d["rpy_deg"]))
            if not out:
                return Reply(False, "No passed run to use yet")
            f = Path(self.mounts_dir).expanduser() / "frames.json"
            f.write_text(json.dumps(out, indent=1))
            self.mounts_applied = dict(t=round(self.wall_time(), 1), frames=sorted(out), path=str(f))
            return Reply(True, f"Saved for robot_frames ({', '.join(sorted(out))}): restart the robot step to use them",
                         self.mounts_state())
        return Reply(False, f"Unknown command '{verb}'")

    def _calib(self, verb: str, a: dict) -> Reply:
        from omni_console.calibration import PROCS, DriveCal, launcher_fit
        if verb in ("calib_mounts", "calib_mounts_start", "calib_board", "calib_board_clear", "calib_priors",
                    "calib_mounts_use"):
            return self._mounts(verb, a)
        if verb == "calib":
            return Reply(True, "", self.calib_state())
        if verb == "calib_start":
            proc = str(a["proc"])
            if proc not in ("odom_line", "odom_spin", "imu_level"):
                return Reply(False, f"'{proc}' isn't a driving calibration (one of odom_line, odom_spin, imu_level)")
            if self.odom_pose is None:
                return Reply(False, "No odometry from the robot yet")
            r = self._enter("CALIBRATE", f"Calibrating: {proc}", "info")
            self.calib_run = DriveCal(proc, self.values["calib.distance"], int(self.values["calib.turns"]))
            return Reply(True, r.message, self.calib_state(), r.effects)
        if verb == "calib_measure":
            c = self.calib_run
            if c is None:
                return Reply(False, "No calibration is waiting for a measurement")
            res = c.measured(float(a["value"]))
            self._calib_save(c.proc, res)
            self.task = f"Calibration done: {res['summary']}"
            return Reply(True, res["summary"], self.calib_state())
        if verb == "calib_shot":
            if self.mission != "THROWER":
                return Reply(False, "The launcher calibration runs in the Thrower bench mode: press 'Take control'")
            d = float(a["distance_m"])
            if not 0.3 < d < 15:
                return Reply(False, "The landing distance in metres, from the robot's centre")
            shot = dict(rpm=float(a.get("rpm", self.thrower["rpm"])), tilt_deg=float(a.get("tilt_deg", self.thrower["tilt"])),
                        distance_m=d)
            if shot["rpm"] <= 0:
                return Reply(False, "The flywheels were off: set the rpm and fire first")
            self.calib_shots.append(shot)
            return Reply(True, f"Shot {len(self.calib_shots)}: {shot['rpm']:.0f} rpm, {d:.2f} m", self.calib_state())
        if verb == "calib_fit":
            from omni_catch.flight import BallFlight
            from omni_catch.robot_config import RobotConfig
            rc = RobotConfig()
            b = rc.ball
            fl = BallFlight(b["mass"], b["radius"], b["drag_cd"], b["air_density"], b["air_viscosity"])
            res = launcher_fit(self.calib_shots, rc, fl)
            self._calib_save("launcher", res)
            self.calib_shots = []
            return Reply(True, res["summary"], self.calib_state())
        if verb == "calib_record":
            proc = str(a["proc"])
            if proc not in PROCS:
                return Reply(False, f"No calibration '{proc}'")
            v = float(a["value"])
            self._calib_save(proc, dict(value=v, note=str(a.get("note", ""))[:200],
                                        summary=f"{proc}: {v:g}" + (" ms" if proc == "camera_latency" else "")))
            return Reply(True, "Recorded", self.calib_state())
        if verb == "calib_clear":
            proc = str(a.get("proc", ""))
            if proc == "shots":
                self.calib_shots = []
            elif self.calib_results.pop(proc, None) is not None:
                self.calib_changed = True
            return Reply(True, "Cleared", self.calib_state())
        return Reply(False, f"Unknown command '{verb}'")
