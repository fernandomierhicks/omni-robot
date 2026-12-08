"""Moving the arm by hand from a computer (the console's Arm page; next, the AI's and the robot's own reach): a goal as
joint angles, a named or saved pose, or a tool pose (point, pitch, roll: kinematics' terms), planned clear of the
robot, the floor and the arm itself before anything moves; a preview of the path that is then what plays; straight
nudges of the tool; the gripper; saved poses. Self-collision is part of every check (kinematics.clear): there is no
switch to turn it off.

ROS-free: arm_brain wraps it (the verbs goto, preview, nudge, save_pose, delete_pose), the tests drive it directly.

  ArmManual.plan(req, here, t)    a goal request -> Plan (the motion, or why not)
  ArmManual.nudge(req, here, t)   a straight move of the tool by dx dy dz (base or tool frame), dpitch, droll
  ArmManual.gripper(gap, here, t) the gripper to a gap
  ArmManual.model()               what the page needs to draw the arm (the chain, capsules, the robot's keep-outs)

Requests: {"joints": [deg, ...]} (5 or 6; null keeps that joint), {"pose": {"x", "y", "z": m, "pitch", "roll": deg}}
(a missing pitch or roll keeps the present one), {"name": a named pose or a saved one}; any of them with "gap" (m:
the gripper too, opened or closed at the end) and "speed" (a fraction of the servos' no-load speed, SPEED_MIN..1).
"""

from __future__ import annotations

import json
import math
import os
import zlib
from dataclasses import dataclass, field

import numpy as np

from omni_arm import motion as mo
from omni_arm.kinematics import JOINTS, ArmKinematics, q_for_gap, gap_at

SPEED_MIN, SPEED_MAX = 0.05, 1.0
SPEED_DEFAULT = 0.25            # of the servos' no-load speed: a manual move's when the request names none
LIN_SPEED = 0.25                # m/s of the tool at speed 1 (a straight line at 0.25: 6 cm/s)
NUDGE_MAX = 0.10                # m: one nudge at most
NUDGE_ANG_MAX = math.radians(45.0)
PLAN_TIME = 5.0                 # s: the free search's budget when the vias find nothing
NAME_MAX = 40


@dataclass
class Plan:
    ok: bool
    why: str = ""
    label: str = ""
    how: str = ""                                  # direct | via | search | recovering | line | gripper
    target: np.ndarray | None = None
    times: list = field(default_factory=list)      # absolute (the node's clock), times[0] = when it was planned
    waypoints: list = field(default_factory=list)  # rad, 6 each; waypoints[0] = where it starts
    linear: bool = False                           # played as straight joint segments (a straight tool line)
    key: str = ""

    @property
    def t_end(self) -> float:
        return self.times[-1] if self.times else 0.0

    def public(self, kin: ArmKinematics) -> dict:
        """For /arm/state (and the page's preview): times from the start, joints in rad (the page animates them)."""
        d = dict(ok=self.ok, why=self.why, label=self.label, how=self.how, key=self.key)
        if self.ok:
            t0 = self.times[0]
            d.update(duration=round(self.t_end - t0, 2), linear=self.linear,
                     times=[round(t - t0, 3) for t in self.times],
                     waypoints=[[round(float(v), 4) for v in q] for q in self.waypoints])
        if self.target is not None:
            d["target"] = describe(kin, self.target)
        return d


def describe(kin: ArmKinematics, q) -> dict:
    """A pose as people read it: joints (deg), the tool point (mm), pitch and roll (deg), the gripper's gap (mm), the
    closest the arm's own links come (mm; negative overlaps, within kinematics.SELF_SLACK still allowed)."""
    q = np.asarray(q, float)
    p, pitch, roll = kin.pose(q)
    gap, pair = kin.self_check(q)
    ok, why = kin.clear(q)
    return dict(joints=[round(math.degrees(v), 1) for v in q], x=round(1000 * p[0], 1), y=round(1000 * p[1], 1),
                z=round(1000 * p[2], 1), pitch=round(math.degrees(pitch), 1), roll=round(math.degrees(roll), 1),
                gap_mm=round(1000 * gap_at(kin.cfg, float(q[5])), 1), self_mm=round(1000 * gap, 1), self_pair=pair,
                clear=ok, hits=why)


def _f(x, what: str) -> float:
    try:
        v = float(x)
    except (TypeError, ValueError):
        raise ValueError(f"{what}: not a number ({x!r})")
    if not math.isfinite(v):
        raise ValueError(f"{what}: not finite")
    return v


# Poses for the Arm page beside the tasks' own (Dec 5; rad, the gripper as it is): the zero pose (every joint 0: the
# calibration's, upper arm up, forearm and gripper forward) and the "look" pose turned left, right, up and down. In
# this model a positive pan turns the arm right. Each is offered only if clear on this arm (show_poses); all were clear
# on the robot and on a bench (floor_z 0.22) on Dec 5.
SHOW_POSES = {
    "zero": [0.0, 0.0, 0.0, 0.0, 0.0],
    "look_left": [-0.963, -0.609, -0.668, 1.102, 0.16],
    "look_right": [0.957, -0.609, -0.668, 1.102, 0.16],
    "look_up": [-0.3, -0.696, -0.668, 0.578, 0.16],
    "look_down": [-0.3, -0.609, -0.668, 1.626, 0.16],
}


def show_poses(kin: ArmKinematics, closed: float) -> dict:
    """SHOW_POSES that are clear on this arm (its keep-outs, the floor or a bench's table): name -> 6 joints."""
    out = {}
    for name, q5 in SHOW_POSES.items():
        q = np.array(list(q5) + [closed], float)
        if kin.clear(q)[0]:
            out[name] = q
    return out


class ArmManual:
    def __init__(self, kin: ArmKinematics, named: dict, store: str | None = None, plan_time: float = PLAN_TIME):
        self.kin = kin
        self.named = {k: np.asarray(v, float) for k, v in named.items()}
        self.store = store
        self.plan_time = plan_time
        self.saved: dict[str, list] = {}
        self._load()

    # -- saved poses ----------------------------------------------------------------------------------------------
    def _load(self):
        if not self.store or not os.path.exists(self.store):
            return
        try:
            raw = json.loads(open(self.store).read())
            self.saved = {str(k): [float(v) for v in q] for k, q in raw.get("poses", {}).items() if len(q) == 6}
        except (OSError, ValueError, AttributeError, TypeError):
            self.saved = {}

    def _write(self):
        if not self.store:
            return
        os.makedirs(os.path.dirname(self.store) or ".", exist_ok=True)
        tmp = self.store + ".tmp"
        with open(tmp, "w") as f:
            json.dump(dict(poses=self.saved, units="rad", joints=list(JOINTS)), f, indent=1)
        os.replace(tmp, self.store)

    def save(self, name: str, q) -> str:
        """"" when saved, else why not. A named pose's name can't be taken."""
        name = str(name).strip()
        if not name or len(name) > NAME_MAX:
            return f"a name of 1 to {NAME_MAX} characters"
        if name in self.named:
            return f"'{name}' is one of the arm's own poses"
        ok, why = self.kin.clear(q)
        if not ok:
            return f"this pose hits the {why}: not saved"
        self.saved[name] = [round(float(v), 5) for v in q]
        self._write()
        return ""

    def delete(self, name: str) -> str:
        if name not in self.saved:
            return f"no saved pose '{name}'"
        del self.saved[name]
        self._write()
        return ""

    # -- goals ------------------------------------------------------------------------------------------------------
    def resolve(self, req: dict, here) -> tuple[np.ndarray | None, str, str]:
        """(goal joints, label, why not)."""
        here = np.asarray(here, float)
        q = here.copy()
        if "name" in req:
            name = str(req["name"])
            if name in self.named:
                q = self.named[name].copy()
            elif name in self.saved:
                q = np.array(self.saved[name], float)
            else:
                return None, name, f"no pose named '{name}'"
            q[5] = here[5]                               # a pose moves the arm; the gripper only on "gap"
            label = name
        elif "joints" in req:
            js = list(req["joints"])
            if len(js) not in (5, 6):
                return None, "joints", "5 or 6 joint angles"
            for k, v in enumerate(js):
                if v is not None:
                    q[k] = math.radians(_f(v, JOINTS[k]))
            label = "joints"
        elif "pose" in req:
            p = req["pose"] or {}
            p0, pitch0, roll0 = self.kin.pose(here)
            pt = np.array([_f(p[k], k) if p.get(k) is not None else p0[i] for i, k in enumerate("xyz")])
            pitch = math.radians(_f(p["pitch"], "pitch")) if p.get("pitch") is not None else pitch0
            roll = math.radians(_f(p["roll"], "roll")) if p.get("roll") is not None else roll0
            sol = self.kin.ik_pose(pt, pitch, roll, seed=here)
            label = (f"tool at ({1000 * pt[0]:.0f}, {1000 * pt[1]:.0f}, {1000 * pt[2]:.0f}) mm, "
                     f"pitch {math.degrees(pitch):.0f}°, roll {math.degrees(roll):.0f}°")
            if sol is None:
                return None, label, "out of reach at that pitch and roll"
            q[:5] = sol[:5]
        else:
            return None, "", "a goal: joints, pose or name"
        if req.get("gap") is not None:
            q[5] = q_for_gap(self.kin.cfg, max(0.0, _f(req["gap"], "gap")))
        lo, hi = self.kin.lo, self.kin.hi
        out = [JOINTS[k] for k in range(6) if not lo[k] - 1e-6 <= q[k] <= hi[k] + 1e-6]
        if out:
            return None, label, f"outside its range: {', '.join(j.replace('_', ' ') for j in out)}"
        return q, label, ""

    @staticmethod
    def key_of(req: dict) -> str:
        """What a goal request asks for, speed aside: a preview and a goto of the same goal share it."""
        return json.dumps({k: req.get(k) for k in ("joints", "pose", "name", "gap")}, sort_keys=True, default=str)

    @staticmethod
    def speed(req: dict) -> float:
        s = req.get("speed")
        return SPEED_DEFAULT if s is None else min(SPEED_MAX, max(SPEED_MIN, _f(s, "speed")))

    def _clear_kw(self, here, label: str) -> dict:
        kin = self.kin
        in_bin = not kin.clear(here)[0] and kin.clear(here, allow_bin=True)[0]
        return dict(allow_bin=label == "drop" or in_bin)

    def plan(self, req: dict, here, t: float) -> Plan:
        """A goal planned from here (where the arm is commanded): Plan.ok with the waypoints and times to play, or
        why not. Nothing is clipped or bent: a goal that hits something, or with no clear way, is refused."""
        here = np.asarray(here, float)
        try:
            q1, label, why = self.resolve(req, here)
            frac = self.speed(req)
        except (ValueError, KeyError, TypeError) as e:
            return Plan(False, str(e))
        key = self.key_of(req)
        if q1 is None:
            return Plan(False, why, label, key=key)
        kw = self._clear_kw(here, label)
        ok, hit = self.kin.clear(q1, **kw)
        if not ok:
            return Plan(False, f"the goal hits the {hit}", label, target=q1, key=key)
        P = self.named
        vias = [P[n] for n in ("high", "ready", "predrop") if n in P]
        path, how, why = mo.plan_any(self.kin, here, q1, via=vias, seed=zlib.crc32(key.encode()),
                                     time_limit=self.plan_time, **kw)
        if path is None:
            return Plan(False, why, label, target=q1, key=key)
        m = mo.Motion(path, mo.speeds(self.kin, frac), t)
        return Plan(True, why, label, how, q1, list(m.t), [np.asarray(q, float) for q in m.q], key=key)

    def nudge(self, req: dict, here, t: float) -> Plan:
        """The tool moved in a straight line: dx dy dz (m) in base_link (frame "base") or along the tool's own axes
        (frame "tool": x along the fingers, z across the opening), its pitch and roll by dpitch, droll (deg)."""
        here = np.asarray(here, float)
        try:
            d = np.array([_f(req.get(k, 0.0), k) for k in ("dx", "dy", "dz")])
            dpitch, droll = (math.radians(_f(req.get(k, 0.0), k)) for k in ("dpitch", "droll"))
            frac = self.speed(req)
        except (ValueError, TypeError) as e:
            return Plan(False, str(e))
        if np.linalg.norm(d) > NUDGE_MAX + 1e-9 or max(abs(dpitch), abs(droll)) > NUDGE_ANG_MAX + 1e-9:
            return Plan(False, f"a nudge is at most {1000 * NUDGE_MAX:.0f} mm and {math.degrees(NUDGE_ANG_MAX):.0f}°")
        if req.get("frame", "base") == "tool":
            d = self.kin.tool(here)[:3, :3] @ d
        p0, pitch0, roll0 = self.kin.pose(here)
        pitch1 = pitch0 + dpitch
        if abs(pitch1) > math.pi / 2:
            return Plan(False, "pitch beyond straight down or straight up")
        label = f"nudge ({1000 * d[0]:+.0f}, {1000 * d[1]:+.0f}, {1000 * d[2]:+.0f}) mm" + \
            (f", pitch {math.degrees(dpitch):+.0f}°" if dpitch else "") + (f", roll {math.degrees(droll):+.0f}°" if droll else "")
        wps, why = mo.pose_line(self.kin, here, p0 + d, pitch1, roll0 + droll, **self._clear_kw(here, ""))
        if wps is None:
            return Plan(False, why, label)
        times, pts = mo.timed_line(self.kin, here, wps, t, LIN_SPEED * frac, frac)
        return Plan(True, "", label, "line", pts[-1], times, pts, linear=True)

    def gripper(self, gap: float, here, t: float, frac: float = SPEED_DEFAULT) -> Plan:
        here = np.asarray(here, float)
        q1 = here.copy()
        q1[5] = q_for_gap(self.kin.cfg, max(0.0, float(gap)))
        ok, why = self.kin.path_clear(here, q1, **self._clear_kw(here, ""))
        if not ok:
            return Plan(False, f"the jaw would hit the {why}", "gripper")
        m = mo.Motion([here, q1], mo.speeds(self.kin, frac), t)
        return Plan(True, "", f"gripper to {1000 * gap:.0f} mm", "gripper", q1, list(m.t), list(m.q))

    # -- for the page ---------------------------------------------------------------------------------------------
    def model(self) -> dict:
        """The arm as the page draws it: the chain (each body's fixed pose in its parent and its joint), the tool and
        the jaw, every capsule (base_link-free: in its body's frame), the robot's keep-outs, the joints' ranges and
        the constants of pose()'s pitch and roll. Drawing only: every decision stays here."""
        c, k = self.kin.cfg, self.kin
        return dict(
            joints=list(c.joints), lo=[round(math.degrees(v), 2) for v in k.lo], hi=[round(math.degrees(v), 2) for v in k.hi],
            chain=[dict(body=b["body"], pos=b["pos"], quat=b["quat"],
                        axis=b["joint"]["axis"] if b["joint"] else None,
                        jpos=b["joint"]["pos"] if b["joint"] else None) for b in c.chain],
            tool=dict(pos=c.tool["pos"], quat=c.tool["quat"]),
            jaw=dict(pos=c.jaw["pos"], quat=c.jaw["quat"], axis=c.jaw["axis"]),
            capsules=[dict(body=b, a=list(map(float, a)), b=list(map(float, bb)), r=float(r))
                      for b, a, bb, r in k._self_caps],
            keep_out=c.keep_out,
            pose_def=dict(left_sign=k._left_sign, roll0=k._roll0, roll_sign=k._roll_sign),
            named=sorted(self.named), nudge_max_mm=1000 * NUDGE_MAX, speed_min=SPEED_MIN)
