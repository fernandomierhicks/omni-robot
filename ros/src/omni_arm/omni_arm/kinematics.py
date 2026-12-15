"""The SO-101 on the robot as its own code knows it (design.md 11): config/robot_arm.json, written from the sim by
simulation/v11 sil/robot_export.py (the official chain as the sim builds it, the mount, the finger pads, the wrist
camera, the stereo pods, the bin, the robot's keep-out volumes).

  ArmKinematics.fk(q)          every link's pose in base_link (4 x 4), the tool point, the jaw, the wrist camera
  ArmKinematics.ik(p, a, yaw)  joint angles that put the tool point at p with the fingers along a (unit, base_link);
                               with a straight down the wrist's roll also turns the grasp to yaw (the opening's
                               direction, rad); damped least squares on the four joints that place the tool, the roll
                               solved after. None when out of reach or out of the joints' ranges
  ArmKinematics.clear(q)       the arm against itself (every pair of links that aren't joined, the base's housing
                               included), the floor and the robot's keep-out volumes: always all three
  ArmKinematics.pose(q)        the tool point and the fingers' pitch and roll (pose_of: the 5 joints' own terms)
  ArmKinematics.ik_pose(p, pitch, roll)   joint angles for a tool point, pitch and roll: the general reach

Orientation of a 5-joint arm: the fingers always lie in the arm's vertical plane (the pan sets the plane, lift, elbow
and wrist flex the point and the fingers' angle in it), so a pose is the tool point, the fingers' pitch (0 level, +90
straight down, -90 straight up) and their roll about themselves, counted from where the wrist roll's zero puts the
opening (fixed finger toward the moving one) relative to the arm's plane and turning with that joint: roll = the wrist
roll's angle whatever the other joints do. The heading follows from the point: no sixth number to give.

Joint angles are radians in the sim's (and LeRobot's "new calibration") convention: 0 = the middle of each joint's
range. Frames: base_link = the floor under the wheel circle's centre, x forward, z up (REP-103); the tool frame's x runs
along the fingers, its z from the fixed finger toward the moving one. No ROS here: the sim's harness uses it directly.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

CONFIG = Path(__file__).resolve().parent / "config" / "robot_arm.json"


def config_path(name: str = "") -> Path:
    """The arm robot's config: "" = robot_arm.json (the stereo pair's left camera gives the depth), a variant's name
    ("d435": robot_arm_d435.json, the RealSense D435 on the nose, design.md 4.11), or a path to a json."""
    if not name:
        return CONFIG
    if name.endswith(".json") or "/" in name or "\\" in name:
        return Path(name)
    return CONFIG.with_name(f"robot_arm_{name}.json")
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
DOWN = np.array([0.0, 0.0, -1.0])
UP = np.array([0.0, 0.0, 1.0])
# the arm's bodies root to tip; a pair next to each other here (and the gripper with its jaw) shares a joint and isn't
# checked against each other
BODY_ORDER = ("arm_base", "arm_shoulder", "arm_upper_arm", "arm_lower_arm", "arm_wrist", "arm_gripper", "arm_jaw")
BODY_WORDS = {"arm_base": "base", "arm_shoulder": "shoulder", "arm_upper_arm": "upper arm",
              "arm_lower_arm": "forearm", "arm_wrist": "wrist", "arm_gripper": "gripper", "arm_jaw": "moving jaw"}
# m: two of the arm's own capsules may overlap this much. The capsules are round and cover the links' square corners,
# so they are fatter than the links: the official folded rest pose (stow), where the real arm doesn't touch itself,
# overlaps the shoulder's and the wrist's by 6.7 mm
SELF_SLACK = 0.008


def seg_dist(p1, q1, p2, q2) -> np.ndarray:
    """The shortest distance between segments p1-q1 and p2-q2, each (n, 3): (n,)."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a = np.einsum("ij,ij->i", d1, d1)
    e = np.einsum("ij,ij->i", d2, d2)
    f = np.einsum("ij,ij->i", d2, r)
    c = np.einsum("ij,ij->i", d1, r)
    b = np.einsum("ij,ij->i", d1, d2)
    a_, e_ = np.maximum(a, 1e-12), np.maximum(e, 1e-12)
    den = a * e - b * b
    s = np.where(den > 1e-12, np.clip((b * f - c * e) / np.where(den > 1e-12, den, 1.0), 0.0, 1.0), 0.0)
    s = np.where(a < 1e-12, 0.0, s)
    t = (b * s + f) / e_
    lo, hi = t < 0.0, t > 1.0
    s = np.where(lo, np.clip(-c / a_, 0.0, 1.0), np.where(hi, np.clip((b - c) / a_, 0.0, 1.0), s))
    s = np.where(a < 1e-12, 0.0, s)
    t = np.clip(t, 0.0, 1.0)
    t = np.where(e < 1e-12, 0.0, t)
    s = np.where((e < 1e-12) & (a >= 1e-12), np.clip(-c / a_, 0.0, 1.0), s)
    return np.linalg.norm(p1 + d1 * s[:, None] - (p2 + d2 * t[:, None]), axis=1)


def cross3(a, b) -> np.ndarray:
    """a x b of two 3-vectors: np.cross's arithmetic without its per-call overhead (the IK's inner loop: ~25 us a call,
    60 % of a straight line's IKs, Dec 9)."""
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


def quat_mat(q) -> np.ndarray:
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def axis_mat(axis, a: float) -> np.ndarray:
    x, y, z = axis
    c, s, C = math.cos(a), math.sin(a), 1 - math.cos(a)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def rot_quat(R) -> tuple:
    """x y z w of a rotation matrix."""
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


def tf(R=None, p=None) -> np.ndarray:
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if p is not None:
        T[:3, 3] = p
    return T


class ArmConfig:
    def __init__(self, path: str | Path | None = None):
        self.path = Path(path or CONFIG)                 # the json (omni_cpp's arm driver reads the same file)
        self.raw = raw = json.loads(self.path.read_text())
        a = raw["arm"]
        self.joints = tuple(a["joints"])
        self.chain = a["chain"]
        self.ranges = np.array([c["joint"]["range"] for c in self.chain if c["joint"]] + [a["jaw"]["range"]])
        self.tool = a["tool"]
        self.jaw = a["jaw"]
        self.pads = a["pads"]
        self.wrist_cam = a["wrist_cam"]
        self.capsules = a["capsules"]
        self.base_capsules = a.get("base_capsules", [])   # the base's housing: fixed, checked against the arm only
        self.servos = a["servos"]
        # each moving body's mass and centre in its own frame (the official model's; design.md 4.5)
        self.inertials = [dict(body=l["body"], mass=float(l["mass"]), com=np.array(l["com"], float))
                          for l in a.get("inertials", [])]
        self.keep_out = raw["keep_out"]
        self.cameras = raw["cameras"]
        self.bin = raw["bin"]
        self.poses = {k: np.array(v, float) for k, v in raw.get("poses", {}).items()}   # the layout's fixed poses
        self.arm_out = raw["arm_out"]
        self.base = raw["base"]
        self.frames = raw["frames"]


class ArmKinematics:
    def __init__(self, cfg: ArmConfig | None = None):
        self.cfg = c = cfg or ArmConfig()
        # each body: its fixed transform in its parent, then (if it has one) the joint's turn about its axis
        self._fixed = [tf(quat_mat(b["quat"]), b["pos"]) for b in c.chain]
        self._axis = [(np.array(b["joint"]["axis"]), np.array(b["joint"]["pos"])) if b["joint"] else None
                      for b in c.chain]
        self.bodies = [b["body"] for b in c.chain]
        self._tool = tf(quat_mat(c.tool["quat"]), c.tool["pos"])
        self._jaw = tf(quat_mat(c.jaw["quat"]), c.jaw["pos"])
        self._jaw_axis = np.array(c.jaw["axis"])
        wc = c.wrist_cam
        self._cam = tf(None, wc["pos"]) @ tf(quat_mat(wc["cam_quat"]), wc["cam_pos"])
        self.lo, self.hi = c.ranges[:, 0], c.ranges[:, 1]
        # Dec 8: compliance past the encoders (rad per N m of gravity torque, arm "compliance" by joint name, from a
        # tag-cube sag fit: omni_calib.arm_calib.apply_to_config). The links hang c x tau past what the servos read:
        # to_true / to_servo map between the two at the brain's boundary; fk and ik work in true angles
        comp = c.raw["arm"].get("compliance") or {}
        self.compliance = np.array([float(comp.get(n, 0.0)) for n in c.joints] + [0.0] * (6 - len(c.joints)))[:6]
        # and each joint's own error as a function of its angle (harmonics: arm "joint_correction", the cube run's
        # fit; 0.3-0.5 mm better on poses it never saw, design.md 4.5): true = measured + sum w_i f_i(k_i q)
        jc = c.raw["arm"].get("joint_correction") or {}
        self._jc_terms = [((np.sin if f == "sin" else np.cos), float(k)) for f, k in jc.get("terms", [])]
        self._jc_w = np.array([[float(v) for v in (jc.get("rad") or {}).get(n, [0.0] * len(self._jc_terms))]
                               for n in c.joints[:5]]).reshape(5, len(self._jc_terms))
        self.maps_joints = bool(self.compliance.any() or np.any(self._jc_w))
        self._caps = [(cap["body"], np.array(cap["a"]), np.array(cap["b"]), cap["r"]) for cap in c.capsules]
        self.mount = self._fixed[0][:3, 3].copy()
        # self-collision: the moving capsules plus the base's, every pair on bodies that aren't joined
        self._self_caps = self._caps + [(cap["body"], np.array(cap["a"]), np.array(cap["b"]), cap["r"])
                                        for cap in c.base_capsules]
        rank = {b: k for k, b in enumerate(BODY_ORDER)}
        bodies = [cap[0] for cap in self._self_caps]

        def joined(u, v):
            if u == v:
                return True
            if {u, v} == {"arm_gripper", "arm_jaw"}:
                return True
            return u in rank and v in rank and abs(rank[u] - rank[v]) == 1 and "arm_jaw" not in (u, v)
        self._pairs = np.array([(i, j) for i in range(len(bodies)) for j in range(i + 1, len(bodies))
                                if not joined(bodies[i], bodies[j])], int).reshape(-1, 2)
        self._pair_r = np.array([self._self_caps[i][3] + self._self_caps[j][3] for i, j in self._pairs])
        # the arm's plane: its left is the shoulder lift's axis made level, signed so that pan 0 faces +x
        l0 = self._left_raw(np.zeros(6))
        self._left_sign = 1.0 if np.cross(l0, UP)[0] >= 0 else -1.0
        # roll counts from the wrist roll's own zero and turns with it (pose()): the geometric roll there, and its sign
        self._roll0, self._roll_sign = 0.0, 1.0
        r0 = self.pose(np.zeros(6))[2]
        q = np.zeros(6)
        q[4] = 0.1
        self._roll0 = r0
        self._roll_sign = 1.0 if math.remainder(self.pose(q)[2] - r0, 2 * math.pi) > 0 else -1.0

    # -- forward ------------------------------------------------------------------------------------------------
    def fk(self, q) -> dict:
        """{body: 4 x 4 in base_link} plus "tool", "arm_jaw", "wrist_cam" (a MuJoCo camera: it looks along -z)."""
        q = np.asarray(q, float)
        out = {}
        T = np.eye(4)
        k = 0
        for name, F, ax in zip(self.bodies, self._fixed, self._axis):
            T = T @ F
            if ax is not None:
                axis, jp = ax
                T = T @ tf(None, jp) @ tf(axis_mat(axis, q[k])) @ tf(None, -jp)
                k += 1
            out[name] = T
        g = out["arm_gripper"]
        out["tool"] = g @ self._tool
        out["arm_jaw"] = g @ self._jaw @ tf(axis_mat(self._jaw_axis, q[5] if len(q) > 5 else 0.0))
        out["wrist_cam"] = g @ self._cam
        return out

    def tool(self, q) -> np.ndarray:
        return self._chain(q)[0]

    def _chain(self, q):
        """(the tool's 4 x 4, [(each joint's axis point, its axis direction)] in base_link)."""
        q = np.asarray(q, float)
        T = np.eye(4)
        k = 0
        frames = []
        for F, ax in zip(self._fixed, self._axis):
            T = T @ F
            if ax is not None:
                axis, jp = ax
                R = T[:3, :3]
                frames.append((R @ jp + T[:3, 3], R @ axis))
                J = np.eye(4)
                J[:3, :3] = axis_mat(axis, q[k])
                if jp.any():
                    J[:3, 3] = jp - J[:3, :3] @ jp
                T = T @ J
                k += 1
        return T @ self._tool, frames

    # -- inverse --------------------------------------------------------------------------------------------------
    def ik(self, p, approach=DOWN, yaw: float | None = None, seed=None, tol_pos=0.002, tol_ang=math.radians(2.0),
           flip_ok: bool = True):
        """Joint angles (6, the gripper's left at seed's or 0) that put the tool point at p with the fingers along
        approach, or None. yaw: the opening direction's heading in base_link (a top-down grasp only; None = keep the
        roll at the seed's); flip_ok: yaw + pi will do too (a line of motion; a grasp needs the exact one). Tries the
        seed, then a few spread starts; the first that converges."""
        p = np.asarray(p, float)
        a = np.asarray(approach, float)
        a = a / np.linalg.norm(a)
        seed = np.zeros(6) if seed is None else np.asarray(seed, float).copy()
        pan0 = math.atan2(-(p[1] - self.mount[1]), p[0] - self.mount[0])        # + pan turns clockwise (axis -z)
        starts = [seed[:4], np.array([pan0, 0.6, 0.3, 0.5]), np.array([pan0, -0.6, 0.9, 1.0]),
                  np.array([pan0, 0.6, -0.4, 1.3]), np.array([pan0, -1.2, 1.4, 0.4])]
        for s in starts:
            q6 = np.concatenate([s, [seed[4], seed[5]]])
            ok = True
            # the roll's axis passes ~8 mm from the tool point: place the tool, roll, place it again with that roll
            for _ in range(4 if yaw is not None else 1):
                q = self._solve4(p, a, q6[:4], q6[4])
                if q is None:
                    ok = False
                    break
                q6[:4] = q
                if yaw is not None:
                    r = self._roll_for(q6, yaw, flip_ok)
                    if r is None:
                        ok = False
                        break
                    if abs(r - q6[4]) < 1e-5:
                        break
                    q6[4] = r
            if not ok:
                continue
            T = self.tool(q6)
            if np.linalg.norm(T[:3, 3] - p) < tol_pos and math.acos(min(1.0, T[:3, 0] @ a)) < tol_ang:
                return q6
        return None

    def _solve4(self, p, a, q0, roll, iters=100):
        """Damped least squares on pan, lift, elbow and wrist flex (the geometric Jacobian: joint k turns the tool
        point about its axis z_k through o_k, d p = z_k x (p - o_k), and the fingers' direction, d a = z_k x a)."""
        q = np.clip(np.asarray(q0, float), self.lo[:4], self.hi[:4])
        w = 0.15                                          # m per unit of direction error
        lam = 1e-4
        e = None
        for _ in range(iters):
            T, frames = self._chain(np.concatenate([q, [roll, 0.0]]))
            pt, ap = T[:3, 3], T[:3, 0]
            e = np.concatenate([pt - p, w * (ap - a)])
            if np.linalg.norm(e[:3]) < 3e-4 and np.linalg.norm(e[3:]) < 1e-3 * w:
                return q
            J = np.empty((6, 4))
            for k in range(4):
                o, z = frames[k]
                J[:3, k] = cross3(z, pt - o)
                J[3:, k] = w * cross3(z, ap)
            dq = -np.linalg.solve(J.T @ J + lam * np.eye(4), J.T @ e)
            step = np.max(np.abs(dq))
            if step > 0.3:
                dq *= 0.3 / step
            q = np.clip(q + dq, self.lo[:4], self.hi[:4])
        T = self.tool(np.concatenate([q, [roll, 0.0]]))
        e = np.concatenate([T[:3, 3] - p, w * (T[:3, 0] - a)])
        return q if np.linalg.norm(e[:3]) < 2e-3 and np.linalg.norm(e[3:]) < 0.035 * w else None

    def _roll_for(self, q6, yaw: float, flip_ok: bool = True):
        """The wrist roll that turns the opening direction (tool z) to heading yaw, or to yaw + pi (the fixed finger on
        the other side: the caller places the tool point for whichever comes back, see opening()); the one nearest the
        seed's roll within the joint's range. With the fingers vertical the roll turns the opening about the vertical
        one for one (the sign from the chain)."""
        def heading(r):
            q = q6.copy()
            q[4] = r
            z = self.tool(q)[:3, 2]
            return math.atan2(z[1], z[0])
        h0 = heading(0.0)
        s = 1.0 if math.remainder(heading(0.1) - h0, 2 * math.pi) > 0 else -1.0
        best = None
        for target in ((yaw, yaw + math.pi) if flip_ok else (yaw,)):
            base = s * math.remainder(target - h0, 2 * math.pi)
            for r in (base, base - 2 * math.pi, base + 2 * math.pi):
                if self.lo[4] <= r <= self.hi[4] and (best is None or abs(r - q6[4]) < abs(best - q6[4])):
                    best = r
        if best is None:
            return None
        err = math.remainder(heading(best) - yaw, math.pi if flip_ok else 2 * math.pi)
        return best if abs(err) < 1e-3 else None

    def opening(self, q) -> np.ndarray:
        """The opening direction (tool z: from the fixed finger toward the moving one), base_link."""
        return self.tool(q)[:3, 2]

    # -- poses: point, pitch, roll (the module docstring) -------------------------------------------------------------
    def _left_raw(self, q) -> np.ndarray:
        z = self._chain(q)[1][1][1]                      # the shoulder lift's axis in base_link
        h = np.array([z[0], z[1], 0.0])
        return h / max(1e-9, np.linalg.norm(h))

    def left(self, q) -> np.ndarray:
        """The arm plane's left (level, unit): pan 0 has it at +y."""
        return self._left_sign * self._left_raw(q)

    def _pitch_roll(self, T, left) -> tuple[float, float]:
        x, z = T[:3, 0], T[:3, 2]
        pitch = math.asin(max(-1.0, min(1.0, -float(x[2]))))
        z0 = left - (left @ x) * x
        z0 /= max(1e-9, np.linalg.norm(z0))
        roll = math.atan2(float(x @ cross3(z0, z)), float(z0 @ z))
        return pitch, math.remainder(self._roll_sign * (roll - self._roll0), 2 * math.pi)

    def _tool_left(self, q):
        """(the tool's 4 x 4, the arm plane's left) from one pass down the chain."""
        T, frames = self._chain(q)
        z = frames[1][1]
        h = np.array([z[0], z[1], 0.0])
        return T, self._left_sign * h / max(1e-9, np.linalg.norm(h))

    def pose(self, q) -> tuple[np.ndarray, float, float]:
        """(the tool point (base_link, m), the fingers' pitch, their roll (rad)) at q."""
        T, left = self._tool_left(q)
        pitch, roll = self._pitch_roll(T, left)
        return T[:3, 3].copy(), pitch, roll

    def ik_pose(self, p, pitch: float, roll: float, seed=None, tol_pos: float = 0.002,
                tol_ang: float = math.radians(1.5), all_solutions: bool = False):
        """Joint angles (6; the gripper's from seed) that put the tool point at p with the fingers at pitch and roll
        (rad), or None. Every start that converges is a solution (elbow up or down, the roll's two turns); the one
        nearest seed among those clear of the robot and itself, else the nearest of any (the caller's clear() says
        why it can't go). all_solutions: the list instead, nearest first."""
        p = np.asarray(p, float)
        seed = np.zeros(6) if seed is None else np.asarray(seed, float).copy()
        pan0 = math.atan2(-(p[1] - self.mount[1]), p[0] - self.mount[0])
        r0 = float(np.clip(roll, self.lo[4], self.hi[4]))          # roll is the wrist roll's angle, near enough
        starts = [seed[:5]] + [np.array([pan0, *s, r0]) for s in (
            [0.6, 0.3, 0.5], [-0.6, 0.9, 1.0], [0.6, -0.4, 1.3], [-1.2, 1.4, 0.4], [0.2, 1.2, -0.6], [-1.0, -0.8, -1.0])]
        sols = []
        for k, s in enumerate(starts):
            if k == 1 and sols and not all_solutions and self.clear(sols[0])[0] \
                    and np.max(np.abs(sols[0][:5] - seed[:5])) < 0.5:
                return sols[0]                           # the seed's own branch: no jump to another posture
            q = self._solve5(p, pitch, roll, s, seed[5])
            if q is None:
                continue
            q6 = np.concatenate([q, [seed[5]]])
            P, pi, ro = self.pose(q6)
            if (np.linalg.norm(P - p) < tol_pos and abs(pi - pitch) < tol_ang
                    and abs(math.remainder(ro - roll, 2 * math.pi)) < tol_ang):
                if not any(np.allclose(q6[:5], o[:5], atol=0.02) for o in sols):
                    sols.append(q6)
        sols.sort(key=lambda q6: float(np.sum(np.abs(q6[:5] - seed[:5]))))
        if all_solutions:
            return sols
        for q6 in sols:
            if self.clear(q6)[0]:
                return q6
        return sols[0] if sols else None

    def _solve5(self, p, pitch, roll, q0, grip, iters=80):
        """Damped least squares on the five joints for point, pitch and roll (a numerical Jacobian)."""
        w = 0.15                                          # m per rad of angle error
        lam = 1e-5

        def resid(q):
            T, left = self._tool_left(np.concatenate([q, [grip]]))
            pi, ro = self._pitch_roll(T, left)
            return np.concatenate([T[:3, 3] - p, [w * (pi - pitch), w * math.remainder(ro - roll, 2 * math.pi)]])
        q = np.clip(np.asarray(q0, float), self.lo[:5], self.hi[:5])
        for _ in range(iters):
            e = resid(q)
            if np.linalg.norm(e[:3]) < 3e-4 and np.linalg.norm(e[3:]) < 5e-3 * w:
                return q
            J = np.empty((5, 5))
            h = 1e-6
            for k in range(5):
                dq = q.copy()
                dq[k] += h
                J[:, k] = (resid(dq) - e) / h
            step = -np.linalg.solve(J.T @ J + lam * np.eye(5), J.T @ e)
            m = np.max(np.abs(step))
            if m > 0.3:
                step *= 0.3 / m
            q = np.clip(q + step, self.lo[:5], self.hi[:5])
        return q

    # -- collisions -----------------------------------------------------------------------------------------------
    def capsules(self, q, fk=None):
        """[(a, b, r)] in base_link."""
        fk = fk or self.fk(q)
        out = []
        for body, a, b, r in self._caps:
            T = fk["arm_jaw"] if body == "arm_jaw" else fk[body]
            out.append((T[:3, :3] @ a + T[:3, 3], T[:3, :3] @ b + T[:3, 3], r))
        return out

    def points(self, q, n: int = 5, fk=None):
        P, R = [], []
        s = np.linspace(0.0, 1.0, n)
        for a, b, r in self.capsules(q, fk):
            P.append(a + np.outer(s, b - a))
            R.append(np.full(n, r))
        return np.vstack(P), np.concatenate(R)

    def self_check(self, q, fk=None) -> tuple[float, str]:
        """(the smallest gap between two of the arm's own links that aren't joined, m (negative: they overlap), which
        two). Fixed bodies (the base) included."""
        if not len(self._pairs):
            return math.inf, ""
        fk = fk or self.fk(q)
        A, B = [], []
        for body, a, b, r in self._self_caps:
            T = fk["arm_jaw"] if body == "arm_jaw" else fk[body]
            A.append(T[:3, :3] @ a + T[:3, 3])
            B.append(T[:3, :3] @ b + T[:3, 3])
        A, B = np.array(A), np.array(B)
        i, j = self._pairs[:, 0], self._pairs[:, 1]
        gap = seg_dist(A[i], B[i], A[j], B[j]) - self._pair_r
        k = int(np.argmin(gap))
        u, v = self._self_caps[i[k]][0], self._self_caps[j[k]][0]
        return float(gap[k]), f"{BODY_WORDS.get(u, u)} and {BODY_WORDS.get(v, v)}"

    def clear(self, q, allow_bin: bool = False, floor_margin: float | None = None) -> tuple[bool, str]:
        """(ok, what it hits): the arm itself first (its links overlapping by more than SELF_SLACK), then the floor
        and the robot's keep-outs. allow_bin: the bin's box may be entered from above (a drop)."""
        fk = self.fk(q)
        gap, pair = self.self_check(q, fk)
        if gap < -SELF_SLACK:
            return False, f"arm itself ({pair})"
        P, r = self.points(q, fk=fk)
        x, y, z = P.T
        rho = np.hypot(x, y)
        for k in self.cfg.keep_out:
            kind = k["kind"]
            if kind == "floor":
                if np.any(z - r < (k["z"] if floor_margin is None else floor_margin)):
                    return False, "floor"
            elif kind == "ring":
                if np.any((rho > k["r0"] - r) & (rho < k["r1"] + r) & (z - r < k["z1"])):
                    return False, "bumper"
            elif kind == "cylinder":
                sel = (rho < k["r"]) & (z - r < k["z1"])
                if "x_max" in k:
                    sel &= x < k["x_max"]
                if "x_min" in k:
                    sel &= x >= k["x_min"]
                if np.any(sel):
                    return False, "robot"
            elif kind == "box":
                if allow_bin and "bin" in k["note"]:
                    continue
                lo, hi = np.array(k["min"]), np.array(k["max"])
                if np.any(np.all((P > lo - r[:, None]) & (P < hi + r[:, None]), axis=1)):
                    name = k["note"].split(":")[0]               # callers say "hit the <name>"
                    return False, name[4:] if name.startswith("the ") else name
        return True, ""

    def path_clear(self, q0, q1, step: float = 0.05, **kw) -> tuple[bool, str]:
        """Joint-space straight line q0 -> q1 sampled every step rad of the largest joint's move."""
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
        n = max(2, int(math.ceil(np.max(np.abs(q1[:5] - q0[:5])) / step)) + 1)
        for s in np.linspace(0.0, 1.0, n):
            ok, why = self.clear(q0 + s * (q1 - q0), **kw)
            if not ok:
                return False, why
        return True, ""

    # -- statics (design.md 4.5; omni_cpp's ArmFk::gravity, point_torque, jacobian) ---------------------------------
    def joint_frames(self, q):
        """([(axis point, axis direction)] of the five joints in base_link, {body: 4 x 4})."""
        q = np.asarray(q, float)
        T = np.eye(4)
        k = 0
        frames, bodies = [], {}
        for name, F, ax in zip(self.bodies, self._fixed, self._axis):
            T = T @ F
            if ax is not None:
                axis, jp = ax
                if k < 5:
                    frames.append((T[:3, :3] @ jp + T[:3, 3], T[:3, :3] @ axis))
                T = T @ tf(None, jp) @ tf(axis_mat(axis, q[k])) @ tf(None, -jp)
                k += 1
            bodies[name] = T
        return frames, bodies

    def _moved_by(self) -> dict:
        """{body: the index of the last joint that moves it}."""
        out, k = {}, -1
        for name, ax in zip(self.bodies, self._axis):
            if ax is not None:
                k += 1
            out[name] = k
        return out

    def gravity(self, q, g=(0.0, 0.0, -9.81), links=None) -> np.ndarray:
        """The torque (N m about each joint's axis, 6; the jaw's 0) gravity g (base_link) puts on the joints through
        links ([{body, mass, com}], default the config's inertials)."""
        frames, T = self.joint_frames(q)
        g = np.asarray(g, float)
        last = self._moved_by()
        out = np.zeros(6)
        for l in (self.cfg.inertials if links is None else links):
            if l["body"] not in T:
                continue
            p = T[l["body"]][:3, :3] @ np.asarray(l["com"], float) + T[l["body"]][:3, 3]
            f = l["mass"] * g
            for j in range(min(last[l["body"]], 4) + 1):
                o, z = frames[j]
                out[j] += np.cross(p - o, f) @ z
        return out

    def _sag(self, q, links=None) -> np.ndarray:
        """true - measured at measured q: the sag (compliance x gravity torque) and the joints' own correction."""
        q = np.asarray(q, float)
        q6 = np.zeros(6)
        n = min(len(q), 6)
        q6[:n] = q[:n]
        d = np.zeros(6)
        if self.compliance.any():
            d += self.compliance * self.gravity(q6, links=links)
        if self._jc_terms:
            d[:5] += sum(w * f(k * q6[:5]) for (f, k), w in zip(self._jc_terms, self._jc_w.T))
        return np.r_[d, np.zeros(max(0, len(q) - 6))][:len(q)]

    def to_true(self, q_servo, links=None) -> np.ndarray:
        """The joints' true angles from what the servos read (Dec 8): + compliance x gravity torque, + each joint's own
        correction (joint_correction). links: what hangs on the arm (gravity()'s; default the arm's own weight). Neither
        in the config: q as it is."""
        q = np.array(q_servo, float)
        if len(q) < 5 or not self.maps_joints:
            return q
        return q + self._sag(q, links)

    def to_servo(self, q_true, links=None, iters: int = 6) -> np.ndarray:
        """What to command for true angles q_true: q + d(q) = q_true by fixed point (d is a fraction of a degree to a
        degree or so and changes slowly with q, so 6 rounds leave far under 0.001 deg)."""
        qt = np.array(q_true, float)
        if len(qt) < 5 or not self.maps_joints:
            return qt
        q = qt.copy()
        for _ in range(iters):
            q = qt - self._sag(q, links)
        return q

    def inertia_torque(self, q, qdd, links=None) -> np.ndarray:
        """M(q) qdd (6; the jaw's 0): each link a point mass at its centre, no Coriolis (omni_cpp inertia_torque)."""
        frames, T = self.joint_frames(q)
        last = self._moved_by()
        qdd = np.asarray(qdd, float)
        out = np.zeros(6)
        for l in (self.cfg.inertials if links is None else links):
            if l["body"] not in T:
                continue
            p = T[l["body"]][:3, :3] @ np.asarray(l["com"], float) + T[l["body"]][:3, 3]
            n = min(last[l["body"]], 4)
            cols = [np.cross(z, p - o) for o, z in frames[:n + 1]]
            a = sum(c * qdd[j] for j, c in enumerate(cols))
            for j, c in enumerate(cols):
                out[j] += l["mass"] * (c @ a)
        return out

    def point_torque(self, q, f, p_gripper) -> np.ndarray:
        """The torque on each joint (6) of force f (base_link, N) at p_gripper (the gripper's frame, m)."""
        frames, T = self.joint_frames(q)
        Tg = T["arm_gripper"]
        p = Tg[:3, :3] @ np.asarray(p_gripper, float) + Tg[:3, 3]
        out = np.zeros(6)
        for j, (o, z) in enumerate(frames):
            out[j] = np.cross(p - o, np.asarray(f, float)) @ z
        return out

    def jacobian(self, q, p_gripper=None) -> np.ndarray:
        """d(point)/dq (3 x 5, base_link) of p_gripper (the gripper's frame; default the tool point)."""
        frames, T = self.joint_frames(q)
        Tg = T["arm_gripper"]
        pg = self._tool[:3, 3] if p_gripper is None else np.asarray(p_gripper, float)
        p = Tg[:3, :3] @ pg + Tg[:3, 3]
        return np.stack([np.cross(z, p - o) for o, z in frames], axis=1)

    def tool_out(self, q) -> bool:
        """The tool is outside the bumper or high: the base runs with the "arm out" caps (design.md 11)."""
        t = self.tool(q)[:3, 3]
        ao = self.cfg.arm_out
        return bool(math.hypot(t[0], t[1]) > ao["out_radius"] or t[2] > ao["out_z"])


def gap_at(cfg: ArmConfig, q: float) -> float:
    """Gap between the finger pads' inner faces near the tips (m) at gripper angle q: the sim's arm_so101.gap_at."""
    (cx, cy, _), (hx, _, _) = cfg.pads["moving"]
    fixed = cfg.pads["fixed"]
    x, y = cx - hx, cy
    xr = x * math.cos(q) - y * math.sin(q)
    return cfg.jaw["pos"][0] + xr - (fixed[0][0] + fixed[1][0])


def q_for_gap(cfg: ArmConfig, gap: float) -> float:
    lo, hi = cfg.pads["gripper_closed"], float(cfg.pads["gripper_open"])     # wide open: the widest asked for
    if gap <= gap_at(cfg, lo):
        return lo
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if gap_at(cfg, mid) < gap else (lo, mid)
    return 0.5 * (lo + hi)
