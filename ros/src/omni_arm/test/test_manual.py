"""Moving the arm by hand from a computer (manual.py) and what it rests on: self-collision in kinematics.clear, the
tool pose (point, pitch, roll) and its IK, the free search and straight tool lines in motion.py. No ROS, no sim.

    python -m pytest -q ros/src/omni_arm/test/test_manual.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from omni_arm import motion as mo  # noqa: E402
from omni_arm.kinematics import SELF_SLACK, ArmConfig, ArmKinematics, config_path, seg_dist  # noqa: E402
from omni_arm.manual import ArmManual, describe  # noqa: E402
from omni_arm.pick import TidyTask  # noqa: E402


@pytest.fixture(scope="module")
def kin():
    return ArmKinematics(ArmConfig(config_path("d435")))


@pytest.fixture(scope="module")
def poses(kin):
    return dict(TidyTask(kin).poses)


@pytest.fixture()
def man(kin, poses, tmp_path):
    return ArmManual(kin, poses, store=str(tmp_path / "arm_poses.json"))


def _clear_random(kin, rng, grip=0.2):
    while True:
        q = rng.uniform(kin.lo, kin.hi)
        q[5] = grip
        if kin.clear(q)[0]:
            return q


def test_seg_dist_matches_brute_force():
    rng = np.random.default_rng(0)
    for _ in range(200):
        P = rng.normal(size=(4, 3))
        if rng.random() < 0.2:
            P[1] = P[0]                                   # a point
        if rng.random() < 0.2:
            P[3] = P[2] + (P[1] - P[0]) * 0.7             # parallel
        s = np.linspace(0, 1, 301)
        A, B = P[0] + np.outer(s, P[1] - P[0]), P[2] + np.outer(s, P[3] - P[2])
        brute = np.min(np.linalg.norm(A[:, None] - B[None], axis=2))
        d = seg_dist(P[0:1], P[1:2], P[2:3], P[3:4])[0]
        assert d <= brute + 1e-9 and d > brute - 0.01 * max(1.0, brute)


def test_config_has_the_base_housing(kin):
    assert kin.cfg.base_capsules, "robot_export writes arm.base_capsules (rerun it)"
    bodies = {kin._self_caps[i][0] for i in kin._pairs.ravel()}
    assert "arm_base" in bodies


def test_named_poses_clear_of_the_arm_itself(kin, poses):
    for name, q in poses.items():
        gap, pair = kin.self_check(q)
        assert gap >= -SELF_SLACK, f"{name}: {pair} overlap {1000 * -gap:.1f} mm"
        assert kin.clear(q, allow_bin=name == "drop")[0], name


def test_self_collision_refused(kin, poses):
    """The wrist folded back hard onto the shoulder: the robot's keep-outs alone would let it through."""
    q = np.array(poses["stow"], float)
    hits = 0
    for wrist in np.linspace(kin.lo[3], kin.hi[3], 25):
        for elbow in np.linspace(kin.lo[2], kin.hi[2], 25):
            qq = q.copy()
            qq[2], qq[3] = elbow, wrist
            ok, why = kin.clear(qq)
            if not ok and why.startswith("arm itself"):
                hits += 1
    assert hits > 0
    # and a jog into it is refused
    q2 = q.copy()
    for d in (0.5, -0.5):
        target, why = mo.jog(kin, q2, 3, d)
        assert target is None or kin.path_clear(q2, target)[0]


def test_pose_roundtrip(kin):
    rng = np.random.default_rng(1)
    n = ok = 0
    for _ in range(40):
        q = _clear_random(kin, rng, grip=0.0)
        p, pitch, roll = kin.pose(q)
        if abs(pitch) > math.radians(75):                  # near straight up / down roll and heading blur: below
            continue
        n += 1
        s = kin.ik_pose(p, pitch, roll, seed=np.zeros(6))
        if s is not None:
            P, pi, ro = kin.pose(s)
            assert np.linalg.norm(P - p) < 0.002
            assert abs(pi - pitch) < math.radians(1.5) and abs(math.remainder(ro - roll, 2 * math.pi)) < math.radians(1.5)
            ok += 1
    assert n >= 15 and ok >= 0.9 * n, (ok, n)


def test_roll_is_the_wrist_roll(kin, poses):
    for name in ("ready", "look", "stow"):
        q = poses[name]
        assert abs(math.remainder(kin.pose(q)[2] - q[4], 2 * math.pi)) < math.radians(3), name


def test_top_down_reach(kin, poses):
    """Straight down over the floor ahead, any roll: what a grasp needs."""
    for roll in (-60, 0, 45, 90):
        q = kin.ik_pose([0.30, 0.03, 0.06], math.pi / 2, math.radians(roll), seed=poses["ready"])
        assert q is not None, roll
        assert kin.clear(q)[0]
        assert np.allclose(kin.tool(q)[:3, 0], [0, 0, -1], atol=0.03)


def test_free_search_finds_clear_paths(kin, poses):
    vias = [poses[n] for n in ("high", "ready", "predrop")]
    rng = np.random.default_rng(3)
    tried = found = 0
    for k in range(4000):
        a, b = _clear_random(kin, rng), _clear_random(kin, rng)
        if mo.plan_checked(kin, a, b, via=vias)[0] is not None:
            continue
        tried += 1
        path = mo.plan_free(kin, a, b, seed=k, time_limit=6.0)
        if path is not None:
            found += 1
            assert np.allclose(path[0], a) and np.allclose(path[-1], b)
            assert all(kin.path_clear(x, y)[0] for x, y in zip(path[:-1], path[1:]))
        if tried >= 2:
            break
    assert found >= 1


def test_plan_goal_kinds(man, kin, poses):
    here = np.array(poses["stow"], float)
    for req in ({"name": "ready"}, {"joints": [10, None, None, None, 30]},
                {"pose": {"x": 0.30, "y": -0.05, "z": 0.08, "pitch": 90, "roll": 20}}, {"name": "high", "gap": 0.05}):
        p = man.plan(dict(req, speed=0.3), here, 100.0)
        assert p.ok, (req, p.why)
        assert np.allclose(p.waypoints[0], here) and p.times[0] == 100.0
        assert all(kin.path_clear(a, b)[0] for a, b in zip(p.waypoints[:-1], p.waypoints[1:]))
        here = p.waypoints[-1]
    # the last asked the gripper open to 50 mm
    assert abs(describe(kin, here)["gap_mm"] - 50) < 2


def test_plan_refuses(man, poses):
    here = poses["ready"]
    assert not man.plan({"pose": {"x": 0.30, "y": 0.0, "z": -0.05, "pitch": 90}}, here, 0).ok         # under the floor
    assert "range" in man.plan({"joints": [200, 0, 0, 0, 0]}, here, 0).why
    assert not man.plan({"pose": {"x": 0.9, "y": 0.0, "z": 0.1}}, here, 0).ok                         # out of reach
    assert not man.plan({"name": "nowhere"}, here, 0).ok
    assert not man.plan({"joints": "x"}, here, 0).ok
    bad = man.plan({"joints": [0, -1.7 * 57.3, 1.69 * 57.3, 1.65 * 57.3, 0]}, here, 0)                 # folded into itself
    assert not bad.ok


def test_speed_scales_duration(man, poses):
    slow = man.plan({"name": "high", "speed": 0.1}, poses["ready"], 0.0)
    fast = man.plan({"name": "high", "speed": 0.5}, poses["ready"], 0.0)
    assert slow.ok and fast.ok and slow.t_end > 4 * fast.t_end


def test_preview_key_ignores_speed(man):
    assert man.key_of({"name": "high", "speed": 0.1}) == man.key_of({"name": "high", "speed": 0.9})
    assert man.key_of({"name": "high"}) != man.key_of({"name": "ready"})


def test_nudge_straight(man, kin, poses):
    here = poses["ready"]
    p0 = kin.pose(here)[0]
    n = man.nudge({"dx": 0.03, "dz": 0.02, "speed": 0.25}, here, 5.0)
    assert n.ok and n.linear, n.why
    P = np.array([kin.pose(q)[0] for q in n.waypoints])
    d = np.array([0.03, 0.0, 0.02])
    # every waypoint on the line within 1.5 mm
    rel = P - p0
    off = rel - np.outer(rel @ d / (d @ d), d)
    assert np.max(np.linalg.norm(off, axis=1)) < 0.0015
    assert np.linalg.norm(P[-1] - (p0 + d)) < 0.002
    assert n.times[0] == 5.0 and all(b > a for a, b in zip(n.times[:-1], n.times[1:]))
    # in the tool's frame: along the fingers, which point down at ready
    t = man.nudge({"dx": 0.02, "frame": "tool"}, here, 0.0)
    assert t.ok and kin.pose(t.waypoints[-1])[0][2] < p0[2] - 0.015


def test_nudge_refuses(man, kin, poses):
    here = poses["ready"]
    assert not man.nudge({"dz": -0.5}, here, 0).ok                       # too far in one go
    low = kin.ik_pose([0.30, 0.0, 0.03], math.pi / 2, 0.0, seed=here)    # the tool point 3 cm up, fingers down
    z = man.nudge({"dz": -0.03}, low, 0)                                 # the fingertips 6 mm below it: the floor
    assert not z.ok and "floor" in z.why
    assert man.nudge({"dz": -0.015}, low, 0).ok
    assert not man.nudge({"dpitch": 90}, here, 0).ok


def test_gripper_checked(man, kin, poses):
    g = man.gripper(0.06, poses["ready"], 0.0)
    assert g.ok and abs(describe(kin, g.waypoints[-1])["gap_mm"] - 60) < 2


def test_gripper_wide_open(man, kin, poses):
    """Open (gap None) is the config's gripper_open: as far as the jaw goes (97 deg, Dec 8), not a gap."""
    g = man.gripper(None, poses["ready"], 0.0)
    assert g.ok and g.waypoints[-1][5] == pytest.approx(kin.cfg.pads["gripper_open"])
    assert kin.cfg.pads["gripper_open"] > math.radians(90)


def test_pose_into_the_jaw(man, kin, poses):
    """A pose's "into": the point lands that far inside the jaw along the opening, the fingers either side."""
    here = np.array(poses["ready"], float)
    pt = np.array([0.32, -0.04, 0.06])
    q0, _, why0 = man.resolve(dict(pose=dict(x=pt[0], y=pt[1], z=pt[2], pitch=90, roll=0)), here)
    q1, label, why1 = man.resolve(dict(pose=dict(x=pt[0], y=pt[1], z=pt[2], pitch=90, roll=0, into=0.025)), here)
    assert q0 is not None and q1 is not None, (why0, why1)
    assert np.linalg.norm(kin.pose(q0)[0] - pt) < 0.003                      # no into: the tool point on it
    tool = kin.pose(q1)[0]
    assert np.linalg.norm(tool + 0.025 * kin.opening(q1) - pt) < 0.003        # into: the point 25 mm in the opening
    assert abs(np.linalg.norm(tool - pt) - 0.025) < 0.003 and "into the jaw" in label
    assert man.resolve(dict(pose=dict(x=pt[0], y=pt[1], z=pt[2], into=0.2)), here)[0] is None


def test_saved_poses(man, kin, poses, tmp_path):
    q = np.array(poses["high"], float)
    q[0] = 0.4
    assert man.save("over there", q) == ""
    assert man.save("ready", q) != ""                                     # a named pose's name
    assert man.save("", q) != ""
    bad = q.copy()
    bad[1], bad[2] = 1.6, 1.6                                             # into the floor / robot
    if not kin.clear(bad)[0]:
        assert man.save("bad", bad) != ""
    again = ArmManual(kin, poses, store=man.store)                         # read back from the file
    assert np.allclose(again.saved["over there"], q, atol=1e-4)
    p = again.plan({"name": "over there"}, poses["ready"], 0.0)
    assert p.ok and np.allclose(p.waypoints[-1][:5], q[:5], atol=1e-4)
    assert again.delete("over there") == "" and again.delete("over there") != ""


def test_model_for_the_page(man, kin):
    m = man.model()
    assert len(m["chain"]) == len(kin.cfg.chain) and m["joints"][0] == "shoulder_pan"
    assert any(c["body"] == "arm_base" for c in m["capsules"])
    assert set(m["pose_def"]) == {"left_sign", "roll0", "roll_sign"}
    import json
    json.dumps(m)                                                          # it goes out as JSON


def test_taught_poses_round_trip_and_reach_the_tasks(tmp_path):
    """Dec 14: the arm's own poses taught on the robot (arm_brain teach_pose) are kept in their own file, only the
    teachable names, and a config carrying them gives the tidy that stow (the gripper closed as always)."""
    from omni_arm.manual import TEACHABLE, load_taught, save_taught
    path = str(tmp_path / "arm_named_poses.json")
    assert load_taught(path) == {}
    stow = [math.radians(v) for v in (90.2, -100.1, 80.9, 78.3, 96.2, -4.2)]
    save_taught(path, {"stow": stow, "look": stow})
    got = load_taught(path)
    assert set(got) == {"stow"} and "stow" in TEACHABLE and got["stow"] == pytest.approx(stow)
    cfg = ArmConfig(config_path("d435"))
    cfg.poses["stow"] = got["stow"]
    task = TidyTask(ArmKinematics(cfg))
    assert task.poses["stow"][:5] == pytest.approx(stow[:5]) and task.poses["stow"][5] == pytest.approx(task.q_closed)


def test_a_fingers_down_heading_and_from_above(kin, poses, man):
    """Dec 14, his grasp by hand: the point beside a 47 mm ball at its middle height, the jaw opening toward the robot's
    left (yaw 90: the fixed finger on the right), 30 mm into the jaw, coming down the last 10 cm straight."""
    here = np.asarray(poses["stow"], float)
    pose = {"x": 0.349, "y": -0.005, "z": 0.032, "yaw": 90, "into": 0.03}
    q, label, why = man.resolve({"pose": pose}, here)
    assert q is not None, why
    T = kin.tool(q)
    assert np.allclose(T[:3, 3], [0.349, -0.035, 0.032], atol=0.002)       # the fixed finger 30 mm right of it
    assert np.allclose(T[:3, 2], [0, 1, 0], atol=0.03) and np.allclose(T[:3, 0], [0, 0, -1], atol=0.03)
    pl = man.plan({"pose": {**pose, "from_above": 0.10}, "speed": 0.2}, here, 0.0)
    assert pl.ok and pl.linear, pl.why
    L = mo.Linear(pl.times, pl.waypoints)
    t1 = pl.times[-1]
    tips = np.array([kin.tool(L.sample(t))[:3, 3] for t in np.linspace(t1 - 3.0, t1, 40)])
    low = tips[tips[:, 2] < 0.131]
    assert len(low) > 10 and np.ptp(low[:, 0]) < 0.002 and np.ptp(low[:, 1]) < 0.002     # straight down
    assert np.allclose(tips[-1], T[:3, 3], atol=0.002)
    assert not man.plan({"pose": {**pose, "from_above": 0.5}}, here, 0.0).ok
