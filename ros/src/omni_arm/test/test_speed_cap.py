"""The speed mode's arm speed (Dec 14, Fernando: "tie arm speeds to speed limits too. super slow = 20% arm speed"):
motion.cap_speed slows a motion in place, MotionSync applies it to every new task motion. ROS-free."""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_arm import motion as mo                                             # noqa: E402
from omni_arm.brain_core import MotionSync                                    # noqa: E402

V = 4.7                       # the STS3215's no-load speed (rad/s)


def peak(m):
    """The fastest joint over the motion (rad/s): a quintic segment peaks at 1.875 x its mean."""
    k = 1.0 if isinstance(m, mo.Linear) else 1.875
    return max(float(np.max(np.abs(b - a))) * k / (t1 - t0) for a, b, t0, t1 in zip(m.q, m.q[1:], m.t, m.t[1:]))


def test_a_fast_motion_is_slowed_to_the_cap_and_a_slow_one_is_left():
    q0, q1, q2 = np.zeros(6), np.full(6, 0.2), np.full(6, 1.2)
    m = mo.Motion([q0, q1, q2], np.full(6, 0.5 * V), 10.0)
    before = list(m.t)
    k = mo.cap_speed(m, 0.2 * V)
    assert k > 1.0 and m.t[0] == 10.0 and peak(m) <= 0.2 * V + 1e-9
    assert np.isclose(m.t[1] - m.t[0], max(before[1] - before[0], 0.2 * 1.875 / (0.2 * V)))   # each segment alone
    slow = mo.Motion([q0, q1], np.full(6, 0.1 * V), 0.0)
    t = list(slow.t)
    assert mo.cap_speed(slow, 0.2 * V) == 1.0 and slow.t == t
    assert mo.cap_speed(slow, None) == 1.0                                    # no word from mode_manager: no cap


def test_a_straight_line_is_stretched_whole():
    pts = [np.full(6, 0.01 * i) for i in range(11)]
    ln = mo.Linear([0.05 * i for i in range(11)], pts)                       # 0.2 rad/s each joint
    mo.cap_speed(ln, 0.1)
    d = np.diff(ln.t)
    assert np.allclose(d, d[0]) and np.isclose(peak(ln), 0.1)


def test_motion_sync_caps_the_tasks_motion_and_its_copy():
    class Task:
        goal = None
        motion = mo.Motion([np.zeros(6), np.full(6, 1.0)], np.full(6, V), 5.0)

    s = MotionSync()
    s.vmax = 0.2 * V
    task = Task()
    (cmd, times, wps, linear), = s.commands(task, 5.0)
    assert times == task.motion.t and peak(task.motion) <= 0.2 * V + 1e-9        # the task's copy is the one sent
    assert s.commands(task, 5.1) == []                                         # unchanged: nothing more
