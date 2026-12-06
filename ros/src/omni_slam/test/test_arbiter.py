"""SLAM on the PC (Dec 5): the arbiter's choice of map -> odom and the PC job's parameters (ROS-free)."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from omni_slam.arbiter import SourcePicker, compose, inverse, map_odom  # noqa: E402
from omni_slam.pc_slam import NODE, same, slam_param_doc  # noqa: E402


def test_map_odom_recovers_the_correction():
    m2o = (1.0, -2.0, 0.7)
    o2b = (3.0, 0.5, -0.4)
    m2b = compose(m2o, o2b)
    got = map_odom(m2b, o2b)
    assert got[0] == pytest.approx(m2o[0]) and got[1] == pytest.approx(m2o[1])
    assert math.remainder(got[2] - m2o[2], math.tau) == pytest.approx(0.0, abs=1e-12)
    z = compose(m2o, inverse(m2o))
    assert z == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)


def test_robot_until_the_pc_is_steady_then_back_when_it_goes_quiet():
    p = SourcePicker(lost_s=1.5, regain_s=5.0)
    assert p.pick(0.0, True) == "robot"
    for i in range(0, 50):                        # the PC at 10 Hz for 4.9 s: not yet
        p.pc_heard(i * 0.1)
    assert p.pick(4.9, True) == "robot"
    for i in range(50, 60):
        p.pc_heard(i * 0.1)
    assert p.pick(5.9, True) == "pc"
    assert p.pick(6.0 + 1.0, True) == "pc"        # a 1.1 s Wi-Fi stall rides through
    assert p.pick(5.9 + 1.6, True) == "robot"     # silent 1.6 s: the robot's own
    assert "old" in p.switches[-1][2]
    p.pc_heard(10.0)                               # back: a new steady run starts now
    assert p.pick(10.0, True) == "robot"
    for i in range(1, 51):
        p.pc_heard(10.0 + i * 0.1)
    assert p.pick(15.0, True) == "pc"
    assert len(p.switches) == 3


def test_a_silent_pc_is_kept_while_the_robots_own_isnt_ready():
    p = SourcePicker(start="pc")
    assert p.pick(10.0, False) == "pc"
    assert p.pick(10.0, True) == "robot"


def test_the_pc_job_restarts_only_for_a_new_map_or_mode():
    a = dict(on=True, mode="localization", map="home_loc", pose=[1, 2, 0], sim_time=False)
    assert same(a, dict(a, pose=[3, 4, 1]))
    assert not same(a, dict(a, map="other"))
    assert not same(a, dict(a, mode="mapping"))
    assert not same(a, None) and same(None, None)


def test_pc_slam_params_localize_at_the_robots_pose_with_their_own_map_topic():
    yaml = pytest.importorskip("yaml")
    text = "slam_toolbox:\n  ros__parameters:\n    scan_topic: /scan_filtered\n    max_laser_range: 6.0\n"
    doc = slam_param_doc(text, "localization", "/maps/home_loc", (1.23456, -2.0, 0.5), True)
    p = doc[NODE]["ros__parameters"]
    assert p["scan_topic"] == "/scan_filtered" and p["max_laser_range"] == 6.0
    assert p["map_name"] == "/offload/map" and p["use_sim_time"] is True
    assert p["map_file_name"] == "/maps/home_loc" and p["map_start_pose"] == [1.235, -2.0, 0.5]
    m = slam_param_doc(text, "mapping", None, None, False)[NODE]["ros__parameters"]
    assert "map_file_name" not in m
    assert yaml.safe_load(yaml.safe_dump(doc)) == doc
