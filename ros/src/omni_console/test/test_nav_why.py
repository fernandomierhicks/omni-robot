"""nav_why: a failed Nav2 goal explained from its error code and the robot's state then (Dec 2)."""

from omni_console.nav_why import CpuSampler, explain

PI_DEC2 = dict(map_odom_age=2.3, scan_age=0.2, loc=dict(level="LOST", reasons=["the map explains 20% of the scan"]),
               load=16.7, cpus=4, busy=99.3, top=[("ros2 bag record", 85.0), ("nav2_container", 71.5)])


def test_the_dec2_pi_failure_names_tf_age_overload_and_lost():
    w = explain("aborted", 102, "", PI_DEC2)
    assert w.startswith("SLAM's map position (map -> odom) was 2.3 s old")
    assert "overloaded" in w and "ros2 bag record 85%" in w and "load 16.7 on 4 cores" in w
    assert "lost" in w and "20% of the scan" in w


def test_planner_codes_say_what_blocked_it():
    ok = dict(map_odom_age=0.02, scan_age=0.1, loc=dict(level="OK"), load=1.0, cpus=4, busy=30.0)
    assert explain("aborted", 208, "", ok).startswith("No path: a wall, a shut door, a no-go zone or something on the floor")
    assert "Also" not in explain("aborted", 206, "", ok)                     # nothing else wrong: one cause
    assert explain("aborted", 105, "", ok).startswith("The robot made no progress")


def test_rejected_and_unknown_and_stale_scan():
    assert "isn't active" in explain("rejected", 0, "", {})
    w = explain("aborted", 0, "", dict(map_odom_age=0.0, scan_age=1.6, loc=dict(level="OK"), load=0.5, cpus=4))
    assert w.startswith("Nav2 gave up") and "lidar scan was 1.6 s old" in w
    assert "Nav2 says: boom" in explain("aborted", 100, "boom", {})


def test_cpu_sampler_is_quiet_without_proc():
    c = CpuSampler()
    c.tick()                                     # Windows: no /proc, nothing set, no error
    assert c.busy is None or 0.0 <= c.busy <= 100.0
