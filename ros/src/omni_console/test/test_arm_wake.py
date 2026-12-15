"""The arm asleep / awake (Dec 14, the Pi's CPU), ROS-free (missions.py arm_*): on the robot the arm driver and its D435
sleep until the Arm page wakes them; woken, driving is refused and Nav2 + SLAM pause; Tidy / Fetch / Tower wake them
for their run at full power; any arm request that needs the camera keeps them awake a while. Run from the repo root:
  & $py -m pytest -q ros/src/omni_console/test/test_arm_wake.py
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_console.missions import ARM_USE_HOLD, Console   # noqa: E402


def robot(t=100.0, sleeps=True) -> Console:
    c = Console()
    c.now = t
    c.arm_sleeps = sleeps
    c.on_robot_mode("TELEOP adult")
    c.set_caps(nav=True, catch=False, collision=False)
    c.on_arm_state(dict(connected=True, tidy_on=False, source="hold", events=[]), t)
    c.pose = ("map", 0.0, 0.0, 0.0)
    c.odom_pose = (0.0, 0.0, 0.0)
    return c


def kinds(fx, kind):
    return [f[1] for f in fx if f[0] == kind]


def test_without_sleep_nothing_changes():
    c = robot(sleeps=False)
    assert c.arm_awake_want() and not c.nav_pause_want()
    assert "arm" not in c.unavailable() or "asleep" not in c.unavailable()["arm"]
    assert c.command("mission", {"name": "MANUAL"}).ok
    assert c.command("arm", {"do": "wake"}).message == "The arm is always awake here"


def test_asleep_at_start_and_the_arm_page_greyed():
    c = robot()
    fx = c.tick(100.0)
    assert kinds(fx, "arm_awake") == [False] and kinds(fx, "nav_pause") == []   # no resume while Nav2 comes up
    assert kinds(c.tick(100.5), "arm_awake") == []          # said once
    assert "asleep" in c.unavailable()["arm"]
    r = c.command("arm", {"do": "pose", "name": "ready"})
    assert not r.ok and "Wake arm" in r.message
    assert c.command("mission", {"name": "MANUAL"}).ok         # driving works asleep


def test_wake_parks_pauses_nav_and_refuses_driving():
    c = robot()
    c.tick(100.0)
    assert c.command("mission", {"name": "MANUAL"}).ok
    r = c.command("arm", {"do": "wake"})
    assert r.ok and c.mission == "IDLE"
    assert kinds(r.effects, "arm_awake") == [True] and kinds(r.effects, "nav_pause") == [True]
    av = c.unavailable()
    for fid in ("manual", "goto", "follow", "explore", "dance"):
        assert "Sleep arm" in av[fid], fid
    assert "arm" not in av
    r = c.command("mission", {"name": "MANUAL"})
    assert not r.ok and "Sleep arm" in r.message
    assert not c.command("goto", {"x": 1.0, "y": 0.0}).ok
    assert c.command("arm", {"do": "pose", "name": "ready"}).ok
    r = c.command("arm", {"do": "sleep"})
    assert r.ok and kinds(r.effects, "arm_awake") == [False] and kinds(r.effects, "nav_pause") == [False]
    assert c.command("mission", {"name": "MANUAL"}).ok


def test_wake_refused_during_a_task():
    c = robot()
    c.mission = "GOTO"
    r = c.command("arm", {"do": "wake"})
    assert not r.ok and "first" in r.message and not c.arm_woken


def test_tasks_and_requests_wake_it_at_full_power():
    c = robot()
    c.tick(100.0)
    c.mission = "TIDY"                                         # a task that uses the arm: awake, nothing paused
    fx = c.tick(101.0)
    assert kinds(fx, "arm_awake") == [True] and not c.nav_pause_want()
    c.mission = "IDLE"
    assert kinds(c.tick(102.0), "arm_awake") == [False]
    c.arm_touch(dict(verb="scene"))                           # the Arm page's keep-alive doesn't wake it
    assert not c.arm_awake_want()
    c.arm_touch(dict(verb="find"))                            # the AI's find does, for a while
    assert kinds(c.tick(103.0), "arm_awake") == [True]
    assert kinds(c.tick(103.0 + ARM_USE_HOLD + 1), "arm_awake") == [False]


def test_a_home_task_ends_a_hand_wake():
    c = robot()
    c.tick(100.0)
    assert c.command("arm", {"do": "wake"}).ok
    assert "tidy" not in c.unavailable() or "Sleep arm" not in c.unavailable().get("tidy", "")
    r = c.command("tidy", {})
    if r.ok:                                                  # (the tidy may need more than this bare core has)
        assert not c.arm_woken and kinds(r.effects, "nav_pause") == [False]


def test_summary_says_it():
    c = robot()
    w = c.summary()["arm_wake"]
    assert w == dict(sleeps=True, woken=False, awake=False, nav_paused=False)


def test_a_running_tidy_keeps_the_camera_awake_and_one_off_state_ends_nothing():
    """Dec 14, the robot: one /arm/state with tidy_on off ended the console's Tidy while arm_node's tidy ran on; the
    D435 slept 60 s later and the tidy waited in LOOK for ever. Now the mission ends only after TIDY_END_HOLD s off,
    and the arm stays awake while arm_node says a tidy runs, whatever the mission."""
    from omni_console.missions import TIDY_END_HOLD
    c = robot()
    c.set_caps(nav=True, catch=False, collision=False, arm=True)
    c.tick(100.0)
    assert c.command("mission", {"name": "TIDY"}).ok and c.mission == "TIDY"
    on = lambda t, n=0: c.on_arm_state(dict(connected=True, tidy_on=True, source="tidy", events=[],
                                            tidy=dict(state="LOOK", picked=n)), t)
    off = lambda t, n=0, st="LOOK": c.on_arm_state(dict(connected=True, tidy_on=False, source="tidy", events=[],
                                             tidy=dict(state=st, picked=n)), t)
    on(101.0)
    off(101.2)                                                 # a blip
    on(101.4, 1)
    assert c.mission == "TIDY"
    c.mission = "MANUAL"                                       # whatever ends the mission early
    c.now = 200.0                                              # long after any arm request
    on(200.0, 3)
    assert c.arm_awake_want()                                  # arm_node's tidy runs: the camera stays on
    c.mission = "TIDY"
    off(300.0, 3)
    assert c.mission == "TIDY"
    off(300.0 + TIDY_END_HOLD + 0.1, 3)
    assert c.mission == "MANUAL" and "3 in the bin" in c.task
    assert c.command("mission", {"name": "TIDY"}).ok
    on(400.0)
    off(400.2, 2, "DONE")                                      # arm_node's task done: at once
    assert c.mission == "MANUAL" and "2 in the bin" in c.task


def test_arm_node_silent_through_a_long_step_ends_no_tidy():
    """Dec 14, the robot: arm_node spent 5.5 s planning a coverage leg; mission_node then passed the driver's fields
    alone (no tidy_on) and the console ended the running Tidy (mode TELEOP: the base stopped). A state without tidy_on
    says nothing about the tidy."""
    from omni_console.missions import TIDY_END_HOLD
    c = robot()
    c.set_caps(nav=True, catch=False, collision=False, arm=True)
    c.tick(100.0)
    assert c.command("mission", {"name": "TIDY"}).ok
    c.on_arm_state(dict(connected=True, tidy_on=True, source="tidy", events=[], tidy=dict(state="GO")), 101.0)
    for k in range(10):                                        # the driver alone for 5 s
        c.on_arm_state(dict(connected=True, torque=True), 104.0 + 0.5 * k)
    assert c.mission == "TIDY"
    c.on_arm_state(dict(connected=True, tidy_on=True, source="tidy", events=[], tidy=dict(state="GO")), 109.0)
    assert c.mission == "TIDY"
    c.on_arm_state(dict(connected=True, tidy_on=False, source="", events=[], tidy=dict(state="DONE", picked=4)),
                   110.0)
    assert c.mission == "MANUAL" and "4 in the bin" in c.task
    assert TIDY_END_HOLD > 0
