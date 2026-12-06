"""Navigation drives as Fast mode did (console_defs FAST_*; design.md 5, Nov 27), at every speed since Dec 1 (Fernando:
"keep navfast and just cap it with 3 different speed limits"), and the speed mode (slow / medium / fast) caps it and
every other way of driving. Run from the repo root:
    & $py -m pytest -q ros/src/omni_console/test/test_fast_mode.py
"""

import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_console.console_defs import (FAST_EXPLORE, FAST_EXPLORE_FREE, FAST_EXPLORE_PARAMS,  # noqa: E402
                                      FAST_FULL_PARAMS, FAST_FULL_SPEED, FAST_PARAMS, FAST_SPEED, FAST_TURN,
                                      FULL_MAP_PARAMS, NO_DROPS_PARAMS, SPEED_CAPS, SPEED_START,
                                      SPEED_TURNS)
from omni_console.missions import Console                                                  # noqa: E402

yaml = pytest.importorskip("yaml")
CONFIG = os.path.join(os.path.dirname(__file__), "..", "..", "omni_bringup", "config")


def speed(c: Console, mode: str, source: str = "console", console: str | None = None) -> tuple:
    """mode_manager's /speed_mode, as it publishes it."""
    return c.on_speed_mode(json.dumps(dict(mode=mode, source=source, cap=SPEED_CAPS[mode], console=console or mode,
                                           radio=source == "radio", caps=SPEED_CAPS)))


def ready(mode: str = "fast") -> Console:
    c = Console()
    c.on_robot_mode("TELEOP adult")
    c.set_caps(nav=True, catch=False, collision=False)
    speed(c, mode)
    return c


def test_normal_values_are_the_robots_own():
    """The nodes start at the normal column; the first goal pushes the fast one."""
    robot = yaml.safe_load(open(os.path.join(CONFIG, "robot.yaml")))
    nav2 = yaml.safe_load(open(os.path.join(CONFIG, "nav2.yaml")))
    for name, (normal, _) in FAST_PARAMS["height_map"].items():
        assert robot["height_map"]["ros__parameters"][name] == normal, name
    assert robot["heading_node"]["ros__parameters"]["yaw_accel"] == FAST_PARAMS["heading_node"]["yaw_accel"][0]
    vs = nav2["velocity_smoother"]["ros__parameters"]
    for name, (normal, _) in FAST_PARAMS["velocity_smoother"].items():
        assert vs[name] == normal, name
    mppi = nav2["controller_server"]["ros__parameters"]["FollowPath"]
    for name, (normal, _) in {**FAST_PARAMS["controller_server"], **FAST_FULL_PARAMS["controller_server"]}.items():
        assert mppi[name.split(".", 1)[1]] == normal, name
    assert robot["height_map"]["ros__parameters"]["floor_limit"] == FAST_FULL_PARAMS["height_map"]["floor_limit"][0]
    cm = nav2["collision_monitor"]["ros__parameters"]["FootprintApproach"]
    assert cm["enabled"] == FAST_FULL_PARAMS["collision_monitor"]["FootprintApproach.enabled"][0]
    for node, ps in FULL_MAP_PARAMS.items():
        for name, (normal, _) in ps.items():
            assert robot[node]["ros__parameters"][name] == normal, (node, name)


def test_the_speed_modes_are_the_robots_own():
    """The console's fallback caps and start mode are robot.yaml's (mode_manager reports its own once running)."""
    mm = yaml.safe_load(open(os.path.join(CONFIG, "robot.yaml")))["mode_manager"]["ros__parameters"]
    assert {m: mm[f"speed_{m}"] for m in SPEED_CAPS} == SPEED_CAPS
    assert {m: mm[f"turn_{m}"] for m in SPEED_TURNS} == SPEED_TURNS
    assert max(SPEED_CAPS.values()) <= mm["speed_ceiling"] == 2.0           # Dec 5: nothing above 2 m/s for now
    assert mm["speed_mode"] == SPEED_START == "slow"
    assert mm["rc_speed_channel"] == 7


def test_the_first_goal_pushes_fasts_values_once():
    c = ready()
    r = c.command("goto", {"x": 3.0, "y": 0.0})
    params = {(f[1], f[2]): f[3] for f in r.effects if f[0] == "param"}
    assert params[("height_map", "brake")] == FAST_PARAMS["height_map"]["brake"][1]
    assert ("controller", "FastFollow") in r.effects                         # one controller, on any map
    lim = next(f for f in r.effects if f[0] == "nav_limits")
    assert lim[1] == FAST_SPEED == SPEED_CAPS["fast"]                       # Dec 5: fast is 2 m/s
    assert math.isclose(lim[2], min(math.radians(FAST_TURN), SPEED_TURNS["fast"]))   # under fast's turn rate
    r = c.command("goto", {"x": 1.0, "y": 0.0})
    assert not [f for f in r.effects if f[0] == "param"]                    # once


def test_the_speed_mode_caps_navigation_and_a_change_applies_on_the_way():
    c = ready("slow")
    r = c.command("goto", {"x": 3.0, "y": 0.0})
    assert next(f for f in r.effects if f[0] == "nav_limits")[1] == SPEED_CAPS["slow"]
    assert c.speed_cap() == dict(speed=SPEED_CAPS["slow"], reason="slow speed")
    fx = speed(c, "medium")                                                  # the goal under way takes the new cap
    assert next(f for f in fx if f[0] == "nav_limits")[1] == SPEED_CAPS["medium"]
    assert speed(c, "medium") == ()                                          # no change: nothing


def test_fast_on_a_full_map_drives_at_the_speed_modes_top():
    """On a saved map (SLAM localizing) Go To lifts the camera's floor limit and the collision monitor's slowdown
    and asks FAST_FULL_SPEED, which fast caps (Dec 5: 2 m/s, nothing faster for now); medium caps it lower."""
    c = ready()
    c.set_slam(mode="localization", managed=True, map="home", maps=["home"])
    r = c.command("goto", {"x": 3.0, "y": 0.0})
    params = {(f[1], f[2]): f[3] for f in r.effects if f[0] == "param"}
    assert params[("height_map", "floor_limit")] is False
    assert params[("collision_monitor", "FootprintApproach.enabled")] is False
    assert params[("mode_manager", "guard_world_fan")] is True
    assert next(f for f in r.effects if f[0] == "nav_limits")[1] == min(FAST_FULL_SPEED, SPEED_CAPS["fast"]) == 2.0
    assert c.speed_cap()["speed"] == 2.0
    fx = speed(c, "medium")
    assert next(f for f in fx if f[0] == "nav_limits")[1] == SPEED_CAPS["medium"]


def test_a_map_being_made_drives_the_follower_and_no_drops_lifts_the_camera_limits():
    """Explore (and Go To while mapping) drive omni::OmniFollower with the guard's world-fixed fan and no collision
    monitor slowdown; with explore.no_drops the floor camera's unseen-floor limit is off and it explores at
    FAST_EXPLORE_FREE. A shared parameter isn't undone by another table turning off."""
    c = ready()
    c.set_slam(mode="mapping", managed=True, map=None, maps=[])
    c.mission = "EXPLORE"
    fx = c._nav_goal(2.0, 0.0, 0.0, "frontier", c.values["goto.turn"])
    params = {(f[1], f[2]): f[3] for f in fx if f[0] == "param"}
    assert ("controller", "FastFollow") in fx
    for node, ps in FAST_EXPLORE_PARAMS.items():
        for k, v in ps.items():
            assert params[(node, k)] == v[1], (node, k)
    assert ("height_map", "floor_limit") not in params
    assert next(f for f in fx if f[0] == "nav_limits")[1] == FAST_EXPLORE
    c.values["explore.no_drops"] = True
    fx = c._nav_goal(2.5, 0.0, 0.0, "frontier", c.values["goto.turn"])
    params = {(f[1], f[2]): f[3] for f in fx if f[0] == "param"}
    assert params == {("height_map", "floor_limit"): NO_DROPS_PARAMS["height_map"]["floor_limit"][1]}
    assert next(f for f in fx if f[0] == "nav_limits")[1] == FAST_EXPLORE_FREE
    # from Explore to Go To on a full map: guard_world_fan stays on (both tables set it)
    c.set_slam(mode="localization", managed=True, map="home", maps=["home"])
    c.mission = "GOTO"
    fx = c._nav_goal(1.0, 0.0, 0.0, "x", c.values["goto.turn"])
    params = {(f[1], f[2]): f[3] for f in fx if f[0] == "param"}
    assert ("mode_manager", "guard_world_fan") not in params or params[("mode_manager", "guard_world_fan")] is True
    assert c.params_applied[("mode_manager", "guard_world_fan")] is True
    g = ready()
    g.set_slam(mode="mapping", managed=True, map=None, maps=[])
    r = g.command("goto", {"x": 3.0, "y": 0.0})                             # Go To on a map being made: the same
    params = {(f[1], f[2]): f[3] for f in r.effects if f[0] == "param"}
    assert g.controller == "FastFollow" and params[("collision_monitor", "FootprintApproach.enabled")] is False


def test_the_speed_verb_and_the_radios_switch():
    """The console asks mode_manager (/speed_mode/set); the radio's switch C rules while it's linked: the page's
    choice is still sent (kept for when the radio drops) but refused with the reason."""
    c = ready("slow")
    r = c.command("speed", {"mode": "medium"})
    assert r.ok and r.effects == (("speed_mode", "medium"),)
    assert not c.command("speed", {"mode": "warp"}).ok
    speed(c, "fast", source="radio", console="medium")
    assert c.speed_status()["mode"] == "fast" and c.speed_status()["source"] == "radio"
    r = c.command("speed", {"mode": "slow"})
    assert not r.ok and "switch C" in r.message and r.effects == (("speed_mode", "slow"),)
    assert c.speed_cap()["reason"] == "fast speed (radio switch C)"


def test_full_stick_is_the_speed_modes_top_and_unknown_is_slow():
    c = Console()
    c.on_robot_mode("TELEOP adult")
    assert c.speed_mode() == "slow" and c.speed_status()["known"] is False    # before mode_manager reports: slow
    c.command("mission", {"name": "MANUAL"})
    c.manual_input(1.0, 0.0, 0.0, False, 0.0)
    c.now = 0.05
    assert c.manual_output(0.05)[0] == pytest.approx(SPEED_CAPS["slow"])
    speed(c, "fast")
    assert c.manual_output(0.05)[0] == pytest.approx(SPEED_CAPS["fast"])
