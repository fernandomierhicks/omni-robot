"""Fast mode (the nav.fast setting, console_defs FAST_*; design.md 5, Nov 27). Run from the repo root:
    & $py -m pytest -q ros/src/omni_console/test/test_fast_mode.py
"""

import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_console.console_defs import (FAST_EXPLORE, FAST_EXPLORE_FREE, FAST_FULL_PARAMS, FAST_FULL_SPEED,  # noqa: E402
                                      FAST_PARAMS, FAST_SPEED, FAST_TURN, FULL_MAP_PARAMS, NO_DROPS_PARAMS)
from omni_console.missions import Console                                                  # noqa: E402

yaml = pytest.importorskip("yaml")
CONFIG = os.path.join(os.path.dirname(__file__), "..", "..", "omni_bringup", "config")


def ready() -> Console:
    c = Console()
    c.on_robot_mode("TELEOP adult")
    c.set_caps(nav=True, catch=False, collision=False)
    return c


def test_normal_values_are_the_robots_own():
    """Turning Fast mode off writes the normal column back: it must be what the robot starts with."""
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
    assert robot["mode_manager"]["ros__parameters"]["speed_cap"] == FAST_FULL_PARAMS["mode_manager"]["speed_cap"][0]
    assert robot["height_map"]["ros__parameters"]["floor_limit"] == FAST_FULL_PARAMS["height_map"]["floor_limit"][0]
    cm = nav2["collision_monitor"]["ros__parameters"]["FootprintApproach"]
    assert cm["enabled"] == FAST_FULL_PARAMS["collision_monitor"]["FootprintApproach.enabled"][0]
    for node, ps in FULL_MAP_PARAMS.items():
        for name, (normal, _) in ps.items():
            assert robot[node]["ros__parameters"][name] == normal, (node, name)


def test_fast_mode_sets_the_nodes_and_the_speeds():
    c = ready()
    r = c.command("goto", {"x": 3.0, "y": 0.0})
    lim = next(f for f in r.effects if f[0] == "nav_limits")
    assert lim[1] == c.values["goto.speed"] and not [f for f in r.effects if f[0] == "param"]   # normal: nothing set
    r = c.command("set", {"key": "nav.fast", "value": True})
    params = {(f[1], f[2]): f[3] for f in r.effects if f[0] == "param"}
    assert params[("height_map", "brake")] == FAST_PARAMS["height_map"]["brake"][1]
    assert len(params) == sum(len(p) for p in FAST_PARAMS.values())
    lim = next(f for f in r.effects if f[0] == "nav_limits")                # the goal under way speeds up at once
    assert lim[1] == FAST_SPEED and math.isclose(lim[2], math.radians(FAST_TURN))
    c.command("cancel")
    r = c.command("set", {"key": "nav.fast", "value": False})
    params = {(f[1], f[2]): f[3] for f in r.effects if f[0] == "param"}
    assert params[("height_map", "brake")] == FAST_PARAMS["height_map"]["brake"][0]


def test_fast_explore_speed_and_a_saved_setting_applies_before_the_first_goal():
    c = Console(settings={"nav.fast": True})
    c.on_robot_mode("TELEOP adult")
    c.set_caps(nav=True, catch=False, collision=False)
    r = c.command("goto", {"x": 3.0, "y": 0.0})
    assert [f for f in r.effects if f[0] == "param"]                       # pushed with the first goal
    assert next(f for f in r.effects if f[0] == "nav_limits")[1] == FAST_SPEED
    r = c.command("goto", {"x": 1.0, "y": 0.0})
    assert not [f for f in r.effects if f[0] == "param"]                   # once
    c.mission = "EXPLORE"
    assert c._nav_limits(0.5, 90.0)[1] == FAST_EXPLORE


def test_fast_on_a_full_map_drives_at_the_physical_top():
    """On a saved map (SLAM localizing) Go To in Fast mode lifts the software cap, the camera's floor limit and the
    collision monitor's slowdown; Explore (mapping) never does."""
    c = ready()
    c.set_slam(mode="localization", managed=True, map="home", maps=["home"])
    c.command("set", {"key": "nav.fast", "value": True})
    r = c.command("goto", {"x": 3.0, "y": 0.0})
    params = {(f[1], f[2]): f[3] for f in r.effects if f[0] == "param"}
    assert params[("mode_manager", "speed_cap")] == 0.0 and params[("height_map", "floor_limit")] is False
    lim = next(f for f in r.effects if f[0] == "nav_limits")
    assert lim[1] == FAST_FULL_SPEED
    assert ("controller", "FastFollow") in r.effects
    assert c.speed_cap()["speed"] == FAST_FULL_SPEED
    r = c.command("set", {"key": "nav.fast", "value": False})
    params = {(f[1], f[2]): f[3] for f in r.effects if f[0] == "param"}
    assert params[("mode_manager", "speed_cap")] == FAST_FULL_PARAMS["mode_manager"]["speed_cap"][0]
    assert params[("height_map", "floor_limit")] is True
    r = c.command("goto", {"x": 1.0, "y": 0.0})
    assert c.controller == "FastFollow"                                    # still the follower: a full map
    assert next(f for f in r.effects if f[0] == "nav_limits")[1] == c.values["goto.speed"]
    c2 = ready()
    c2.set_slam(mode="mapping", managed=True, map=None, maps=[])
    c2.command("set", {"key": "nav.fast", "value": True})
    assert c2._fast_state() == (True, False, False, False, False)   # not exploring yet: nothing more


def test_the_follower_is_the_default_on_a_full_map_at_any_speed():
    """Nov 27 (Fernando: "make this follower the default when navigating a fully mapped area"): Go To on a saved map
    drives omni::OmniFollower at Go To's own speed with the full map's settings (trusted drawn edges, the guard's
    world-fixed fan), but none of Fast mode's; on a map being made it is MPPI with neither."""
    c = ready()
    c.set_slam(mode="localization", managed=True, map="home", maps=["home"])
    r = c.command("goto", {"x": 3.0, "y": 0.0})
    params = {(f[1], f[2]): f[3] for f in r.effects if f[0] == "param"}
    assert ("controller", "FastFollow") in r.effects
    assert params == {(n, k): v[1] for n, ps in FULL_MAP_PARAMS.items() for k, v in ps.items()}
    assert next(f for f in r.effects if f[0] == "nav_limits")[1] == c.values["goto.speed"]
    m = ready()
    m.set_slam(mode="mapping", managed=True, map=None, maps=[])
    r = m.command("goto", {"x": 3.0, "y": 0.0})
    assert not [f for f in r.effects if f[0] == "param"] and m.controller == "FollowPath"


def test_fast_explore_drives_the_follower_and_no_drops_lifts_the_camera_limits():
    """Nov 27: Fast mode's Explore goals go to omni::OmniFollower with the guard's world-fixed fan; with
    explore.no_drops (every drop closed off) the floor camera's unseen-floor limit is off and it explores at
    FAST_EXPLORE_FREE. Normal Explore stays MPPI with nothing set; a shared parameter isn't undone by another table
    turning off."""
    c = ready()
    c.set_slam(mode="mapping", managed=True, map=None, maps=[])
    c.mission = "EXPLORE"
    fx = c._nav_goal(2.0, 0.0, 0.0, "frontier", c.values["explore.speed"], c.values["goto.turn"])
    assert c.controller == "FollowPath" and not [f for f in fx if f[0] == "param"]
    c.values["nav.fast"] = True
    fx = c._nav_goal(2.0, 0.0, 0.0, "frontier", c.values["explore.speed"], c.values["goto.turn"])
    params = {(f[1], f[2]): f[3] for f in fx if f[0] == "param"}
    assert ("controller", "FastFollow") in fx and params[("mode_manager", "guard_world_fan")] is True
    assert params[("collision_monitor", "FootprintApproach.enabled")] is False
    assert ("height_map", "floor_limit") not in params
    assert next(f for f in fx if f[0] == "nav_limits")[1] == FAST_EXPLORE
    c.values["explore.no_drops"] = True
    fx = c._nav_goal(2.5, 0.0, 0.0, "frontier", c.values["explore.speed"], c.values["goto.turn"])
    params = {(f[1], f[2]): f[3] for f in fx if f[0] == "param"}
    assert params == {("height_map", "floor_limit"): NO_DROPS_PARAMS["height_map"]["floor_limit"][1]}
    assert next(f for f in fx if f[0] == "nav_limits")[1] == FAST_EXPLORE_FREE
    # from Explore to Go To on a full map: guard_world_fan stays on (both tables set it), floor_limit back on
    c.set_slam(mode="localization", managed=True, map="home", maps=["home"])
    c.mission = "GOTO"
    fx = c._nav_goal(1.0, 0.0, 0.0, "x", c.values["goto.speed"], c.values["goto.turn"])
    params = {(f[1], f[2]): f[3] for f in fx if f[0] == "param"}
    assert ("mode_manager", "guard_world_fan") not in params or params[("mode_manager", "guard_world_fan")] is True
    assert c.params_applied[("mode_manager", "guard_world_fan")] is True
