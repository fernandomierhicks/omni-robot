"""The console and the house's doors (Nov 28): a door loc_monitor believes shut is a no-go strip, a goal only a shut door
leads to is refused with that reason, and a Go To pauses while the robot is lost and goes on once it is found."""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_console.doors import blocking_doors, strip  # noqa: E402
from omni_console.explore import Grid  # noqa: E402
from omni_console.missions import LOST_GIVE_UP, Console  # noqa: E402

RES = 0.05
DOOR = dict(hinge=[4.0, 2.0], shut=[4.0, 2.9], open=[4.9, 2.0], width=0.9, rooms=["west", "east"])


def flat() -> Grid:
    """Two 4 x 6 m rooms side by side, a wall at x 4.0 with a 0.9 m doorway at y 2.0-2.9."""
    d = np.zeros((120, 160), np.int8)
    d[:2, :] = d[-2:, :] = d[:, :2] = d[:, -2:] = 100
    d[:, 80:82] = 100
    d[40:58, 80:82] = 0
    return Grid(d, RES, 0.0, 0.0)


def ready() -> Console:
    c = Console()
    c.on_robot_mode("TELEOP adult")
    c.set_caps(nav=True, catch=True, collision=False)
    c.set_map("flat", {"east": [6.0, 3.0, 0.0]}, {}, doors={"hall door": DOOR})
    g = flat()
    c.grid_source = lambda: g
    c.pose = ("map", 2.0, 3.0, 0.0)
    return c


def doors_msg(state, conf=0.9):
    return {"map": "flat", "doors": {"hall door": {"state": state, "open": 0.0, "confidence": conf, "age": 5.0}}}


def test_blocking_doors_on_the_grid():
    g = flat()
    assert blocking_doors(g, (2, 3), (6, 3), {"d": DOOR}, {"d"}) == ["d"]
    assert blocking_doors(g, (2, 3), (6, 3), {"d": DOOR}, set()) == []
    assert blocking_doors(g, (2, 3), (1, 1), {"d": DOOR}, {"d"}) == []          # same room
    assert len(strip(DOOR)) == 4


def test_a_shut_leaf_the_live_map_draws_is_still_the_doors_doing():
    """Dec 5 (v13 final d1): slam_toolbox's live /map draws the shut leaf the lidar sees; standing at the door, the
    robot's Go To failed with a planner error instead of the door's name, as opening the door in the check didn't
    open the drawn leaf."""
    g = flat()
    g.data[40:58, 79:83] = 100                                                  # the leaf scanned across the doorway
    assert blocking_doors(g, (3.4, 2.4), (6, 3), {"d": DOOR}, {"d"}) == ["d"]
    assert blocking_doors(g, (3.4, 2.4), (6, 3), {"d": DOOR}, set()) == []


def test_shut_door_is_a_no_go_strip_and_refuses_the_goal():
    c = ready()
    c.on_doors(doors_msg("shut"), 0.0)
    assert "_door hall door" in c.nav_zones()
    fx = c.tick(1.0)
    assert ("masks",) in fx                                    # the keepout mask redrawn
    r = c.command("goto", {"x": 6.0, "y": 3.0, "yaw": 0.0, "name": "east"})
    assert not r.ok and "hall door" in r.message and "shut" in r.message
    assert c.extras()["doors"]["hall door"]["hinge"] == DOOR["hinge"]   # kept when the places are saved


def test_open_or_unsure_door_lets_it_through():
    c = ready()
    c.on_doors(doors_msg("open"), 0.0)
    assert not any(k.startswith("_door") for k in c.nav_zones())
    assert c.command("goto", {"x": 6.0, "y": 3.0, "yaw": 0.0, "name": "east"}).ok
    c2 = ready()
    c2.on_doors(doors_msg("shut", conf=0.4), 0.0)                # not sure it's shut: not a wall
    assert c2.command("goto", {"x": 6.0, "y": 3.0, "yaw": 0.0, "name": "east"}).ok


def test_lost_pauses_relocalizes_and_goes_on():
    c = ready()
    assert c.command("goto", {"x": 3.0, "y": 1.0, "yaw": 0.0, "name": "corner"}).ok
    seq0 = c.goal["seq"]
    c.on_loc_health({"level": "LOST", "speed_scale": 0.0, "reasons": ["relocalizing"]}, 10.0)
    fx = c.tick(10.0)
    assert ("nav_cancel",) in fx and c.goal is None and c.mission == "GOTO" and c.task.startswith("Lost")
    c.on_nav_done(seq0, "canceled", 10.2)                      # the cancel's answer changes nothing
    assert c.mission == "GOTO"
    c.on_loc_health({"level": "OK", "speed_scale": 1.0, "reasons": []}, 12.0)
    fx = c.tick(12.0)
    assert any(f[0] == "nav_goal" for f in fx) and c.goal["name"] == "corner"


def test_lost_too_long_asks_a_person():
    c = ready()
    assert c.command("goto", {"x": 3.0, "y": 1.0, "yaw": 0.0, "name": "corner"}).ok
    c.on_loc_health({"level": "LOST", "speed_scale": 0.0, "reasons": ["relocalization: two places fit equally well"]},
                    10.0)
    c.tick(10.0)
    t = 10.0
    while t < 10.0 + LOST_GIVE_UP + 2:
        t += 1.0
        c.on_loc_health({"level": "LOST", "speed_scale": 0.0, "reasons": ["relocalizing"]}, t)
        c.tick(t)
    assert c.mission == "IDLE" and "Set my position" in c.task


def test_patrol_skips_a_point_behind_a_shut_door():
    c = ready()
    c.routes["loop"] = [(1.0, 1.0, 0.0), (6.0, 3.0, 0.0), (2.0, 4.0, 0.0)]
    c.on_doors(doors_msg("shut"), 0.0)
    assert c.command("patrol", {"route": "loop"}).ok
    fx = c.tick(1.0)
    assert any(f[0] == "nav_goal" for f in fx)                 # point 1, this side
    c.on_nav_done(c.goal["seq"], "succeeded", 2.0)
    t = 2.0
    for _ in range(40):
        t += 0.5
        fx = c.tick(t)
        if any(f[0] == "nav_goal" for f in fx):
            break
    assert abs(c.goal["x"] - 2.0) < 1e-6                       # point 2 (behind the door) skipped
    assert any("skipping point 2" in e[1] for e in c.events)


def test_a_narrow_ajar_door_counts_as_shut():
    c = ready()
    msg = doors_msg("ajar")
    msg["doors"]["hall door"]["open"] = 0.4                       # 0.9 m x sin(36 deg) = 0.53 m clear
    c.on_doors(msg, 0.0)
    assert "_door hall door" in c.nav_zones()
    msg["doors"]["hall door"]["open"] = 0.6                       # 0.73 m clear: passable
    c.on_doors(msg, 1.0)
    assert "_door hall door" not in c.nav_zones()
