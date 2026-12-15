"""Objects in the console's core (console_objects.py, design.md 4.16): a camera's things in the status, its live
settings, and the actions on one (go beside it, face it, follow a person, pick a small thing), the page's and the AI's.
ROS-free. Run from the repo root:
    & $py -m pytest -q ros/src/omni_console/test
"""

import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_console.console_objects import beside, coerce                       # noqa: E402
from omni_console.missions import Console                                     # noqa: E402

S = "sess-1"


def ready(t=100.0, map_pose=True) -> Console:
    c = Console()
    c.now = t
    c.on_robot_mode("TELEOP adult")
    c.set_caps(nav=True, catch=False, collision=False)
    c.on_arm_state(dict(connected=True, tidy_on=False, events=[]), t)
    c.odom_pose = (0.0, 0.0, 0.0)
    c.pose = ("map", 1.0, 2.0, 0.0) if map_pose else None
    c.on_speed_mode(json.dumps(dict(mode="medium", source="console", cap=1.4, console="medium", radio=False,
                                    caps=dict(slow=0.8, medium=1.4, fast=2.0),
                                    turns=dict(slow=2.0, medium=2.5, fast=3.0))))
    return c


def thing(id_, label, kind, x, y, size=(0.3, 0.3, 0.2), map_off=(1.0, 2.0), **kw):
    """a track as objects_node reports it: odom x, y; the map = odom + map_off (no rotation)"""
    d = dict(id=id_, label=label, kind=kind, score=0.8, alts=[], x=x, y=y, z=size[2] / 2, size=list(size),
             base_x=x, base_y=y, range=math.hypot(x, y), bearing_deg=math.degrees(math.atan2(y, x)), sigma=0.02,
             how="depth", seen_s=0.0, age_s=3.0, hits=10, in_view=True, box=[0, 0, 10, 10])
    if map_off is not None:
        d.update(map_x=x + map_off[0], map_y=y + map_off[1])
    d.update(kw)
    return d


def feed(c, cam="d435", objs=(), **status):
    c.on_objects(cam, dict(t=c.now, camera=cam, frame="odom", objects=list(objs),
                           status=dict(dict(backend="pc", hz=5.0, models=["yolov8s-oiv7"]), **status)), c.now)


def arm(c, t, **kw):
    s = dict(connected=True, tidy_on=False, events=[])
    s.update(kw)
    return list(c.on_arm_state(s, t))


def arm_req(fx, verb):
    return [f[1] for f in fx if f[0] == "arm" and f[1].get("verb") == verb]


# -- the goal beside a thing -------------------------------------------------------------------------------------------
def test_beside_stands_clear_on_the_side_asked_facing_the_thing():
    robot, table, size = (0.0, 0.0), (3.0, 0.0), (1.2, 0.8, 0.75)
    gx, gy, yaw = beside(table, size, robot, "left", robot_radius=0.24, margin=0.15)
    assert gx == pytest.approx(3.0) and gy == pytest.approx(0.6 + 0.24 + 0.15)
    assert yaw == pytest.approx(-math.pi / 2)
    gx, gy, yaw = beside(table, size, robot, "front")
    assert gx == pytest.approx(3.0 - 0.4 - 0.39) and gy == pytest.approx(0.0) and yaw == pytest.approx(0.0)
    gx, gy, yaw = beside(table, size, robot, "behind")
    assert gx == pytest.approx(3.0 + 0.4 + 0.39) and yaw == pytest.approx(math.pi)
    gx, gy, _ = beside(table, size, robot, "right")
    assert gy < 0
    with pytest.raises(ValueError):
        beside(table, size, robot, "above")


# -- the status and the settings ---------------------------------------------------------------------------------------
def test_a_cameras_things_are_in_the_status_and_go_stale():
    c = ready()
    assert c.summary()["objects"] is None
    feed(c, objs=[thing(4, "Person", "person", 2.0, 0.0), thing(7, "Footwear", "small", 1.0, 0.5)])
    o = c.summary()["objects"]["d435"]
    assert o["up"] and o["n"] == 2 and [x["id"] for x in o["objects"]] == [4, 7]
    assert o["objects"][1]["map_x"] == pytest.approx(2.0) and o["status"]["backend"] == "pc"
    c.now += 10.0
    assert not c.summary()["objects"]["d435"]["up"]


def test_settings_go_to_the_cameras_node_as_its_parameters():
    c = ready()
    assert not c.command("objects_set", dict(camera="d435", key="rate", value=3)).ok      # no node yet
    feed(c)
    r = c.command("objects_set", dict(camera="d435", key="rate", value="3"))
    assert r.ok and r.effects == (("param", "objects_d435", "rate", 3.0),)
    r = c.command("objects_set", dict(camera="d435", key="enabled", value=False))
    assert r.effects == (("param", "objects_d435", "enabled", False),)
    r = c.command("objects_set", dict(camera="d435", key="models", value="yolov8m-oiv7, yolo11s"))
    assert r.effects == (("param", "objects_d435", "models", "yolov8m-oiv7,yolo11s"),)
    for key, bad in (("rate", 99), ("backend", "gpu"), ("models", "a;rm -rf"), ("nope", 1), ("view_width", 5)):
        assert not c.command("objects_set", dict(camera="d435", key=key, value=bad)).ok, key
    assert not c.command("objects_set", dict(camera="kitchen", key="rate", value=3)).ok
    assert coerce("miss_frames", "7") == 7 and isinstance(coerce("miss_frames", "7"), int)


# -- the actions ------------------------------------------------------------------------------------------------------
def test_go_to_the_left_of_the_table_is_a_map_goal_beside_it_facing_it():
    c = ready()
    feed(c, objs=[thing(3, "Table", "thing", 3.0, 0.0, size=(1.2, 0.8, 0.75))])
    r = c.command("object_act", dict(camera="d435", id=3, action="goto", side="left"))
    assert r.ok and c.mission == "GOTO", r.message
    g = c.goal
    assert (g["x"], g["y"]) == pytest.approx((4.0, 2.0 + 0.6 + 0.39)) and g["yaw"] == pytest.approx(-math.pi / 2)
    assert "the left of the Table 3" in c.task
    c.command("stop")
    r = c.command("object_act", dict(camera="d435", id=3, action="look"))
    assert r.ok and (c.goal["x"], c.goal["y"]) == (1.0, 2.0) and c.goal["yaw"] == pytest.approx(0.0)


def test_actions_refuse_what_they_cant_do():
    c = ready()
    feed(c, objs=[thing(3, "Table", "thing", 3.0, 0.0), thing(5, "Person", "person", 2.0, 0.0),
                  thing(6, "Ball", "small", 0.8, 0.0, map_off=None)])
    assert not c.command("object_act", dict(camera="d435", id=99, action="goto")).ok               # no such thing
    assert not c.command("object_act", dict(camera="d435", id=3, action="follow")).ok              # not a person
    assert not c.command("object_act", dict(camera="d435", id=3, action="pick")).ok                # not small
    assert not c.command("object_act", dict(camera="d435", id=5, action="pick")).ok                # a person
    assert not c.command("object_act", dict(camera="d435", id=6, action="goto")).ok                # no map place
    assert not c.command("object_act", dict(camera="d435", id=3, action="goto", side="above")).ok
    assert not c.command("object_act", dict(camera="d435", id=3, action="dance")).ok
    c.now += 10.0                                                                                  # the node went silent
    assert not c.command("object_act", dict(camera="d435", id=3, action="goto")).ok
    assert c.mission != "GOTO"


def test_follow_starts_on_the_person_picked():
    c = ready()
    feed(c, objs=[thing(5, "Person", "person", 2.0, 0.5), thing(8, "Person", "person", 1.5, -1.0)])
    r = c.command("object_act", dict(camera="d435", id=5, action="follow"))
    assert r.ok and c.mission == "FOLLOW"
    assert c.follower.target == (2.0, 0.5) and c.follower.phase == "follow"
    c.on_people([(1.5, -1.0), (2.1, 0.45)], c.now + 0.1)                   # the lidar's two people: it keeps the one picked
    assert math.hypot(c.follower.target[0] - 2.05, c.follower.target[1] - 0.475) < 1e-6


def test_pick_drives_closer_finds_it_with_the_arm_and_tidies_that_one():
    c = ready()
    feed(c, objs=[thing(7, "Footwear", "small", 2.5, 0.0)])
    r = c.command("object_act", dict(camera="d435", id=7, action="pick"))
    assert r.ok and c.mission == "OBJECT", r.message
    g = c.goal                                                              # Nav2 to 0.6 m short of it (map 3.5, 2.0)
    assert math.hypot(3.5 - g["x"], 2.0 - g["y"]) == pytest.approx(0.6) and g["yaw"] == pytest.approx(0.0)
    c.odom_pose = (1.9, 0.0, 0.0)
    feed(c, objs=[thing(7, "Footwear", "small", 2.52, 0.01)])              # the camera's newer place
    c.on_nav_done(g["seq"], "succeeded")
    find = arm_req(c.pop_fx(), "find")[0]
    assert find["color"] is None and find["shape"] == "any"
    cands = [dict(id=11, x=2.2, y=0.4, range_m=0.5), dict(id=12, x=2.6, y=0.05, range_m=0.7)]
    fx = arm(c, 101, found=dict(id=find["id"], candidates=cands))
    tidy = arm_req(fx, "tidy")[0]
    assert tidy["only"] == 12 and not tidy.get("keep") and ("set_mode", "PICK", False) in fx
    arm(c, 102, tidy_on=True, tidy=dict(state="APPROACH"))
    assert "approach" in c.task
    fx = arm(c, 130, tidy_on=False, tidy=dict(state="DONE", outcome="picked", stages=dict(released=True)))
    assert c.mission == "MANUAL" and "over the bin" in c.task


def test_pick_gives_up_when_the_arm_doesnt_see_it_where_the_camera_put_it():
    c = ready()
    feed(c, objs=[thing(7, "Ball", "small", 0.8, 0.0)])
    r = c.command("object_act", dict(camera="d435", id=7, action="pick"))       # near: the find at once
    find = arm_req(r.effects, "find")[0]
    arm(c, 101, found=dict(id=find["id"], candidates=[dict(id=2, x=0.8, y=0.8, range_m=1.1)]))
    assert c.mission == "MANUAL" and "doesn't find" in c.task


def test_the_ai_acts_on_things_as_tasks():
    c = ready()
    assert c.command("ai_lease", dict(session=S, ttl_s=3.0)).ok
    feed(c, objs=[thing(3, "Table", "thing", 3.0, 0.0), thing(7, "Ball", "small", 0.9, 0.0)])
    r = c.command("object_act", dict(camera="d435", id=3, action="goto", side="front", ai=S, request_id="r1"))
    assert r.ok and r.data["kind"] == "goto" and r.data["state"] == "RUNNING", r.message
    t = c.ai_book.get(r.data["task_id"])
    assert t.result["object"]["label"] == "Table"
    again = c.command("object_act", dict(camera="d435", id=3, action="goto", side="front", ai=S, request_id="r1"))
    assert again.data["task_id"] == r.data["task_id"]                             # a retry: the same task
    busy = c.command("object_act", dict(camera="d435", id=7, action="pick", ai=S, request_id="r2"))
    assert not busy.ok and busy.data["error"] == "busy"
    c.command("cancel", dict(task_id=t.id, ai=S))
    c.now += 0.1
    r = c.command("object_act", dict(camera="d435", id=7, action="pick", ai=S, request_id="r3"))
    assert r.ok and r.data["kind"] == "mission" and c.mission == "OBJECT", r.message
    find = arm_req(r.effects, "find")[0]
    arm(c, c.now + 1, found=dict(id=find["id"], candidates=[dict(id=4, x=0.92, y=0.02, range_m=0.9)]))
    arm(c, c.now + 2, tidy_on=True, tidy=dict(state="APPROACH"))
    arm(c, c.now + 30, tidy_on=False, tidy=dict(state="DONE", outcome="picked"))
    assert c.ai_book.get(r.data["task_id"]).state == "SUCCEEDED"


def test_a_page_action_takes_the_robot_back_from_the_ai():
    c = ready()
    assert c.command("ai_lease", dict(session=S, ttl_s=3.0)).ok
    feed(c, objs=[thing(3, "Table", "thing", 3.0, 0.0)])
    r = c.command("object_act", dict(camera="d435", id=3, action="goto", ai=S, request_id="a"))
    assert r.ok
    c.command("object_act", dict(camera="d435", id=3, action="look"))
    assert c.ai_book.get(r.data["task_id"]).state == "CANCELLED"
