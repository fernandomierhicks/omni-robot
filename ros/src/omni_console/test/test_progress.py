"""The band's mission strip (progress.py, Dec 14): steps from each mission's own reports, loops, retries, endings.
ROS-free. Run from the repo root:
    & $py -m pytest -q ros/src/omni_console/test/test_progress.py
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_console.missions import Console                                     # noqa: E402
from omni_console.progress import LIT_S, Progress                             # noqa: E402


def states(v):
    return [s["state"] for s in v["steps"]]


def tidy(state, picked=0, failed=0, skipped=0, tries=0, **kw):
    return dict(state=state, picked=picked, failed=failed, skipped=skipped, tries=tries, **kw)


def test_tidy_steps_follow_the_arms_states():
    p = Progress()
    v = p.update(0.0, "TIDY", "Tidying", tidy=tidy("LOOK"))
    assert [s["label"] for s in v["steps"]] == ["Search", "Drive", "Look", "Pick", "Bin"]
    assert states(v) == ["now", "next", "next", "next", "next"] and v["loop"] == dict(n=0, lit=False)
    assert states(p.update(1.0, "TIDY", "", tidy=tidy("CREEP"))) == ["done", "now", "next", "next", "next"]
    assert states(p.update(2.0, "TIDY", "", tidy=tidy("REFINE")))[2] == "now"
    assert states(p.update(3.0, "TIDY", "", tidy=tidy("CLOSE")))[3] == "now"
    v = p.update(4.0, "TIDY", "", tidy=tidy("STOW"))           # a stow keeps the step it follows
    assert states(v)[3] == "now"
    assert states(p.update(5.0, "TIDY", "", tidy=tidy("TO_BIN"))) == ["done"] * 4 + ["now"]


def test_a_retry_shows_orange_and_a_loop_back_lights_the_arrow():
    p = Progress()
    p.update(0.0, "TIDY", "", tidy=tidy("DESCEND"))
    v = p.update(1.0, "TIDY", "", tidy=tidy("STOW", tries=1))       # the grasp missed: stow, then a fresh look
    assert states(v)[3] == "retry"
    v = p.update(2.0, "TIDY", "", tidy=tidy("HOVER", tries=1))
    assert states(v)[2] == "retry"
    v = p.update(10.0, "TIDY", "", tidy=tidy("LOOK", picked=1))     # one in the bin: back to Search
    assert states(v)[0] == "now" and v["loop"] == dict(n=1, lit=True) and v["count"] == "1 in bin"
    assert p.update(10.0 + LIT_S + 0.1, "TIDY", "", tidy=tidy("LOOK", picked=1))["loop"]["lit"] is False


def test_tower_has_no_look_or_bin_and_counts_its_height():
    p = Progress()
    v = p.update(0.0, "TOWER", "", tidy=tidy("HOVER", tower=dict(n=1)))
    assert [s["label"] for s in v["steps"]] == ["Search", "Drive", "Pick", "Place"]
    assert states(v)[2] == "now" and v["count"] == "1 high"
    v = p.update(1.0, "TOWER", "", tidy=tidy("P_DESCEND", tower=dict(n=2)))
    assert states(v)[3] == "now" and v["loop"]["n"] == 2


def test_fetch_message_explore_and_patrol():
    p = Progress()
    v = p.update(0.0, "FETCH", "Fetch: bringing it", fun=dict(kind="fetch", phase="deliver"))
    assert states(v) == ["done", "done", "done", "now", "next", "next"] and v["loop"] is None
    v = p.update(0.0, "MESSAGE", "", fun=dict(kind="message", phase="look", rooms=["hall", "kitchen"], i=1))
    assert states(v)[1] == "now" and v["count"] == "room 2 of 2" and v["loop"]["n"] == 1
    v = p.update(0.0, "EXPLORE", "", explore=dict(phase="explore", info=dict(known_m2=41.2)))
    assert states(v) == ["done", "now", "next"] and v["count"] == "41 m²"
    v = p.update(0.0, "PATROL", "", patrol=dict(i=2, n=4, lap=1, laps=3))
    assert len(v["steps"]) == 4 and states(v)[2] == "now" and v["count"] == "lap 2 of 3"
    v = p.update(0.0, "GOTO", "Going to the kitchen: 2.0 m left", 0.4)
    assert v["steps"] == [] and v["frac"] == 0.4 and v["now"].startswith("Going")


def test_an_ending_stays_until_something_new_starts():
    p = Progress()
    p.update(0.0, "TIDY", "", tidy=tidy("CLOSE"), arm_text="closing the gripper on object 3")
    p.end(1.0, "failed", "Tidy stopped: servo feedback unhealthy")
    v = p.update(2.0, "MANUAL", "Ready to drive")
    assert v["ended"]["state"] == "failed" and states(v)[3] == "fail" and v["now"].startswith("Tidy stopped")
    assert p.update(30.0, "MANUAL", "")["ended"] is not None           # failures stay (10 min)
    assert p.update(30.0, "GOTO", "Going")["ended"] is None             # something new: gone
    p.update(40.0, "TIDY", "", tidy=tidy("TO_BIN"))
    p.end(41.0, "done", "Tidy done: 3 in the bin")
    v = p.update(42.0, "MANUAL", "")
    assert states(v) == ["done"] * 5 and v["ended"]["state"] == "done"
    assert p.update(200.0, "MANUAL", "")["ended"] is None               # a success goes after a minute


def test_the_console_reports_the_strip_with_the_arms_words_and_time():
    c = Console()
    c.now = 100.0
    assert c.summary()["strip"]["mission"] == c.mission
    c.mission, c.task = "TIDY", "Tidying"
    c._act_open()
    c.on_arm_state(dict(connected=True, events=[], tidy_on=True, tidy=tidy("LOOK")), c.now)
    c.on_arm_state(dict(connected=True, events=[dict(n=1, text="tidy: over object 3")], tidy_on=True,
                        tidy=tidy("HOVER")), c.now + 1)
    s = c.summary()["strip"]
    assert s["name"] == "Tidy" and s["page"] == "tidy" and states(s)[2] == "now"
    assert s["now"] == "over object 3" and s["elapsed_s"] is not None
    assert [f[2] for f in s["feed"]] == ["Started Tidy", "over object 3"]    # the event came before a status


def test_the_feed_says_what_happened_and_rides_only_when_it_changed():
    p = Progress()
    v = p.update(0.0, "TIDY", "Tidying", tidy=tidy("LOOK"))
    assert v["feed"] == [[0.0, "info", "Started Tidy: Tidying"]]
    assert "feed" not in p.update(0.1, "TIDY", "", tidy=tidy("LOOK"))      # unchanged: not sent again (10 Hz)
    p.say(5.0, "object 3: try 2 after a fresh look")
    p.say(5.0, "object 3: try 2 after a fresh look")                      # said once
    p.say(9.0, "object 3 in the bin (1 so far)")
    v = p.update(9.1, "TIDY", "", tidy=tidy("STOW", picked=1))
    assert [f[1] for f in v["feed"]] == ["info", "warn", "ok"] and v["feed"][-1][0] == 9.0
    p.end(12.0, "done", "Tidy done: 1 in the bin")
    v = p.update(12.1, "MANUAL", "")
    assert v["ended"] and v["feed"][-1] == [12.0, "ok", "Done: Tidy done: 1 in the bin"]
    for k in range(20):                                                   # and once a second regardless
        if "feed" in p.update(13.0 + k * 0.1, "MANUAL", ""):
            break
    else:
        raise AssertionError("the feed never rode again")
    p.update(20.0, "PATROL", "Patrolling", patrol=dict(i=0, n=3, lap=0))  # something new: a fresh feed
    v = p.update(21.0, "PATROL", "Patrolling", patrol=dict(i=1, n=3, lap=0))
    assert [f[2] for f in v["feed"]] == ["Started Patrol: Patrolling", "On to point 2"] and v["feed"][1][0] == 1.0
    v = p.update(22.0, "EXPLORE", "Exploring", explore=dict(phase="wait"))
    v = p.update(23.0, "EXPLORE", "Exploring: 12 m² so far", explore=dict(phase="explore"))
    assert v["feed"][-1][2] == "Explore: Exploring: 12 m² so far"
