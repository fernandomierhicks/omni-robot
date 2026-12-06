"""The Arm page's verbs in the console's core (omni_arm manual.py does the planning): goto / preview / nudge / saved
poses pass to arm_node with the request's shape checked, the arm's model is kept for the page, the e-stop and the
manual fields reach the status. ROS-free. Run from the repo root:
    & $py -m pytest -q ros/src/omni_console/test/test_arm_manual.py
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_console.missions import Console  # noqa: E402


def arm_console(**state) -> Console:
    c = Console()
    c.now = 100.0
    c.on_robot_mode("TELEOP adult")
    s = dict(connected=True, out=False, source="hold", events=[], tidy=None, tidy_on=False)
    s.update(state)
    c.on_arm_state(s, c.now)
    return c


def sent(r):
    return [a for k, a in r.effects if k == "arm"]


def test_goto_and_preview_shapes():
    c = arm_console()
    r = c.command("arm", {"do": "goto", "pose": {"x": 0.3, "y": 0, "z": 0.1, "pitch": 90, "roll": 0},
                          "speed": 0.2, "gap_mm": 40})
    assert r.ok
    (req,) = sent(r)
    assert req["verb"] == "goto" and req["pose"]["x"] == 0.3 and req["speed"] == 0.2 and abs(req["gap"] - 0.04) < 1e-9
    r = c.command("arm", {"do": "preview", "name": "ready"})
    assert r.ok and sent(r) == [dict(verb="preview", name="ready")]
    r = c.command("arm", {"do": "goto", "joints": [0, None, 10, None, 0]})
    assert r.ok and sent(r)[0]["joints"] == [0, None, 10, None, 0]
    assert not c.command("arm", {"do": "goto"}).ok                                    # no goal
    assert not c.command("arm", {"do": "goto", "name": "ready", "joints": [0] * 5}).ok   # two goals


def test_nudge_and_saved_poses():
    c = arm_console()
    r = c.command("arm", {"do": "nudge", "dz": 0.01, "frame": "tool", "speed": 0.3})
    assert r.ok and sent(r) == [dict(verb="nudge", frame="tool", dz=0.01, speed=0.3)]
    r = c.command("arm", {"do": "save_pose", "name": " shelf "})
    assert r.ok and sent(r) == [dict(verb="save_pose", name="shelf")]
    assert not c.command("arm", {"do": "save_pose", "name": ""}).ok
    r = c.command("arm", {"do": "delete_pose", "name": "shelf"})
    assert r.ok and sent(r) == [dict(verb="delete_pose", name="shelf")]


def test_refused_while_tidying():
    c = arm_console()
    c.mission = "TIDY"
    assert not c.command("arm", {"do": "goto", "name": "ready"}).ok
    assert not c.command("arm", {"do": "nudge", "dx": 0.01}).ok


def test_model_kept_for_the_page():
    c = arm_console()
    r = c.command("arm", {"do": "model"})
    assert not r.ok and sent(r) == [dict(verb="model")]                    # asked arm_node for it
    model = dict(joints=["shoulder_pan"], chain=[], capsules=[])
    c.on_arm_state(dict(connected=True, events=[], model=model), c.now)
    c.on_arm_state(dict(connected=True, events=[]), c.now + 1)            # later states don't carry it
    r = c.command("arm", {"do": "model"})
    assert r.ok and r.data == model and not sent(r)


def test_summary_carries_manual_and_estop():
    c = arm_console(manual=dict(preview=None, saved={"a": [0] * 6}), estop=True)
    s = c._arm_summary()
    assert s["manual"]["saved"] == {"a": [0] * 6} and s["estop"] is True
