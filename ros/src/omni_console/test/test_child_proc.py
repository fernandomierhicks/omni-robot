"""child_proc.ChildProc (the console's own face_node) and the Face tab's Face on, without ROS."""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_console.child_proc import ChildProc  # noqa: E402
from omni_console.missions import Console  # noqa: E402


class FakeProc:
    def __init__(self, cmd, **kw):
        self.cmd, self.kw, self.pid, self.code, self.signals = cmd, kw, 999999, None, []

    def poll(self):
        return self.code

    def wait(self, timeout=None):
        self.code = 0
        return 0


def test_start_stop_and_its_log(tmp_path):
    made = []
    p = ChildProc("face_node", ["/x/face_node", "--ros-args"], tmp_path / "logs" / "face_node.log",
                  popen=lambda cmd, **kw: made.append(FakeProc(cmd, **kw)) or made[-1])
    assert not p.alive()
    ok, msg = p.start()
    assert ok and p.alive() and made[0].cmd == ["/x/face_node", "--ros-args"]
    assert made[0].kw["start_new_session"]                   # its own group: a stop reaches its children
    assert "face_node --ros-args" in (tmp_path / "logs" / "face_node.log").read_text()
    assert p.pgid_file.read_text() == "999999"
    assert p.start()[0] and len(made) == 1                    # already running: no second copy
    p.stop(wait=True)
    assert not p.alive() and not p.pgid_file.exists()
    assert "isn't running" in p.stop()


def test_one_that_dies_says_why(tmp_path):
    made = []
    p = ChildProc("face_node", ["/x/face_node"], tmp_path / "f.log",
                  popen=lambda cmd, **kw: made.append(FakeProc(cmd, **kw)) or made[-1])
    p.start()
    with open(tmp_path / "f.log", "a") as f:
        f.write("Traceback...\nInvalidParameterTypeException: start_display\n\n")
    made[0].code = 1
    assert p.died() and not p.alive() and "InvalidParameterTypeException" in p.last_line()


def test_a_failed_start_says_why(tmp_path):
    def boom(cmd, **kw):
        raise OSError("no such file")
    p = ChildProc("face_node", ["/nope"], tmp_path / "f.log", popen=boom)
    ok, msg = p.start()
    assert not ok and "no such file" in msg and not p.alive()


def test_face_on_is_a_setting_that_starts_and_stops_the_node():
    c = Console()
    r = c.command("set", {"key": "face.on", "value": True})
    assert r.ok and ("face_proc", True) in r.effects
    r = c.command("set", {"key": "face.on", "value": False})
    assert ("face_proc", False) in r.effects
    assert c.values["face.on"] is False
