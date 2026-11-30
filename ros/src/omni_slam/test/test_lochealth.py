"""omni_slam.lochealth: the levels from the explained share over time, and the relocalization's acceptance."""

import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from omni_slam.lochealth import Reloc, ScanHealth  # noqa: E402


def test_levels_follow_the_share():
    h = ScanHealth()
    t = 0.0
    for _ in range(10):
        t += 0.25
        assert h.update(t, 0.85, 200) == "OK"
    for _ in range(4):                      # a moment of a changed room: the median holds
        t += 0.25
        h.update(t, 0.2, 200)
    assert h.level in ("OK", "DEGRADED", "POOR")
    for _ in range(12):                     # stays low: LOST after lost_after_s
        t += 0.25
        h.update(t, 0.2, 200)
    assert h.level == "LOST"
    d = h.as_dict(["relocalizing"], "searching")
    assert d["speed_scale"] == 0.0 and d["reasons"][0].startswith("the map explains")
    h.reset()
    assert h.level == "OK"


def test_few_points_are_no_evidence():
    h = ScanHealth()
    for k in range(20):
        h.update(k * 0.25, 0.1, 10)
    assert h.level == "OK"


def fix(x, y, yaw, expl=0.9, score=0.8, runner=0.5):
    return SimpleNamespace(pose=(x, y, yaw), explained=expl, score=score, runner_score=runner)


def test_reloc_needs_two_agreeing_clear_fixes():
    r = Reloc()
    assert r.offer(fix(1, 2, 0.1)) is None
    assert r.offer(fix(1.05, 2.0, 0.11)) == (1.05, 2.0, 0.11)
    assert r.offer(fix(1, 2, 0.1)) is None and r.offer(fix(3, 2, 0.1)) is None      # disagree: start over
    assert r.offer(fix(1, 2, 0.1, runner=0.75)) is None                                # a look-alike room
    assert "equally" in r.why_not(fix(1, 2, 0.1, runner=0.75))
    assert r.offer(fix(1, 2, 0.1, expl=0.3)) is None


def test_a_jump_of_the_correction_degrades():
    h = ScanHealth()
    for k in range(8):
        t = k * 0.25
        h.correction(t, 0.01 * k, 0.0)
        assert h.update(t, 0.9, 200) == "OK"
    h.correction(2.25, 2.3, 0.4)                       # slid 2.3 m standing still, the scan still explained
    assert h.update(2.25, 0.9, 200) == "DEGRADED"
    assert any("jumped" in r for r in h.as_dict()["reasons"])
    assert h.update(15.0, 0.9, 200) == "OK"            # held for jump_hold_s, then OK again


def test_reloc_wants_enough_of_the_room():
    r = Reloc()
    few = fix(1, 2, 0.1)
    few.n = 90                                          # the scan hidden by a bed right beside the lidar
    assert r.offer(few) is None and "too little" in r.why_not(few)
