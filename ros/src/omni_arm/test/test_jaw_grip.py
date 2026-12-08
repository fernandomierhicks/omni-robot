"""The grip from the jaw's own position and current (omni_arm.jaw_grip, Dec 6): the calibration's fit on cycles like
the bench SO-101's, contact on an object, none closed on nothing; and the pick's CLOSE with it."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from omni_arm.jaw_grip import JawCal, JawGrip, fit  # noqa: E402

CLOSED = math.radians(-1.7)


def cycles(torque=300, stall=0.26, n=3, stop_at=CLOSED):
    """Rows as pen.py jaw writes them: open to 60 deg, close to -10 deg; free motion ~20 mA (spikes to 35), the
    stall at `stall` A once the jaw stops at `stop_at` (the fingers on each other, or on an object)."""
    rng = np.random.default_rng(1)
    rows, t = [], 0.0
    for _ in range(n):
        for phase, a, b in (("open", stop_at, math.radians(59.4)), ("close", math.radians(59.4), stop_at)):
            for k in range(125):                          # 2.5 s at 50 Hz: 1.5 s moving, then at rest
                s = min(1.0, k / 75)
                pos = a + (b - a) * s
                vel = (b - a) / 1.5 if k < 75 else 0.0
                if k < 75:
                    cur = 0.020 + abs(rng.normal(0, 0.006))
                else:
                    cur = (stall if phase == "close" else 0.006) + rng.normal(0, 0.01)
                rows.append(dict(t=f"{t:.3f}", torque=str(torque), phase=phase, goal="0", pos=f"{pos:.4f}",
                                 vel=f"{vel:.4f}", current=f"{cur:.4f}", duty="0"))
                t += 0.02
    return rows


def test_fit_finds_the_closed_jaw_and_a_threshold_between_free_and_stall():
    c = fit(cycles(), 300)
    assert c.closed == pytest.approx(CLOSED, abs=1e-3)
    assert c.opened == pytest.approx(math.radians(59.4), abs=1e-3)
    assert 0.02 < c.free_a < 0.05 and c.stall_a == pytest.approx(0.26, abs=0.01)
    assert c.free_a < c.threshold_a < c.stall_a


def test_fit_refuses_a_stall_no_clearer_than_free_motion():
    with pytest.raises(ValueError):
        fit(cycles(stall=0.03), 300)


def test_contact_on_an_object_but_not_closed_on_nothing():
    c = fit(cycles(), 300)
    g = JawGrip(c)
    for r in cycles(n=1, stop_at=math.radians(25.0)):    # an object holds the fingers at 25 deg
        if r["phase"] == "close":
            g.update(float(r["pos"]), float(r["current"]))
    assert g.contact() and math.degrees(g.contact_q) == pytest.approx(25.0, abs=1.0)
    assert g.holding(math.radians(25.0), 0.25)
    g.reset()
    for r in cycles(n=1):                                # closed on nothing: the current climbs only at the end
        if r["phase"] == "close":
            g.update(float(r["pos"]), float(r["current"]))
    assert not g.contact() and g.reached_closed
    assert not g.holding(CLOSED, 0.25)


def test_the_saved_calibration_loads_back(tmp_path):
    c = fit(cycles(), 300, note="test")
    c.save(tmp_path / "jaw_cal.json")
    d = JawCal.load(tmp_path / "jaw_cal.json")
    assert d == c and JawCal.load(tmp_path / "none.json") is None


def test_the_pick_holds_on_the_jaws_current_not_the_model_gap():
    """CLOSE with a jaw calibration: the jaw stopped at -1 deg (the CAD model's gap reads ~14 mm there: 'held' by
    HELD_GAP) is a miss; stopped at 25 deg with the current up is held; the dropped check uses the closed jaw."""
    from omni_arm.brain_core import ArmState
    from omni_arm.kinematics import ArmConfig, ArmKinematics, config_path
    from omni_arm.pick import Inputs, TidyTask
    task = TidyTask(ArmKinematics(ArmConfig(config_path("d435"))), fixed_base=True)
    task.jaw = JawGrip(fit(cycles(), 300))
    q = np.zeros(6)

    def held(jaw_deg, amps):
        task.jaw.reset()
        q[5] = math.radians(jaw_deg)
        st = ArmState(t=0.0, q=q.copy(), current=np.array([0, 0, 0, 0, 0, amps]))
        for _ in range(5):
            task.jaw.update(q[5], amps)
        return task._held(Inputs((0, 0, 0), st), q)
    assert not held(-1.0, 0.26)                          # closed on nothing (the model's gap would say 14 mm)
    assert held(25.0, 0.26)                              # on the ball
    assert not held(25.0, 0.02)                          # stopped there but not pushing: not a grip
    task.jaw = None
    q[5] = math.radians(-1.0)
    assert task._held(Inputs((0, 0, 0), ArmState(q=q.copy())), q)   # the model's gap alone: the Dec 6 false 'held'
