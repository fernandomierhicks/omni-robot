"""The arm's floor reach map (reach_map.py, Dec 14): made for the robot's arm config and current with it, and in the
arm's model for the page. Rerun `python -m omni_arm.reach_map` (from ros/src/omni_arm) after robot_export.py changes
the config."""

import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_arm import reach_map                                                # noqa: E402
from omni_arm.kinematics import config_path                                   # noqa: E402


def test_the_d435_reach_map_is_current_with_its_config():
    cfg = config_path("d435")
    path = reach_map.reach_path(cfg)
    assert path.exists(), f"no {path.name}: run python -m omni_arm.reach_map d435"
    r = json.loads(path.read_text())
    assert r["key"] == reach_map.config_key(cfg), \
        f"{cfg.name} changed since {path.name} was made: rerun python -m omni_arm.reach_map d435"
    assert reach_map.load(cfg) is not None


def test_it_holds_the_centrelines_reach_and_the_camera():
    r = reach_map.load(config_path("d435"))
    mid = min(r["rows"], key=lambda row: abs(row["y"]))
    assert abs(mid["y"]) < 1e-6
    lo, hi = min(a for a, _ in mid["x"]), max(b for _, b in mid["x"])
    assert 0.2 < lo < 0.3 and 0.35 < hi < 0.5                  # design.md 4.5: floor grasps ~0.26-0.40 m ahead
    assert {"pos", "R", "fovy_deg", "width", "height"} <= set(r["camera"])
