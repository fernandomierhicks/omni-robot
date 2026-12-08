"""The arm pen's robot config: robot_arm_d435.json (or, once tagcal.py has run, this arm's calibrated
robot_arm_cal.json) with the robot lowered onto the pen's surface.

The robot's stack wants the floor at base_link z 0, 218.5 mm under the arm's mounting face. A pen whose surface is
higher (d435_bridge.py --probe: "the camera N mm over the floor plane") gets a copy of the config with everything over
the floor (the arm's base, the cameras, the bin, the frames, the robot's keep-out volumes) that much lower, so the
surface is the floor: the vision finds it and the planner's floor is on it. `omni.sh arm-bench --pen` uses
robot_arm_pen.json in this folder when it exists (hardware.launch.py arm_config:=...).

    python pen_config.py --camera-height 131.4      # the probe's height, mm
    python pen_config.py --drop 57.4                # or the difference itself, mm
"""
import argparse
import copy
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
# this arm's calibration (tagcal.py, at the robot's floor height) when there is one, else the robot's drawing
SRC = HERE / "robot_arm_cal.json"
if not SRC.exists():
    SRC = HERE.parents[1] / "ros" / "src" / "omni_arm" / "omni_arm" / "config" / "robot_arm_d435.json"
OUT = HERE / "robot_arm_pen.json"


def lowered(cfg: dict, d: float) -> dict:
    """A copy of cfg with everything over the floor d m lower (the floor keep-out stays at the floor)."""
    c = copy.deepcopy(cfg)
    c["arm"]["chain"][0]["pos"][2] = round(c["arm"]["chain"][0]["pos"][2] - d, 6)
    c["bin"]["centre"][2] = round(c["bin"]["centre"][2] - d, 6)
    for cam in c["cameras"]:
        cam["pos"][2] = round(cam["pos"][2] - d, 6)
    for f in c["frames"]:
        if f["parent"] == "base_link":
            f["xyz"][2] = round(f["xyz"][2] - d, 6)
    for k in c["keep_out"]:
        if k["kind"] in ("ring", "cylinder"):
            k["z1"] = round(max(0.0, k["z1"] - d), 6)
        elif k["kind"] == "box":
            k["min"][2] = round(max(0.0, k["min"][2] - d), 6)
            k["max"][2] = round(max(0.0, k["max"][2] - d), 6)
    c["generated_by"] = f"characterization/arm/pen_config.py: {SRC.name} lowered {1000 * d:.1f} mm (the pen)"
    if "calibration" in cfg:
        c["calibration"] = dict(cfg["calibration"], pen_drop_m=round(d, 6))
    return c


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--camera-height", type=float, help="mm: the probe's camera height over the pen's surface")
    g.add_argument("--drop", type=float, help="mm: how much higher the surface is than the robot's floor")
    ap.add_argument("--out", default=str(OUT))
    a = ap.parse_args()
    cfg = json.loads(SRC.read_text())
    d = (a.drop if a.drop is not None else 1000 * cfg["cameras"][0]["pos"][2] - a.camera_height) / 1000.0
    if not -0.10 < d < 0.15:
        ap.error(f"a {1000 * d:.1f} mm drop: outside -100-150 mm")
    Path(a.out).write_text(json.dumps(lowered(cfg, d), indent=2) + "\n")
    print(f"{a.out}: the robot {1000 * d:.1f} mm lower (arm mount z {cfg['arm']['chain'][0]['pos'][2] - d:.4f}, "
          f"D435 z {cfg['cameras'][0]['pos'][2] - d:.4f})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
