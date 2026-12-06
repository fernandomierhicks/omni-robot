"""The shadow nodes' parameter files, from the robot's own (README.md, Phase B). Run in WSL with ROS sourced.

  python3 shadow_params.py slam OUT.yaml [--mode mapping|localization] [--profile full|pi] [--every-scan]
                                         [--map-file PATH_WITHOUT_EXTENSION]
  python3 shadow_params.py height OUT.yaml [--profile full|pi]

slam: omni_bringup.stack.slam_params (the file the robot's launch writes: scan_prep's /scan_filtered, the 6 m range,
the nav profile's edits) from this repo's sources, for a node named offload_slam, on wall time, with no interactive
markers (their topics are /slam_toolbox/*: the robot's). --every-scan drops the travel gates so a parked robot's
scans are all matched: the PC's cost and lateness per scan when the robot can't move (the robot's own SLAM, gated,
matches nothing while parked). height: robot.yaml's height_map section, with what hardware.launch.py adds
(config d435, /scan_filtered, wall time) and the Pi profile's rates only with --profile pi; for offload_height_map.
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
BRINGUP = REPO / "ros" / "src" / "omni_bringup"


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("what", choices=("slam", "height"))
    ap.add_argument("out")
    ap.add_argument("--mode", choices=("mapping", "localization"), default="mapping")
    ap.add_argument("--profile", default="full")
    ap.add_argument("--every-scan", action="store_true")
    ap.add_argument("--map-file", default="")
    a = ap.parse_args()
    sys.path.insert(0, str(BRINGUP))
    from omni_bringup import stack                      # this repo's, not the WSL workspace's install
    stack.cfg = lambda name: str(BRINGUP / "config" / name)
    import yaml

    if a.what == "slam":
        tmp = stack.slam_params(f"slam_{a.mode}.yaml", "/scan_filtered", 6.0, a.profile)
        doc = yaml.safe_load(open(tmp))
        os.unlink(tmp)
        p = doc["slam_toolbox"]["ros__parameters"]
        # map_name is an absolute topic (default /map, the robot's): the namespace doesn't move it
        p.update(use_sim_time=False, enable_interactive_mode=False, map_name="/offload/map")
        if a.every_scan:
            p.update(minimum_travel_distance=0.0, minimum_travel_heading=0.0, minimum_time_interval=0.0)
        if a.map_file:
            p["map_file_name"] = a.map_file
        out = {"/offload/slam": {"ros__parameters": p}}           # the node: slam in namespace /offload
    else:
        robot = yaml.safe_load(open(BRINGUP / "config" / "robot.yaml"))
        p = dict(robot["height_map"]["ros__parameters"])
        p.update(config="d435", scan_topic="/scan_filtered", use_sim_time=False)
        if a.profile == "pi":
            p.update(stack.PI_HEIGHT_MAP)
        out = {"offload_height_map": {"ros__parameters": p}}
    Path(a.out).write_text(yaml.safe_dump(out, sort_keys=False))
    print(f"{a.what} params ({a.profile}{', every scan' if a.every_scan else ''}) -> {a.out}")


if __name__ == "__main__":
    main()
