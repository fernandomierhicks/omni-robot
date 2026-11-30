# Localization study kit (home world)

Started Nov 28, 2026 (Fernando: "I want to still be able to localize and for the robot to know the concept of doors.
Sometimes map areas will be closed off, sometimes open; localization and robustness should still endure.").

The arm robot localizes on a saved map of the v11 home world (`world:=home`) while the house no longer matches it:
doors flipped, opened or ajar, furniture moved, toys and obstacles on the floor, a bad start, a kidnap. Each run drives
a fixed Go To tour of the home's places and logs the robot's map pose against the sim's truth. Results: the v11 README
("Localization in a changed house") and design.md 4.6.

**Run data lives outside Dropbox:** `C:/Users/ferna/localization_runs/` (WSL `/mnt/c/Users/ferna/localization_runs`).
Each run folder: `log.csv` / `events.json` / `summary.json` (nav_speed.py: truth vs map pose at 20 Hz, every leg),
`scans.npz` (scans at 4 Hz with the believed and the true pose), `health.jsonl` and `doors.jsonl` (what
`/localization/health` and `/doors/state` said). Stack logs: `stack_RUN.log`; tour logs: `tour_RUN.log` (batch2).

## The reference map

`ros/maps/home_loc` (Nov 28): a new map by Explore at normal speed with the den's four doors and both closets shut,
the other inner doors open as drawn, furniture as drawn (`furniture:=0`), no clutter: 172 m², walls 95% within 10 cm,
SLAM p95 0.16 m. Its places file is `home.places.json` (same frame: the robot's START), which carries the house's
**doors** (`home.py --map`, `map_doors`: hinge, the leaf's end shut and open, width, rooms either side). AMCL runs use
`maps/home`, the drawings' own map (its den doors drawn open).

## Scenarios (sim options)

| Option | What |
| --- | --- |
| `doors:=name=0..1,...` | the doors' openings over the defaults (bridge_node.parse_doors; `_` for a space). run_stack.sh always shuts the den's four first |
| `furniture:=N` | Nov 28: `home.furniture_layout(N)`: movable pieces shifted 0.12-0.35 m, taken away (~15%), 1-2 chairs added; 0 = as drawn. Seeds 1 (moderate) and 3 (the family sofa gone, more moved) |
| `clutter:=off\|toys\|all` | sim_world's toys, or toys and larger obstacles |
| `--teleport IDX=x,y,yaw` (tour) | nav_speed: the sim moves the robot (world frame, deg) before leg IDX through its control port (`{"teleport": [...]}`, SimCore.kidnap): 0 = a bad start, later = a kidnap |
| `LOCALIZER=amcl MAP=home` | AMCL on the drawn map instead of slam_toolbox on `home_loc` |
| `loc_monitor:=false` | the stack without omni_slam's loc_monitor (the baseline) |

## Tools

| Tool | What |
| --- | --- |
| `run_stack.sh` | the arm step on the home world, ROS domain 71 + SLOT, ports 5871/9491/9493 (+10 per slot); env MAP LOCALIZER DOORS CLUTTER FURNITURE |
| `tour.sh RUN [args]` | the Go To tour (12 places, every room; LEGS overrides) with `scan_log.py`, copied to the runs folder |
| `batch2.sh FILE` | scenario lines `RUN \| env \| tour args`, one fresh stack each, with a start watchdog (Nav2's composed container can stall at load in WSL: retried). `batch.sh` is the first version without it |
| `stop_loc.sh` | stops only this kit's stack and tour in SLOT (INT, then the setsid session) |
| `watch_loc.sh NAME...` | the 5-minute progress check for batch logs `batch_NAME.log` (Git Bash, for a Monitor) |
| `make_map.sh NAME` | the reference map: Explore (normal speed) on a stack started with MAP=home, then `slam_save` |
| `monitor_side.sh` | loc_monitor from source beside a stack built without it, observe-only (the baseline's health log) |
| `loc_report.py RUN... [--md] [--legs]` | per run: pose error p50 / p95 / max, yaw p95, s over 0.3 / 0.5 m, the longest stretch over 0.5 m, recovery after each teleport, legs arrived / falsely arrived / failed, the tour's time, the health's flagged share |
| `health_offline.py RUN [--map]` | the scan-vs-map health signals offline from `scans.npz` (explained / through-wall shares at the believed and the true pose) |
| `console_cmd.py VERB JSON` | one console verb on a running stack |

The place "dining table" (home.PLACES) is unreachable as furnished (0.39 m between the dining chairs and the
sideboard, the robot 0.47 m), and "bathroom 1" lies in unknown space on `home_loc` (Explore never went in): their legs are driven but not scored.

Report every run as a single run: variance is large in this sim.
