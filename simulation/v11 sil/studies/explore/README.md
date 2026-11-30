# Explore tuning kit (home world)

Tools for tuning the console's Explore (`ros/src/omni_console/omni_console/explore.py` `frontier_goal`, `missions.py`
`_explore_tick`) and its driving (`omni_cpp` `omni_follow` / `racing_line`, Fast Explore) in the v11 sim's home world
(`world:=home`, den doors shut). Moved here from a scratch folder on Nov 28, 2026. Results and history: the v11 README
("Rolling from goal to goal", "Idle time and revisits") and the design.md decision log.

**Run data lives outside Dropbox:** `C:/Users/ferna/explore_runs/` (WSL `/mnt/c/Users/ferna/explore_runs`; override with
`OMNI_EXPLORE_RUNS`). Each run dir has `summary.json` (coverage, pose error, end reason), `log.csv` (truth and map pose,
speed, limits, mission, task at 20 Hz), `lines.json` (every follower line), `follow_state.jsonl`, `map.npy` /
`map_info.json` (the final SLAM map) and, from fx2 on (Nov 28), `maps/NNNN.npz` (every `/map` Explore planned on) and
`console_events.jsonl`. Past runs for comparison: ex5 ex6 ex7 ex9 ex11 ex12 (before the racing-line fold fix), fx1 fx2 (line fixed, the
living room's coffee table still there), pa1 pa2 (no table, hand-offs `passed`), ta1 ta2 tb1 tb2 (+ `explore.TOUR`,
since turned off), rd1-rd10 (the room explorer, `explore.ROOM_COMMIT`; rd7-rd10 its final code). The table of them: the v11 README, "Where the revisits come from".

## Offline (Windows, the sim venv)

`C:\Users\ferna\.venvs\omni-robot-sim\Scripts\python.exe <tool>`; each imports `explore.py` live from the repo.

| Tool | What |
| --- | --- |
| `explore_sim.py [--seed N] [--set NAME=VALUE] [--handoff 1.0] [--plot out.png]` | Replay of Explore's goal picker on the drawn home map plus ex7's furniture: a ray-cast lidar, the robot on the shortest path at constant speed, the mission's re-plan, hand-off, blacklist and second pass. Seconds per run. Doesn't model SLAM's lag, Nav2's failures or the jam check, so it explores in ~140 s with ~5 goal revisits whatever the rule: compare rules here, confirm in the sim. |
| `sweep.py N 'label\|args' ...` | Configs over seeds 0..N-1 in parallel: mean time, path, floor, revisits, goal revisits. |
| `replay_goals.py RUN [--set ...] [--all]` | A run's goals replayed on its recorded maps (needs `maps/`): does `frontier_goal` pick the same goal, and at each room departure, which frontiers were left in that room and why (masked by a reached spot, skipped, unreachable, costlier). |
| `runs_table.py RUN ... [--md]` | One line per run: explore + home time, home or not, path, standing, goal and room revisits, floor / walls / pose p95. |
| `goals.py RUN [-q]` | Each goal: time, room, where from, how far short it ended; then **goal revisits** (goals sent into a room the goals had already left: the sharper metric). |
| `room_visits.py RUN ...` | Explore + home time, path, standing time, room entries and revisits (every stay ≥ 1.5 s, passing through included), room order. |
| `limit_cycles.py RUN ...` | Windows where the robot drove > 6 m inside a 1.3 m box in 15 s (ex12: the follower on a folded line). |
| `line_at.py RUN T [--pts "x y, ..."]` | The racing line rebuilt offline at time T of a run (the map then, ray-cast from the trail over the final map) through `omni_cpp`'s `core_check`: time vs plan, largest step, sharpest turn, folded. |

## Sim runs (WSL, Ubuntu-24.04)

Launch from Windows in the background:

```
MSYS_NO_PATHCONV=1 /c/Windows/System32/wsl.exe -d Ubuntu-24.04 -- bash -c 'cd "/mnt/c/Dropbox/Personal Projects/Robotics/omni-robot/simulation/v11 sil/studies/explore" && RUNS="fx1 fx2" bash two_explores.sh' > /c/Users/ferna/explore_runs/batch_X.log 2>&1
```

- `two_explores.sh` (env `RUNS`): each run on a fresh stack: `run_explore.sh` (builds via `ros/omni.sh build`, launches
  the home world, den doors shut, on ROS_DOMAIN_ID 61, ports 5771/5773/9391/8391/9393, state dir
  `~/.omni_claude_video`), `explore.sh RUN` (`ros/tools/nav_speed.py explore --truth-map home --set nav.fast=true --set
  explore.no_drops=true` plus `follow_log.py`; logs to `~/nsp/RUN`, copied to the runs dir), then `stop3.sh`. One run is
  ~4-6 min of sim time, ~5-15 min wall.
- **Two at a time:** `SLOT=1` runs a second stack beside slot 0 (ROS domain 62, ports +10, no MuJoCo viewer, its own
  state dir); build once with `ros/omni.sh build` and start both with `SKIP_BUILD=1` (two builds at once clash). Each
  runs at ~0.55x real time. `stop3.sh` and `explore.sh` take the same `SLOT`.
- `watch.sh RUN ...` (Git Bash, for a Monitor): every 5 min a line per run, `STALL?` when its mapped area hasn't
  grown, `CRASH` when a node's traceback is in its stack log; exits when every run has ended.
- `progress.sh BATCH_LOG`: one line every 5 min, `STALL?` when nothing changed. Check every long run every 5 minutes
  and confirm from fresh lines that the robot moves and the mapped area grows.
- `end_run.sh` ends the current run of a batch; `kill_batch.sh` stops the batch and its stack; `stop3.sh` stops only
  this kit's stack (INT, then TERM/KILL of its own setsid session: `ros2 launch` can ignore SIGINT). Never `omni.sh stop`
  or a broad pkill: Fernando's stack may be running.

Judge a change by explore + drive-home time and revisits together without losing coverage (floor share, walls within
10 cm), over at least two sim runs; run-to-run variance is large.
