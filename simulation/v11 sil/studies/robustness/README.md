# Robustness kit: people and things in the way (home world)

Started Nov 28, 2026 (Fernando: "a robustness test of the mapping and navgoal modes in the house map: people walking
around, obstacles placed sporadically in the path ... I want a super solid mapping and nav system").

The arm step on the home world (`world:=home`, den doors shut) drives a Go To tour of the home's places on the saved
map `home_loc` (slam_toolbox localization + loc_monitor), or an Explore with a new map, while the sim's live world puts
people and things in its way. The sim's truth scores it. Results: the v11 README ("People and things in the way") and
design.md 5.

**Run data lives outside Dropbox:** `C:/Users/ferna/robust_runs/` (WSL `/mnt/c/Users/ferna/robust_runs`). Each run
folder: nav_speed.py's `log.csv` / `events.json` / `summary.json` (its `robust` block and each leg's), and from Nov 28
`floor/NNNN.npz` (the height map's obstacles every 3 s) and `console.jsonl` (the console's Explore info). Logs:
`stack_RUN.log`, `run_RUN.log`, `batch_NAME.log`.

## What the sim does (sim_people.py, sim_world.World, the bridge's control port)

| Request | What |
| --- | --- |
| `{"people": n}` | n people (up to 3; mocap bodies `person`, `person_2`, `person_3`: legs the lidar and D435 see, no contacts) walk from room to room at 0.9-1.3 m/s with 2-8 s pauses, on a walk grid of the house (static geoms at 0.15 / 0.50 / 0.73 m grown 0.22 m; never the den). A person stops for the robot anywhere in front of them (within 0.75 m of its body; always within 0.25 m) and after 2.5 s steps round it or turns back |
| `{"person_event": {"kind", "plan"}}` | on the robot's route (world points from the robot on): `headon` a person appears 4-6 m ahead and walks down the route toward the robot and on past it; `cross` walks across it 2.2 m ahead; `stand` walks onto it 2 m ahead (from the side, or down the route in a corridor) and stands 8 s |
| `{"drop": {"plan", "ahead", "kind"}}` | an `arm_objects` obstacle (`box_big`, `box_small`, `bag`, `basket`, `stool`; `shoe` is under the lidar's plane) set down across the route `ahead` m on |
| `{"scatter": {"n", "seed", "away"}}` | Dec 4 (`simulation/v13 final/dynamic.py`): n obstacles set down at random free spots in the rooms (not hallways or doorways), >= `away` m from the robot: things left anywhere, not only on the route |
| `{"undrop": k \| "all"}` | picked up again |
| `{"stats": {"reset": true}}` | the truth since the last reset: closest approach of a person's legs to the robot's body (r 0.225), contacts and near misses (< 10 cm) with who was moving (the robot's speed into them, the person's), the robot touching dropped things (episodes, its speed), how far each was pushed |

The first people / drop / stats request builds the walk grid (~5 s wall, the sim loop paused: the MCU link times out
once; nav_speed waits for it).

## Tools

| Tool | What |
| --- | --- |
| `ros/tools/nav_speed.py` | `--people N`, `--events headon,cross,stand,drop,drop_low,block` (cycled; `block`: a big box 2.5 m ahead, taken away after 25 s), `--events-per-leg`, `--event-delay`, `--event-every` (Explore), `--seed`. Events go on Nav2's current `/plan` once the robot drives with >= 3.5 m left; a refused one (no room there) is tried again up to 4 times |
| `run.sh RUN goto\|explore [args]` | one run on the stack `../localization/run_stack.sh` started in SLOT (default 2: ROS domain 73, ports +20); `grid_log.py` beside it |
| `batch.sh FILE` | `RUN \| stack env \| goto\|explore \| args` lines, each on a fresh stack, start watchdog. Don't edit `run.sh` while a batch runs (bash reads it as it goes) |
| `stop.sh` | stops only this kit's run and stack in SLOT |
| `watch.sh NAME...` | the 5-minute progress check of `batch_NAME.log` (Git Bash, for a Monitor) |
| `report.py RUN... [--md] [--legs]` | one row per run: goals arrived / failed, time, pose error, encounters, contacts and whose fault, near misses, pushed things; Explore's end, floor and walls |
| `grid_log.py OUT` | the height map's obstacles and the console's Explore info, for diagnosis |
| `scene_log.py OUT` | the people and the things put in the house every 0.1 s (`{"scene": 1}`) to `scene.jsonl` (run.sh starts it, from Nov 29) |
| `memory.sh RUN [memory.py args]` | Dec 4: the height map's memory (design.md 4.11) on its own stack in SLOT (default 3) with the D435 on the robot's temporary mount (`OMNI_SIM_STUDY {"d435": "asbuilt"}`); env `NAV_PROFILE` (e.g. `pi`), `SKIP_BUILD=1`. `memory.py`: Go To legs between two places (`--a`, `--b`; not "dining table" or "kitchen island": their points are within the robot's radius of the table's legs, no plan reaches them) with six steps: avoid a shoe on the route, remember it once taken away then clear it when seen, react to one put down 2 m ahead, move it, let it fade (`--fade`, s) and pass it again, a person standing on the route (one of `people: 1`). Verdicts in `memory.json` (with each spot's class every 0.5 s), `log.csv`, `classes/` (the class grid and Nav2's global costmap every 2 s); `--probe N` drives N legs with nothing put down. mem8 (Dec 4): 7/7 legs, 0 contacts (design.md 4.11) |
| `render_tour.py RUN_DIR [--speed 3]` | a video of a Go To tour from its logs (Windows, the sim venv): top-down view following the robot, people ringed red, the goal, the path, an inset of the house, a banner per encounter; `renders/home_robust_tour_RUN.mp4`. rb_v1 (Nov 29): 8/10, the first one rendered |

Report every run as a single run; the variance is large.
