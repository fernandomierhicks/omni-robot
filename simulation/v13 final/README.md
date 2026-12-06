# v13 "final": the arm robot as cad/v17 draws it (Dec 4 2026)

The robot the parts on order make, for scoring the robot's software. `simulation/v12 as built` is the robot Fernando
drives today (the temporary lidar/D435/IMU mount, no arm, 5.99 kg); use it for that robot's stops, grip and vibration.
v13 is a layer on v11's engine (no copy, like v12): `final.py` holds what differs, the ROS sim bridge takes it through
`OMNI_SIM_STUDY` (`robot_export.study_from_env`'s `params`), and the bridge's TF follows the sim's params, so the stack
sees the lidar where the robot has it.

## The robot

| | v13 final (cad/v17) | v11 `ARM_D435` | Where from |
| --- | --- | --- | --- |
| Lidar (A2M8) | axis x 120 mm, scan plane z 163 | x 140 | `cad/v17/tools/fins.py` `LIDAR_X` |
| Bumper | flush with the deck, Ø458 (ring centre r 0.222) | r 0.211 (Ø436 outside) | v17, Dec 1 |
| Springs | 1.1 N/mm at the wheel, preload 0.8 of the wheel's load (13.6 N), damping ratio 0.1 | 3 N/mm, 2 N, 0.6 | design.md 2 (Dec 1 springs, est rate), no damper |
| Tread grip | mu 0.5 | 0.9 | v12's fit of the Dec 2 hardwood recording |
| D435 | riser front, landscape, 30° down, centre (190.8, 0, 193.0) mm | same | `cad/v17/tools/d435_riser.py` `POSE` |
| Mass / CG | 9.63 kg, z 126 mm (est) | same | CAD estimate (v17 not weighed) |
| SO-101, bin, riser height | as v11 | | v17 kept them in place |

Not modelled: the IMU's v17 place on floor 2 (v11's site kept), the HRB pack (catalog has the OVONIC; total mass is the
CAD's either way), the tread compliance v12 fitted (vibration studies belong to v12), the family room's platform keeps
its own friction 0.9.

## Interactive

`Launcher.cmd` → Start runs this robot in the busy house (the arm step's `robot:=final busy:=true`, `ros/omni.sh`):
the dashboard at http://localhost:8080 opens by itself. `robot:=v11` gives the older model.

## Files

- `final.py`: `overrides()`, `params()`, `env()` (`python final.py --env` > `final_env.json` after a change)
- `dynamic.py`: the dynamic house beside a run (people walking, things set down at random spots and taken away, inner
  doors shut and reopened), logged to `dynamic.jsonl`
- `run_final.sh RUN goto|explore|tidy|stack [args]` (WSL): the arm step on `world:=home` / `home_loc` with this robot,
  slot 4 (domain 75; rosbridge 9531, video 8531, control 9533), the dynamic house, then nav_speed.py's Go To tour or
  Explore, `tidy_home.py`, or the stack alone for the Windows-side smokes. Copies to `C:/Users/ferna/v13_runs/RUN`.
  Don't edit it while a run is going (bash reads it as it runs)
- `tidy_home.py`: toy_route.py's tidy loop on the home's toys (start the stack with `STACK_ARGS="clutter:=toys"`)
- `missions_smoke.py` (Windows, omni-mcp venv): Dance, Message, Tower, say through the AI toolkit

## Results (Dec 4–5 campaign; single runs, `C:/Users/ferna/v13_runs/RUN`)

All on `world:=home`, `home_loc`, slam_toolbox localization with `loc_monitor`, the height map with its memory
(`depth_layer:=height`, the default), the dynamic house beside each run (2 people walking; things set down at random
spots every ~45 s, up to 3, then taken away; an inner door shut every ~70 s, up to 2, reopened after 60–150 s), plus
nav_speed's route events (head-on, crossing and standing people, things dropped on the route, a box blocking it).

| Run | What | Result |
| --- | --- | --- |
| g1 | Go To, 10 places | 10/10, 123 s, arrivals ≤ 0.128 m, pose p95 0.128 m. 1 robot-fault contact: head-on at 0.54 m/s, the guard let go while the follower's command swung round the person → **the guard also limits by the measured motion** (`limit_moving`) and scan_prep's `self_radius` 0.23 |
| g2 | Go To, 2 laps (with the guard fix) | 18/20; both misses shut doors (bedroom 2 refused by name; laundry a generic "No path", fixed below). Pose p95 0.137, max 0.32 m. Contacts: curving past a stopped person at 0.87 m/s (→ the racing line's near-line check), head-on 0.3 m/s; a shoe hit at 1.77 m/s (marked too late at 5 Hz → the sim D435 at 10 Hz) |
| e1 | Explore from a new map | Done and back at the start in 399 s, 156 m², floor 73%, walls 96%, pose p95 0.146 m. 3 people contacts at the person's side (one stepped into the robot passing at 1.3 m/s; crossing courses at 1.5 m/s that the guard, looking along the motion, saw as clear; a corner clipped curving past a standing person at 0.7 m/s): no people-aware speed exists (design.md 7) |
| g4 | Go To, 2 laps (every fix) | 16/20, arrivals 0.009–0.154 m, pose p95 0.128 m, 0 contacts with things. Misses: bedroom 2 twice (a stool nav_speed dropped across the hallway, the only way; right to refuse), bathroom 3 shut (refused by name), laundry shut (generic; fixed below). People: 3 contacts, 1 the robot's at 0.26 m/s |
| d1 | The laundry door shut from the start | Seen shut (confidence 1.0) at the door, then Nav2's "No path": the console's door check ran on the live map, where the lidar had drawn the shut leaf, so opening the door in the check opened nothing → `doors.blocking_doors` clears an opened doorway first. From afar it was named |
| t1 | Tidy the home's toys (`clutter:=toys`) | The first Tidy picked 6 of 6 in the family room; a later one stalled 300 s approaching a toy by bedroom 3's pocket doorway (the straight drive held at the jamb by the guard) → **`approach_stall`**: 8 s without headway gives the object up. The truth's bin count moved 1 → 6 → 1 with no pick. t2 (the stall fix): 6 picked again, 2 in the bin's box; the six lay on the robot 0.25 m up, piled over the 12 × 12 × 7 cm bin (v17's size too), shifting in and out of its footprint while driving: **the bin holds ~2–3 toys** (design.md 7) |
| s1 | AI and missions on the stack | `ai_smoke` 13/15: spin, lease, ownership, Go To, unreachable goal, take-over, look pass; `find` purple / red failed: on the home the coloured things lie 2.3 m from the start (its layout is `house`'s), out of the D435's floor range. `fetch` of a far cube passed (brought 1.08 m). Missions 3/4: say, Dance, Message passed; Tower timed out at 900 s circling 20+ look spots at 37–40% of the floor checked → **`cover_stall`**: 6 looks that add under 1% end the search. Goalie: every shot refused by the sim's shooter (it needs 3 m of clear floor ahead; the home's start faces furniture) |
| t2 | Tidy again (`approach_stall`) | The stall fired live (an object given up after 8 s without headway, the run went on); 6 + 1 + 2 picked over three Tidies, the bin count 0 → 2 → 0 (the pile slides out, design.md 7). A look drive held short at a jamb waited the same way → GO's stall too marks the way stuck and looks from where it stands |
| s2–s4 | Tower and Goalie again (no dynamic house) | Tower with no blocks on the floor (`objects:=` places none on `home` until a study puts them down): the search now ends by itself (500 s, 86% of its region checked). Blocks put down ~1 m ahead: **"3 blocks high" in 147 s, but the truth is 2 stacked and the third leaning on them** (the robot's own count is optimistic). Goalie from open floor in the living room (map (-2.55, -5.0), facing east): **0 of 8 saved**; the ball tracker held the living room's brick hearth as the ball the whole time (ghost share 1.0), seen end-on at the top of the D435's frame, where the frame's edge crops it to a ball's size. The tracker now drops a blob whose colour goes on past a ball's size (`ring_share`, catches the hearth side-on, test_ball_track) but not this view: open (design.md 7) |
| — | Stopping runs | s2's first try talked to s1's orphaned console (a stop that INT'd only `ros2 launch`), a false Tower pass: `run_final.sh` now refuses a slot whose ports are taken; stop a run by its session |

Not rerun here: catch, Thrower and the real-camera benches (paused); Patrol and Follow (console_smoke on `house`).
