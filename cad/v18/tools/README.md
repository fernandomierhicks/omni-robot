# cad/v18 tools

Every script here builds the v18 robot (v17 with Fernando's Dec 5 changes: the Dec 1 springs, the battery on the deck, the converters under it; see ../README.md's first section. v17 was v16's mid deck with his Nov 30 first-floor overhaul). v18 carries no coupons and no `service.py` (Dec 5: only what the baseline uses). Run them with `C:/Users/ferna/.venvs/omni-robot-sim/Scripts/python.exe -B`,
from this folder; `../regen_all.sh` runs the whole chain in order. The SolidWorks scripts run with `C:/Users/ferna/cadenv/Scripts/python.exe`.

Rules kept by every module (Nov 14 cleanup):
- **No module changes another module's constants.** Each value lives in the module that uses it (`dims.py` for shared dimensions).
- **One world.** Anything that checks against "the whole robot" takes it from `world.py`.
- **Layout F is `base.py`'s own** (rolling lines tangent to r 154, wheels slid −20).
- **Entry points write only inside cad/v18:** `validation/<name>/`, `step_export/<name>/` and `solidworks/`.

## Entry points (in `regen_all.sh` order)

| Script | Builds / checks | Writes |
| --- | --- | --- |
| `wheel_motor.py all` | the omni wheel (687 rollers) and the AK40-10 with its plug | `validation/wheel_motor`, `step_export/wheel_motor` |
| `pod_mid.py all` | the pod: fork, hangers, beam (+ its pin and droop lug), towers (the overhang's underside the bump stop; Ø8.3 bores, Ø4.3 guides; the spring ceiling from `dims.STACK_SOLID_MARGIN`), the M3 plungers (`plunger.py`) and springs; the plunger's cap and sleeve print STEPs; every pose; hole audit; hand loads; its footprints for the deck; the marked parts once per pod (`parts/<part>_<n>_<pod>.step`) | `validation/pod_mid`, `step_export/pod_mid` |
| `chassis_mid.py all` | the base: the deck (4 pieces, laps, pockets, accessory holes), the bumper, the pedestal, the fins (`fins.py`), the battery on the deck's top with its two stops and straps (v18), the converters' plates under it, the service-stand pads; checks against the pods | `validation/chassis_mid`, `step_export/chassis_mid` |
| `pod_mid.py export` (again, v17) | after `chassis_mid`: the pods' parts once more, each beam with the Ø8 access holes under the fins' screws that `chassis_mid` wrote to `validation/chassis_mid/beam_access.json` (`pod_mid.labelled` cuts them) | `step_export/pod_mid` |
| `d435_riser.py motion / render` | the arm's planned poses and moves (cache), the D435 mount pictures | `validation/d435` |
| `upper.py all` | the second floor and everything on it; its check against the base and the D435's (`d435_riser.check_mount`) | `validation/upper`, `step_export/upper` |
| `cable_clamps.py` | Dec 14: eight screw-down cable clamps for the 10 mm M3 grid (thin / medium / thick / bundle saddles, a diagonal one, a comb, a flat plate, a tie anchor); standalone, seconds | `validation/cable_clamps`, `step_export/cable_clamps` |
| `waveshare_plate.py` | Dec 11: the SO-101 kit's WaveShare mounting plate with its holed part 2 mm thicker (keeps the vendor original) | `reference/parts`, `step_export/waveshare_plate` |
| `battery_tray.py` | Dec 15: the battery's tray on top of floor 2 (`bracket_battery_tray`, one strap, four grid pilots), checked against the whole upper floor built in memory; standalone, a few minutes | `validation/battery_tray`, `step_export/battery_tray` |
| `rpi4_carrier.py all` | Dec 8: the **temporary** Pi 4 carrier (`bracket_rpi4`) where the computer sits, with a Pi 4 envelope (ASSUMED from its mechanical drawing), checked against upper's exported parts. Not part of upper's build (the baseline keeps the M5 Ultra). Run after `upper.py export` | `validation/rpi4`, `step_export/rpi4` |
| `arm_sweep.py [robot_ring]` | the SO-101's meshes through every planned move against the whole robot | `validation/upper/arm_sweep*.json` |
| `harness_route.py`, `harness.py all` | the leads' routes; the leads drawn and checked (Dec 3: its `ties` and `grid` stages are retired: the floor's tie pairs and grid come from `upper.floor_layout`) | `validation/harness`, `step_export/harness` |
| `jst_xh.py` | the real JST XHP-2 / -3 / -4 / -6 plugs, re-stacked from JST's XHP-4 STEP (`reference/parts/JST_XHP-4.stp`); `harness.py` places them in the carrier's headers and on the blocks (Nov 18) | `step_export/jst_xh` |
| `harness_table.py` | Nov 18: the leads as a table (from, to, through which floor and slot, length) | `validation/harness/harness_table.md` |
| `electrical_step.py` | Nov 18: one review STEP of the electrics and the harness in the robot (context, blocks, cradles, the carrier with its Teensy / CAN models, leads, plugs) | `step_export/electrical`, `validation/electrical` |
| `plunger.py` | the M3 spring plunger (baseline Nov 19; a library too: `pod_mid` draws it, `sw_robot_parts` / `robot_step` its parts): `KIND`: since Nov 20 the M4 set (M4 x 45 button head on the pad, DIN 433 seat washer, the bare M4 in the guide; the M3 set: PETG cap, M3 button head, printed sleeve), two washers + nyloc; its lift (`lift_of`), the coil springs; the report and the towers + plungers + coils at droop / nominal / bump | `validation/plunger`, `step_export/plunger` |
| `robot_step.py [pods]` | one STEP of every printed part; a full run also caches the base's and upper's bodies (`cache/robot_step`), `pods` rebuilds only the pods on that cache (~1 min, no read-back) | `step_export/robot_assembly.step` |
| `print_files.py [--bumper] [--new-tracker]` | after the STEP exports (last build123d step of `regen_all.sh`). The first floor's and the four pods' print STEPs sorted by filament colour (one folder per part type, every pod's file in it; the wheel hub and droop lug written once per pod because they come in two hands), the folder README and the Excel print tracker (written only if missing, never overwritten). Needs `openpyxl` in the omni-robot-sim venv | `print_files/First floor/` |
| `sw_robot_parts.py [pod]`, `sw_robot.py <stages>` | the SolidWorks viewing assembly (`pod`: the pod's part STEPs only; `import` re-imports only parts whose STEP changed). Everyday changes: `../quick.sh pod sw` (no checks) | `solidworks/`, `validation/solidworks` |

## Libraries

| Module | What it holds |
| --- | --- |
| `dims.py` | shared dimensions (wheel, motor, springs, M3 holes, pod geometry) |
| `base.py` | layout F: where the four pods sit (`frame`, `place2d`, `place3d`), plan helpers (`proj`, `solid_of`, `prism`) |
| `pod.py` → `pod_lean.py` → `pod_rx.py` → `pod_p4.py` → `pod_mid.py` | the pod, in layers: poses, springs and plungers (`pod.py`); the 6804 retainer, lead-tie geometry, colours and iso renders (`pod_lean.py`); arms, 627 housings, wheel envelope, checks and renders (`pod_rx.py`); P4's fork and beam (`pod_p4.py`); the hangers, towers and deck interface (`pod_mid.py`). Each layer is a library except `pod_mid.py`. v14 history lives in the docstrings |
| `fins.py` | the five fins (their lower edges generated from a height map), the lidar and its pedestal, the second floor's height |
| `chassis_mid.py` | also a library: `built()`, `pods_placed(a)`, `BATTERY`, `STAND`, `colour` |
| `world.py` | the whole robot as solids: `base()`, `pods(a)`, `upper()`, `static_robot(a)` |
| `upper.py`, `devices.py` | the second floor, arm kit, electronics (device envelopes and plugs) |
| `d435_riser.py` | the D435 on the arm riser: its model, fields of view, mount, checks |
| `hardware.py`, `palette.py`, `step_colour.py`, `print_beds.py` | fastener records and solids, filament colours, coloured STEPs, each printed part's bed face |
| `electrical.py` | Nov 18 (Fernando: power down): every electrical block on both floors (sizes, places, cradles screwed into the deck's accessory pilots / new floor pilots), the carrier (pcb/v1 STEP) and every block's ports for the harness |
| `sw_export_step.py` | Nov 18: SolidWorks parts (`electronics/*.SLDPRT`) to STEP in `reference/electronics/` (cadenv interpreter) |
| `labels.py` | Nov 15: assembly marks (wheel numbers 1 FL, 2 FR, 3 RL, 4 RR; engraved text and arrows on flat faces, readable on mirrored pods). `pod_mid.labelled(parts, i)` marks a pod's hangers, beam, towers and fork halves; `chassis_mid.deck_marks` numbers the deck pieces |
| `arm_pose.py` | the SO-101's official parts posed by the robot's own `ros/src/omni_arm` kinematics (the one import from outside cad/) |
| `subasm.py`, `mate_api.py`, `sw_native.py` | SolidWorks COM helpers (from cad/v10) |

Caches, safe to delete: `validation/pod_mid/pod_fp.pkl` (pod footprints), `validation/chassis_mid/hmap.pkl` (the fins' height map),
`validation/d435/*` (arm motion, arm cloud, view world: delete `view_world.npz` after a base change), and `pod_rx`'s wheel envelope in the
system temp folder. The first three are keyed on the sources' times, except `validation/d435`.
