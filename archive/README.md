# Archive: superseded versions (not the current design)

Nothing here is the baseline. The current design is [design.md](../design.md); the current simulator is [`simulation/v11 sil`](../simulation/v11%20sil/README.md) and the current CAD is [`cad/v16`](../cad/v16/README.md).

These folders were moved here on Nov 30, 2026 so that only current work sits in `simulation/` and `cad/`. Each folder is frozen: keep it for tracing a decision or reproducing an old result, and don't develop in it. A folder's own README describes it as it was then; its "current" or "baseline" wording is out of date.

The folders sit one level below the repo root, as they did before, so scripts that find the repo root by counting parent folders still work. Paths that named other folders were updated when the folders moved (the v7–v9 CAD's link to the v7 sim, the v11–v12 SolidWorks tools' links to `cad/v10 human editable` and `cad/other`, the database test's v6 catalog). Older text, including [design full history.md](../design%20full%20history.md), still uses the old paths: read `cad/v13` as `archive/cad v13` and `simulation/v6 shallow throw` as `archive/sim v6 shallow throw`.

## Simulations (were `simulation/<name>`)

| Folder | What it was |
| --- | --- |
| `sim v1 hello world` | Kiwi base, catch module, the toss → catch → throw-back loop |
| `sim v2 detailed physics` | AK40-10 and battery models, omni traction, flywheel launcher, component trades |
| `sim v3 compact` | The compact X4 proposal with a tilting catch module |
| `sim v5 unlimited` | v3b with the firmware limits removed, per-pixel camera model, multi-ball hopper (there is no v4) |
| `sim v6 shallow throw` | Shallow throws from 6–7 m, roller feed, padded pocket. The shared actuator database's tests import its `catalog.py` |
| `sim v7 home floor` | Home floors, the larger wheels. `cad/v7`–`v9` read its parameters |
| `sim v8 swerve` | The swerve exploration |
| `sim v9 sensors` | Sensors and localization (the estimator) |
| `sim v10 ros bridge` | The first ROS 2 bridge (`OMNI_SIM_VERSION="v10 ros bridge" ros/omni.sh ...` still finds it) |

## CAD (were `cad/<version>`)

| Folder | What it was |
| --- | --- |
| `cad v15` | Where the mid deck was developed (Nov 14–19): the review rounds, the triangle study, the plunger study with the M4 cap try-out, the bumper strategies. `cad/v16` is its clean baseline copy |
| `cad v14` | The last robot before the mid deck (layout F, Nov 13), with the 687-bearing roller wheel |
| `cad v13` | Nov 5: the D435 on the arm riser; the wiring-harness study, the jigs (`tools/motor_jig.py`, `tools/pod_jig.py`), print-fit coupons, wheel-noise rounds |
| `cad v12` | Nov 4: layout F rounds 13–15 |
| `cad v11` | Nov 2: compact wheel and AK40-10 sprung pod, layout rounds to 12 |
| `cad v8` | Oct 26–27 proposal: DM-2325 drive, double-sided forks, face mast |
| `cad v2` | The original v2 kiwi robot |

Still in `cad/` though older than v16, because current code reads them: `v7` (the v11 sim reads its BOM and head meshes), `v10 human editable` (the native SolidWorks robot that the v11 sim's arm robot is a coarse model of) and `v9` (the source that v10's tools import).

## Documents

`2026-10-16 play-catch-robot-design.md` and `2026-10-17 component-study.md` are the first design documents.
