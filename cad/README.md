# CAD

**The working CAD is [`v17/`](v17/README.md)** (Nov 30: v16 with Fernando's first-floor overhaul; its README lists the parts to reprint). [`v16/`](v16/README.md) (the mid deck, Nov 19) is the source of the printed first floor. Each version folder is self-contained (its own scripts, `reference/`, checks and exports). **Read [solidworks.md](solidworks.md) first** (the main CAD reference and printed-part rules), then [AGENTS.md](AGENTS.md) and v17's README. Adoption status is in [design.md](../design.md) section 4.4.

| Folder | What it is |
| --- | --- |
| [`v17/`](v17/README.md) | **Working CAD (Nov 30):** v16 with Fernando's Nov 30 overhaul: every M3 pilot Ø2.9, deck openings 4 mm to the wheels / 3 to the pods, a 10 mm Ø2.9 screw grid and half the tie pairs, fins with through holes, locating keys and self-supporting tie slots, beam access holes for the fins' screws, a keyed pedestal with a FRONT mark on the grid, the fork's harness tunnel, a keyed lug. SolidWorks not built yet |
| [`v16/`](v16/README.md) | **The printed first floor (Nov 19; baseline until Nov 30):** the mid deck, a clean copy of the baseline design developed in `archive/cad v15`. A dovetailed deck at z 80–100 with the pods hanging under it, the M4 spring plunger, generated lidar fins, the HRB pack under the deck, service-stand pads, the Nov 16 colours (`tools/palette.py`). `./quick.sh` regenerates what a minor change reaches; `./regen_all.sh` is the full rebuild and checks. SolidWorks viewing assembly: `solidworks/V16_robot.SLDASM` |
| [`v10 human editable/`](v10%20human%20editable/ASSEMBLIES.md) | Kept because current code reads it: the native SolidWorks robot (wheel pods, articulated SO-101) that the v11 sim's `ARM` is a coarse model of. Its 43 mm-high fork pivot is superseded (the pivot has been level with the axle since v11) |
| [`v9/`](v9/README.md) | Kept because current code reads it: the Oct 31 wheel prototype's source, which v10's tools import. Not a current design |
| [`v7/`](v7/README.md) | Kept because current code reads it: the v11 sim reads its BOM and head meshes (`out/BOM.md`, `out/head_stl`). The robot as drawn on Oct 25, not a current design |
| [`other/`](other/) | Side concepts and shared reference parts, e.g. the superseded Nov 1 nose D435 (`other/d435_nose/`) |

Superseded versions (v2, v8, v11–v15) are in [`../archive/`](../archive/README.md), as `archive/cad v15` and so on.
