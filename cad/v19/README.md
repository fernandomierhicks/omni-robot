# cad/v19: v18 + a forward Arducam stereo pair (Dec 15 2026)

**v19 is v18 (copied whole) plus two Arducam OV9281 global-shutter USB cameras as a forward stereo pair** (Fernando, Dec 15:
"Add two stereo cameras ... Find where and how to place them on cad, make a new folder for cad too, v19. Ideally top decks
stay the same ... and I only need to print the arm mount"), and an STS3215 tilt for the D435 (studied, then drawn the same day). Why, and what the
pair and the tilt buy: [simulation/v14 stereo](../../simulation/v14%20stereo/README.md). The tilt is drawn (Dec 15, second round): a new
tower and cradle, a crank and pin or a lock; floor 2 unchanged. Everything below the first `# cad/v18`
heading is v18's description and still holds.

## The stereo pair: two new holders, nothing reprinted

**Nothing printed changes**: floor 2, the tower (`riser_arm`), the D435's bracket, the lower deck and the fins are v18's. Each
camera has its own small holder screwed into floor 2's grid beside the tower (`tools/stereo_mount.py`).

- **Pose:** pupils at (206, ±77, 223) mm, 10° down, **baseline 154 mm**. The boards are over the D435 and its plug (the right
  board 3.1 mm over the plug) and under the arm; the lens fronts reach r 224.6 (inside the bumper and the guard's 229).
  A narrower pair sees more of the near floor; the D435 and its plug between the boards set ~150 as the minimum.
- **`bracket_stereo_L` / `_R`** (orange, mirror images, 11.7 cm³ each): a 6.5 mm plate behind the board (a 30 × 30 × 2.5
  pocket for the board's back parts, a 24 × 16 window for the plug and trigger wires, four M2 holes with **M2 nuts in hex
  recesses** behind), an 8 mm post outboard of the board (|y| 97–105) and a 4 mm foot with **two M3 × 12 pan heads into floor
  2's Ø2.9 grid pilots (170, ±90) and (170, ±100)** (8 mm of thread). **Prints on its outer face** (the face at |y| 105 on the
  bed, engraved SL / SR): the plate stands as a wall, no supports; 24 × 60 mm footprint, 47 mm tall.
- **The camera model is an ENVELOPE (VERIFY before printing):** board 38 × 38 × 1.6, holes on a 34 mm square (M2 assumed),
  M12 lens holder 20 × 20 × 10.5, lens Ø14 × 11, the plug behind the board's middle. Check the hole pitch, the hole size and
  where the USB plug sits and points; the window and pocket are sized to tolerate a few mm.
- **Order:** board onto its holder (4 × M2 × 8 from the front, nuts behind), the holder onto floor 2 (2 × M3 × 12), the USB
  plug through the window. The leads (USB and the shared trigger wire) are drawn since the tilt round: see "Leads" under the
  D435 tilt. The holders cover the tie pairs at (175, ±100).
- **Checks** (`validation/stereo/checks.json`): each holder one valid solid; **no clash** with floor 2, the tower (2.0 mm), the D435's bracket (12.5), the D435 (15.5), its plug (3.5) and lead (8.1), the tray carrier (0.5: the right foot is cut back to x 165.5), or the arm at stow (taught), high, predrop and drop (≥ 8.7 mm, to the SO-101's base); screws in their holes; r ≤ 224.6 (lens); bed fit 24 × 60, 47 tall; **neither camera sees the robot** and the D435's depth and RGB fields see neither holder (ray casts).
- **Not checked:** an arm sweep (the side picks pass near the holders; ask first). **When adopted, omni_arm's keep-out needs
  the two holders**, so the planner keeps the arm off them. The CAD's (config's) stow pose drives the wrist roll into the right
  holder (280 mm³); the stow taught on the robot (Dec 14) clears it by 15.6 mm, 5.5 mm above it. These checks were run
  against v18's tower; the tilt's checks (below) repeat them against the new tower, cradle and leads.

STEPs: `step_export/stereo/parts/bracket_stereo_L.step`, `bracket_stereo_R.step` (print), `step_export/stereo/stereo_on_floor2.step`
(holders, cameras, magenta screws, floor 2, the tower, the D435 with its plug and lead, the arm at its taught stow).
`step_export/upper/` holds v18's exports (copied: the checks read them) beside the tilt's `upper_assembly_20.step` / `_30.step`.

## The D435 tilt (STS3215): drawn (Dec 15, `tools/d435_tilt.py`)

The D435 turns between **20° down (driving) and 30° down (picking)** on two **printed stops**, driven by an STS3215 on the arm's
bus, or **locked with no servo** by one printed block. Why the two places: 4.17 in design.md and the study below. **Floor 2, the
lower deck and the fins do not change; the SO-101 stays at z 216 where it was.**

### How it works

- **Pivot Q (171.9, ±y, 198.2)**, behind the camera (camera frame (−19, −5) at 30°), in Ø3.2 bores in the tower's side walls: an
  M3 × 12 pan head each side threads into the cradle's Ø2.9 pilot and turns in the wall (head 0.3 off it). The study's pivot at the
  body's front-top edge would have put the cradle's arms and the tower's lugs over the front fins' floor screws, whose driver holes
  through the plate must stay open (Dec 12). Behind the camera, the USB-C plug is 6.5 mm from the axis: it swings ~1 mm, not 6.
- **Stops:** a 7 × 6 nub on the cradle's +y arm, 36.9 mm behind Q, moves in a **window through the tower's +y wall**; the window's
  top face is the nub's top at 30°, its bottom face the nub's bottom at 20° (each 5° off level). 0.1 mm of print error is 0.16°.
  The camera only ever sits on a stop; the servo never sets an end position.
- **Drive (servo build):** the STS3215 lies **inside the tower** (shaft along y at x 150, z 199.4; case x 116–161, y −6…30,
  z 187–212, its top in a pocket up to 3.2 mm under the SO-101's base, its cover kept clear of the base's rear pilot), held by the bay on five sides and a tab with one M2 on its
  horn face. A 15 mm **crank** on its horn turns −163° → 172° (24.6° for 10°: no toggle, the crank passes level mid-way); its
  **pin** runs in a radial slot in a **lever** on the cradle's back. Drive the servo ~2° past each stop at a low torque limit
  (follow-up: at full stall, ~2.9 N·m, the 4 × 13 mm lever would see ~50 MPa; ~10–20 % is plenty: the camera needs ~0.015 N·m).
- **No servo:** take out the pin (and the servo and crank, or leave them); slide **`lock_d435_tilt`** into the window from outside:
  its tongue fills the gap above the nub (camera at 20°) or below it (30°), trapping the nub on its stop; **one M3 × 10** through its
  flange into the wall's pilot for that angle (two Ø2.9 pilots at x 125, z 201.2 / 195.2). The same part both ways; the tongue is
  0.1 mm thicker at its root than the gap (a wedge as the screw pulls it in: no rattle). Same tower and cradle in both builds.

### Parts

| Part | Print | What |
|---|---|---|
| `riser_arm` (new, replaces v18's) | upside down on its top, no supports | v18's plate, SO-101 seat, base slots and fin-screw driver holes; side walls to the pivot bosses; the stop window; the servo bay, its tab and the plug window; pockets 1 mm over everything that moves; the pin's Ø9.6 hole and the servo M2's Ø5.2 driver hole in the −y wall; the lock's two pilots; **six M3 × 35 floor screws into floor 2's existing pilots** (110.5, ±30) as v18, (110, ±60) and (160, ±70) (v18's (134, ±62) and (166, ±62) stay empty) |
| `bracket_d435_tilt` (new, replaces `bracket_d435_riser`) | on its back plate's front face | 4 mm plate on the camera's back (the camera's two M3 × 8), the pivot blocks with Ø2.9 pilots, the +y arm and its nub, the drive lever and its slot |
| `crank_d435_tilt` | flat, horn face down | on the horn with 4 × M3 × 6 (VERIFY the horn's holes), Ø8.6 over the output's hub; the pin's Ø2.9 pilot (7 mm) |
| `pin_d435_tilt` | on its flange | top-hat: Ø6 barrel in the 6.3 slot, Ø9 flange keeping the lever on; M3 × 12 through it into the crank |
| `lock_d435_tilt` | on its flange's outer face | no-servo build only (above) |

Bought: the STS3215 (the SO-101's servo; 7th ID on the arm's bus), its 3-pin lead to the bus adapter, M3 × 35 (6), × 22 (2), × 25 (2)
for the SO-101, × 12 (3), × 10 (1, lock), × 8 (2), × 6 (4), M2 × 6 (1).

**Print / reprint:** the tower and the cradle (they replace v18's tower and D435 bracket), the crank and the pin (servo build) or the
lock (no servo). **Floor 2 is not reprinted**: every screw goes into a pilot it already has. The stereo holders are unchanged.

### Assembly order

1. Tower upside down on the bench. **Servo** into the bay (lead out through the bay's window), its M2 × 6 through the tab (driver
   through the −y wall's Ø5.2 hole).
2. **Crank** on the horn, servo at its 20° angle (crank pointing back and down, −163°): 4 × M3 × 6.
3. **Camera** onto the cradle (2 × M3 × 8), the USB-C plug in. **Cradle** between the walls, **2 × M3 × 12** pivot screws.
4. Camera at 20° (nub on the window's bottom face): **pin** through the −y wall's Ø9.6 hole into the lever's slot, M3 × 12 into the crank.
5. The SO-101 onto the plate (4 × M3: × 25 rear, × 22 front), the tower onto floor 2 (6 × M3 × 35), the leads tied.
   No servo: skip 1, 2 and 4; set the camera on its stop and fit the lock.

### Leads

- **Servo:** its 3-pin lead leaves the bay's window, runs back at y 39.5 (4.6 from the cradle's arm), out under the rear wall and up
  behind the tower (x 99) to the bus adapter on the WaveShare plate (the adapter's port position: VERIFY).
- **D435:** the USB-C plug and its first 8.75 mm turn with the camera (≥ 1.0 mm to the tower at both stops); the lead then bends back at
  y −78 outside the column at (160, −70) and runs on at v18's y −72.5 behind x 150 (the tray carrier's board stands beyond −80.7).
- **Stereo pair** (drawn this round, `stereo_mount.leads()`): each board's USB plug (10 × 8 × 12) and Ø4 lead, and a 2-pin trigger plug
  with a Ø2.5 two-core lead. Left: down behind the holder at x 170 to floor 2 at y 80, back to the tower's rear, tied at floor 2's
  pair (105, 80). Right: on top of the D435's lead (the tray carrier fills that floor), tied to it (a long tie through (150, −75)).
  **The trigger wire** rides on each USB lead and crosses behind the tower at x 97 on floor 2 (pair (100, 45)): one wire joins both
  boards' trigger inputs. Who drives it (the Teensy, or one board's strobe) is open.

### Checks (`validation/tilt/checks.json`)

`d435_tilt.py check` (73 min). Both builds were checked at 20° and 30°; the servo build also at 22.5°, 25° and 27.5°.

- **Clashes:** none, apart from one numerical touch at every angle: `bolt_d435_camera` #10's head against the cradle, 0.02 mm³, where the head's bearing face sits on the cradle's face. The stereo holders and leads have none against the robot.
- **Moving parts to anything static:** at least 1 mm everywhere.
  - At 1.0–1.15 mm: cradle, crank, pin, D435 and its plug to the tower (the swept pockets leave 1.15 mm).
  - Others: the camera bolts to the tower 1.35; the D435's plug to the right stereo holder 1.48; the cradle to floor 2 1.51; the D435 to the front SO-101 base screw 1.57; the crank to floor 2 1.9; the D435 to a floor fin bolt 2.09; the D435 to floor 2 2.72.
- **Joints:**
  - the pin in the slot 0.15;
  - crank to cradle 0.5;
  - the cradle's thrust faces to the walls 0.5;
  - the nub on the stop window 0.0 at both stops and 1.02–1.11 between them;
  - the lock's wedges overlap the nub and the window by 0.38 and 0.43 mm³ (the designed 0.1 mm preload).
- **Leads:** none under 4 mm from a moving part. The closest are the servo lead to the cradle, 4.6 mm, and the right stereo leads to the D435's plug, 10.4 mm.
- **The arm's named poses at 20° and 30°:** no clashes.
  - At stow and the taught stow, the closest gap is 0.43 / 0.48 mm, between `bolt_so101_base` #9's head and the arm's own rotation/pitch part. That head and the base plate sit where v18 has them; this was not changed here.
  - At high, predrop and drop: 4.2 mm, from the tilt servo to the arm's base.
- **Holes:**
  - no half holes, no pilots across layers, no head clashes, no pilot-rule breaks, no thread over 10 mm;
  - the pivot and lock pilots lie in the layers, which the soft rule allows;
  - threads: floor screws 8.5; SO-101 base rear 8.9, front 5.9 (M3 × 22, kept short to clear the D435 at 20°); camera 4.0 into the D435; pivots 6.6; pin 6.3; lock 7.0.
  - The four horn screws show 1.1–1.3 mm of thread and "no hole" only because the servo model's horn is static and its holes don't line up (VERIFY).
- **Print:** one valid solid each, and all fit the bed:
  - riser 148 × 123, 31.7 high;
  - cradle 92 × 92, 47.9 high;
  - crank 26, pin 9, lock 19.4 square.
  - Largest radius: the riser 212.1 mm, the stereo holders 215.9 mm, inside 229.
- **Sight lines at 20° and 30°, with and without the arm:**
  - the D435's depth and RGB fields see 0 % robot; both Arducams see 0 %;
  - nearest floor seen ahead: 367.5 mm at 20°, 311.5 mm at 30°;
  - one solid could not be meshed for the ray test.
- **Exports:** all 8 assembly STEPs read back (`validation/tilt/export.json`):
  - tilt module, servo build: 87 solids; no-servo build: 77;
  - upper assembly: 964;
  - whole robot: 1769, within ±229 mm.
- **Not run:**
  - the arm swept between its poses (only the named poses were checked);
  - SolidWorks regeneration and interference;
  - the harness-wide lead check;
  - screwdriver access (Fernando checks it by eye);
  - the servo's torque and the lever's strength (estimates only).

### VERIFY

- The STS3215's horn: its four holes (Ø2.5 in the model) and what thread an M3 × 6 finds there; the horn-face hole the M2 uses.
- The servo's connector housing (Molex 5264-type assumed) and the bus adapter's free port.
- The Arducam B0332 boards: hole pitch and size (34 × 34 assumed; the listing says 34 × 34 and 28 × 28 fit), where the USB plug and the
  trigger pins sit and which way they point (no drawing found; the plug, trigger plug and window are envelopes).
- The lock's tongue fit (the two gaps differ by 1.2 mm² over 44.6: print it, try both places).
- The front SO-101 screws now have 5.9 mm of thread (M3 × 22): check they hold the base as tight as v18's × 24.

### Follow-ups (not this round)

- **TF for a moving D435:** `sensor_mounts.json` follows the CAD at one angle; the cradle's angle must come from the servo's position
  (or the lock's setting) into the camera's frame.
- **omni_arm's keep-out** for the new tower, cradle, crank and the stereo holders.
- **The servo's ID on the Feetech bus** (7th), its **torque limit** and the two goal positions just past the stops.
- **The sim's D435 pose** at 20° and 30° (the pivot at Q, not the study's front edge).

### The Dec 15 study (layout superseded by the drawing above)

`tools/d435_tilt_study.py` (`validation/stereo/d435_tilt.json`) turned the D435's real model about its body's front-top edge (207.9,
0, 197.6): the camera fits 0–30° in today's space (≥ 1 mm everywhere, 2 mm to the frozen floor and fins from 20° on; at 35° it meets
the tower), and the sim's verdict is two places, 20° and 30°. Its servo-beside-the-tower and link layout was dropped: a horizontal link
behind a front-top pivot drives a lug that moves vertically (near toggle), and the pivot's lugs would block the fin screws' driver holes.

# cad/v18: the robot's working CAD (Dec 5 2026)

**v18 is v17 with Fernando's Dec 5 changes**: the Dec 1 springs, the battery on top of the deck, the converters under it, the lidar's
cable, side-fin tie slots, driver holes in floor 2, the servo adapter on the arm's plate and a flat D435 bracket. The rest of this README is
v17's description. Where v18 differs, this section wins.

## Printed and frozen: the lower deck (Fernando, Dec 8) and the fins (Dec 9)

**The lower deck's pieces are printed and frozen**: `deck_FL`, `deck_FR`, `deck_RL`, `deck_RR` and the centre key (`deck_key`), as
`print_files/First floor/White/deck` and `deck_key` were written on Dec 7 (chain r11, the Dec 7 round below). **The printed files are
kept in `printed/deck_dec7/`**: never regenerate or overwrite them. A STEP's header carries its write time, so its checksum changes on
every export. Compare the geometry instead: the volume and a boolean difference each way. Do not change the decks:
- **Anything new on floor 1 fits the deck's existing holes**: its grid pilots, tie slots, lead holes, strap slots and engraved outlines.
- **A change in another part must not reach the deck.** `chassis_mid.py` builds the deck from the pods, fins, pedestal, battery,
  rocker and converters (their screws, keys, pockets and outlines). If a change would move one of those, keep the deck's feature where it is.
  If that is impossible, ask Fernando before changing a deck piece.
- After any change that runs `chassis_mid.py`, compare its deck STEPs with `printed/deck_dec7/`. They must be unchanged.

**The five fins are printed too** (Fernando, Dec 9: "the already printed fins"): `support_spine`, `support_side_L/R` and
`support_front_L/R`, as written Dec 7. Copies are in `printed/fins_dec7/`. The same rules apply. Their tops keep the floor keys' 2.2 mm
pockets; floor 2 is located by glue-in keys in those pockets (the Dec 9 section).

Not frozen by this note: the pods, floor 2 and everything above it. The v16 first floor's printed parts are a different robot (the
temporary one).

v18 is a complete, independent folder: scripts in `tools/`, plus `reference/`, `electronics/`, `validation/`, `step_export/` and
`print_files/`. Nothing in it reads another CAD version. As Fernando asked, it does not carry v17's bench coupons (`coupon_*.py`) or
`service.py` (screw access, checked visually since Nov 19).

## Dec 14: screw-down cable clamps for the 10 mm grid

His request: 5–8 clamp types for the hole pattern (thick, thin, flat plates, the grid's diagonal), screwed down because zip ties on floor 2
can't be reached round.

`tools/cable_clamps.py` writes eight one-solid STEPs to `step_export/cable_clamps/` (plus `cable_clamps_all.step`). Each is drawn in its
print orientation (floor face on the bed, no supports). Every pair of holes is 20, 30 or 40 mm apart, or 28.3 on the diagonal, so a clamp
lands on grid pilots either way round. The holes are Ø3.4, with flat seats for the M3 pan heads.

| Type | For | Holes | Screws (floor 2) |
| --- | --- | --- | --- |
| A saddle, thin | Ø3.5–4.5: one signal lead, I2C / CAN, USB 2 | 20 | 2 × M3 × 12 |
| B saddle, medium | Ø6–7: 18 AWG pair, USB 3 / USB-C | 20 | 2 × M3 × 12 |
| C saddle, thick | Ø9–10.5: 12 AWG pair, HDMI | 30 | 2 × M3 × 12 |
| D saddle, bundle | Ø14–16: several leads, the drives' bundle | 40 | 2 × M3 × 12 |
| E saddle, diagonal | Ø6–7, the cable at 45° | 28.3 (diagonal) | 2 × M3 × 12 |
| F comb | three Ø3.5–4.5 leads side by side, 7 mm apart | 40 | 2 × M3 × 12 |
| G flat plate | ribbon, flat USB, wires laid flat: ≤ 20 wide × 2.5 | 30 | 2 × M3 × 12 |
| H tie anchor | a zip tie through the block and round the cable on top | 20 | 2 × M3 × 14 |

- **How they grip:** each channel is 0.6 lower than its cable, so the flanges stand off until the screws pull them down. Thread in floor 2 is
  8–9 mm. On the 20 mm deck use 8 mm longer screws (M3 × 20 for A–G).
- **Other sizes:** `TYPES` in the script builds any other cable Ø or spacing.
- **Renders:** `validation/cable_clamps/` (the set on the grid with cables and screws, and the parts as printed), `clamps.json`.
- Nominal; none printed or tested. Not placed in the robot's assemblies.

## Dec 12: driver access through the arm tower to the front fins' screws

His request: "tweak the arm mount so I can access the fasteners that attach the top deck to the front fins. I want to be able to take out
the top deck with everything attached to it."

- **`riser_arm`** (`arm_tower.FIN_ACCESS_D`, `fin_access_pts`): the tower's plate overhung the front fins' four floor-2 screws (x 194 / 202,
  y ±49 / ±55). It now has a Ø7.5 hole through it over each, so the driver reaches the M3 pan head (Ø6.5) and the screw comes out through
  the hole. Nothing else is over them: the SO-101's base, the camera, its bracket, plug and lead all clear a Ø9 column.
- **Move the arm first:** at stow its links cover the holes; at `high` (also `predrop` and `drop`) all four are clear.
- **Access check over all 17 floor-2 → fin screws** (a Ø7.5 column up from each head, the arm at `high`): 12 are clear. Five are still
  covered:
  - the spine fin's screws at x −1.5, −70 and −138.5 (y 0), under the bin deck, the computer, the bin and the computer's plugs;
  - x −206.9 (y 0), just under the face housing's crown (10 mm³);
  - (−4, 116.9), under the USB hub.
- **Reprint:** `riser_arm`. **Not rerun:** SolidWorks. Logs `logs/dec12a_*`.

## Dec 11: the XT30 block removed; SolidWorks regenerated

His request: "regenerate the solidworks assembly. Remove the XT30 Block"; the 6S bus will be joined "with WAGO connectors or other ways of
connecting, no need to CAD it".

- **Gone:** `electrical.BLOCKS['xt30_block']`, its cradle `bracket_xt30_block` and its two deck screws, and its ports (`blk_*`). The deck's
  two pilots under the cradle stay (deck printed, frozen): spare holes now.
- **Harness:** the leads that ended at the block (CS_BLK, M_FR/FL/RR/RL, BLK_12, BLK_19, SIG_DOWN) are still listed in the table, but they
  are not routed or drawn (`harness.WAGO_BUS`). The pods' own motor leads, from their CAD, stay.
- **Rerun:** upper export and render; harness_route, harness, harness_table; electrical_step, robot_step, print_files; `sw_robot_parts` and
  all 14 `sw_robot.py` stages. Logs `logs/dec11e_*`.

## Dec 11: the WaveShare mounting plate 2 mm thicker

His request: the plate's holed part 2 mm thicker. `tools/waveshare_plate.py` slices the vendor plate's 4 mm holed slab, copies it 2 mm out from the board's face and fuses it on (51×42 slab now 6 mm, z −2..4; the raised middle unchanged; the four Ø5 slots run through). It keeps the vendor original as `reference/parts/SO-101_WaveShare_Mounting_Plate_SO101_original.step` and overwrites the reference part; the print STEP is `step_export/waveshare_plate/waveshare_mounting_plate_thick.step`. The adapter board sits 2 mm further back (`electrical.SERVO_ADAPTER plate_face_x` 109 → 107). **Not updated:** the sim's mesh `waveshare_mounting_plate_so101_v2`. Logs `logs/dec11d_*` (with the switch below).

## Dec 11: the power switch nearer the edge, with a power LED

| His request | What v18 does | Where |
| --- | --- | --- |
| "Move the switch closer to the edge for easier access" | The panel's outer face **from x -214 to -221** (7 mm): its outer corners at r 226.4, 1.1 mm of flat deck outside them (deck edge r 229, its top edge rounded R1.5). The rocker, its receptacles and leads move with it. **The frozen deck is untouched:** the base keeps the plan engraved in it and the same three deck pilots; a 7 mm strip of base runs out under the moved panel (it covers grid holes only) | `electrical.ROCKER` (`px`, `px_base`), `rocker_base_plan` |
| "Add a 4.9 hole for an LED to show power is on" | A **Ø4.9 hole through the panel** for a 5 mm LED pressed in from outside (its Ø5.8 flange on the face), **low beside the rocker, 11 mm toward +y and 16 mm under its centre (z 111)**: there is no room above or beside the Ø27 recess (5.5 mm of panel). 3.5 mm of panel to the recess, 2.5 to the base, 1.5 to the +y gusset; a Ø6.5 x 8 pocket behind the panel takes its body and leads. The LED (and its leads) is drawn; its feed (after the rocker, with a resistor) is not in the harness table yet | `electrical.LED`, `led_parts`; `upper.INTENDED_FITS` (the press fit) |

**Reprint:** `housing_switch`. **Not rerun:** harness routes (the switch's leads start 7 mm further out), SolidWorks. Logs `logs/dec11d_*`.

## Dec 11: the converters re-drawn (Fernando measured the 12 V)

| His note | What v18 does | Where |
| --- | --- | --- |
| "The 12 V converter: 75 x 75, two 5.4 mm holes spaced 65 mm apart in the middle of the part" (his photo: fins running to the lead face, the holes on the flange's two sides along the fins) | **12 V: 75 x 75 x 32, two Ø5.4 holes at (±32.5, 0)** in its 3 mm flange, the fins (10) along y to the grommet face, the core 58 wide so the flange is bare round the holes, three bosses down the middle (fin count and bosses ASSUMED from the photo). An M3 pan head (6.5) barely covers a Ø5.4 hole, so **an M3 washer (7 x 0.5) under each head** (drawn, magenta); the M3 x 10 still threads 6.5 into the 7.5 plate | `electrical.BLOCKS['conv_12v']`, `CONV_DETAIL`, `conv_body_local` (`fins_along`), `conv_parts` (washers) |
| "The 19 V matches closer to the current 12 V model" | **The two models swapped**: the 19 V is now the old 12 V drawing (74 x 74 x 32, four corner holes Ø4.5 at ±32, fins along the lead face). Its hole places are still ASSUMED: VERIFY on the part | `BLOCKS['conv_19v']` |
| Update the mount | Both holder plates get pilots at the new holes. **The frozen deck does not change:** the 12 V's plate stays the 76 mm square engraved under the printed deck (0.5 past its body, was 1.0), and its leads' ends stay where the deck was built round them (drawn 17.5 mm, was 18); the plates' screws still go up into the deck's existing grid pilots. `chassis_mid` was not run | `holder_size` (`plate_edge`), `conv_lead_end` (`lead_l`) |

**Reprint:** both converter plates (`bracket_conv_12v`, `bracket_conv_19v`): their pilots moved. **Not rerun:** harness routes, SolidWorks. Logs `logs/dec11c_*`.

## What changed in v18 (Fernando's list, Dec 5)

| His request | What v18 does | Where |
| --- | --- | --- |
| Use the 9 × 30 spring suspension from v16 | v16's Dec 1 set: **M3 plunger with a printed slider** (Ø6.0 tube, Ø8.6 × 1.2 flange, optional shim) in a Ø6.3 guide; **9 × 1.0 × 30 mm springs** (304, 7 ID, solid 10.5) in Ø9.5 bores; tower top z 61.65 (pod frame); the spring pair shifted 1.0 mm. Wheel rate 0.83 N/mm, compression 5.4 / 6.1 / 12.5 mm per spring at droop / nominal / bump. No interference in any pose | `dims.py` (spring block), `plunger.py`, `pod.py` (`Z_TT`, `GUIDE_LEN`), `pod_mid.py` |
| Move the battery to the top of the lower deck (no more flipping the robot) | **The pack lies on the deck's top, along x, at (0, 183)**: the side lens between FL and RL, x −68..68, y 160..206, z 100..143. **Two L stops** at its outer corners, each on a 3 mm tab screwed (M3 × 10) into the deck's grid pilots at (±80, 210). The pack's inner corners have no grid pilot near them (pods' seats, fin feet). **Two 20 mm straps** at x ±12, through new slots beside the pack, under the deck where the pods leave a gap (4.3 mm from FL and RL static). The pigtail leaves the pack's −x end, and the XT90 pair lies on the deck at x −46..0, y ≈ 145. To take it out: open the straps, unplug the XT90, slide it out sideways (+y) under floor 2. Only the left side carries a pack; both side fins arch over the same zone, so the robot stays symmetric | `chassis_mid.BATTERY_TOP`, `battery_top_parts`, `top_strap_slots`; `harness.battery_items` |
| Leave the original strap pockets; add more for the new position | v17's strap slots, clip pilots and lead hole under the deck stay drilled (unused). The new straps' slots are added | `chassis_mid.BATTERY` (kept for its holes) |
| Move the 19 V and 12 V converters to the deck's underside, where the battery was | **Both converters hang under the deck** on flat holder plates at (±57, 0), turned −90°, leads toward −x. They are built as on the deck top, then mirrored about z 90, with their screws going up into the deck's grid pilots (M3 × 20, counterbored 4.5). Plan gap to the pods' swept parts: 5.2 mm. The 12 V leads come up through v17's lead hole (−128, −17), the 19 V leads through a new Ø12 hole at (0, 22). In v17 they sat on the deck top in the two side lenses, (17, 181) and (15, −182): the pack now takes the left one, and the right lens is free | `electrical.BLOCKS` (floor 0), `under`, `flip_*`; `chassis_mid.LEAD_HOLE_19`, `under_zone` |
| Fix the D435 bracket's relief (too shallow to print) | It was a 0.3 / 0.6 mm imprint of the camera in `bracket_d435_riser`'s back plate. The back plate is now flat | `d435_riser.py` |
| Remove the servo adapter part: mount the board directly to the WaveShare mounting plate | `bracket_servo_adapter` and its floor-2 holder are gone. The board (42 × 33 × 13) is drawn on the rear face of the arm kit's WaveShare plate (x 96..109, centred y −0.2, z 271.9). Its USB-C is at its −y end, its DC5521 at its +y end (VERIFY on the board) | `electrical.SERVO_ADAPTER`, `servo_adapter_body`, `SA_PORTS` |
| Model the cable straight out behind the RPLIDAR, so the fin doesn't hit it | The lidar is turned 180° so its cable notch faces −x (the spine). **The cable is drawn**: Ø4, 2.3 mm over the base, 2 mm straight, an R8 bend to −y, then 30 mm on. The spine fin's nose has a prismatic notch round it (1.5 mm clear; a prism so SolidWorks imports it); the cable lies on the pedestal's top. **VERIFY:** the cable's real Ø and bend, and the lidar's TF yaw (the scan's 0° turns with the body) | `fins.lidar_model`, `LIDAR_CABLE`, `lidar_cable`, `spine_cable_relief` |
| Side fins: zip-tie slots on the back surface, away from the lidar, for the harness running up and down | A column of slots at each side fin's tail (u 227.5, inboard of the floor screw, a bar of up to 12 mm round the tail). Over the battery's arch the tail spans only z 148..174, so it takes **two slots** (z 154 and 164.5). The tie goes through a slot and round the tail's edge | `fins.TIE_SIDE`, `build_fin` |
| Shorten or cut out both side fins to keep the robot symmetric (his follow-up) | Both side fins arch over the pack's zone (z up to 146 + 2 clearance). The same zone is entered for +y and −y, so the two fins are identical. Each side fin keeps **one foot and one screw** (v17: two); its keys and the floor's screws hold it too | `chassis_mid.height_map` (zone for both sides) |
| Floor 2: holes where possible to reach the wheels' top-facing fastener (the tower's upward screw) with a hex driver | **Ø8 holes** through floor 2 over the tower fix screws, wherever the plate is plain (2.6 mm wall) and no device or holder sits within 2 mm above. Ties and grid pilots keep off them. Holes cut: see "Checks run" | `upper.DRIVER_HOLE`, `floor_layout` (`driver_holes`, `driver_skipped`) |

**Reprint (his decision):**
- The **four decks**: new top strap slots, the 19 V lead hole, the converters' and pack's marks, the grid round them.
- The **two side fins**: the arch, the tail slots, one foot.
- The **spine fin**: the cable relief.
- **Towers**, **plungers** (slider and shim) and **springs**: the Dec 1 set.
- `bracket_d435_riser`: flat back.
- **Floor 2's four quarters**: driver holes, no servo-adapter holder.
- New `bracket_battery_stop` ×2; the converters' plates, now hung under the deck (screws from below).
- `bracket_servo_adapter` and `bracket_battery_clip` are no longer used.

Exact files: `print_files/First floor` and `step_export/`.

## Dec 6 round 2 (Fernando's review of the first v18 STEPs)

| His note | What v18 does now | Where |
| --- | --- | --- |
| A large hole next to a dovetail; check every dovetail | The hole was v18's Ø12 19 V lead hole at (0, 22): on the 90° seam (x 6) and into its r 45 tab. It is now at (−8, 22), wholly in RL, 8 mm off the seam. The deck's lap placer keeps every tab ≥ 3 mm off the lead holes (that lap moved to r 55). **New checks on both floors** measure every lap's tab, cover and socket walls against the plain shapes. Results: all 14 deck laps whole (0.2 mm² = the R0.5 corners). On floor 2, two rear-seam laps (x −30, −170) had lost 23–26 mm² to the Ø7 holes over the spine's harness channels. Floor 2's laps now keep off those holes: the rear seam has 3 whole laps (was 4, two cut), plus the spine's floor screws along it | `chassis_mid.LEAD_HOLE_19`, `make_laps`, `deck_dovetail_check`; `upper.seam_layout`, `floor_dovetail_check` |
| Move the battery out so the side fins complete instead of hanging as cantilevers (or angle that fin) | The pack is 8 mm further out: y 168..214, its outer corners at r 224.5, inside the deck's r 229. Both side fins end 8 mm sooner (u 230; last floor screw u 238 → 225). Each fin's tail is now a **second foot on the deck** inboard of the pack (u 204–229): 3 screws per fin, was 1. The pigtail leaves the pack's **+x end**; the XT90 pair lies along its inner side from x 0 (both had been under the fin's tail). The straps are at x −14 / +22, off the seam. The stops' pilots are at (±80, 200) | `chassis_mid.BATTERY_TOP`, `battery_top_boxes`, `xt90_place`; `fins.SIDE`; `harness.battery_items` |
| Front supports wider at the bottom, maybe moved inward | Both front fins are moved 4 mm square to themselves, toward the centreline. Their inner end had risen to z 108 over FL's wheel (a 12 mm foot of 25). Now **the whole fin stands on the deck** (u 85–108) with 2 foot screws (was 0). They are 5.9 mm from the D435 and outside its fields. The lidar shadow cone is drawn from the lidar's axis | `fins.FRONT['shift']`, `fin_axis`, `wedge` |
| Arm riser: missing threads, blocked holes; arm to riser, then riser to robot; a bench assembly to clamp on a table; more fasteners, all threaded | **Every module screw threads into the module**:<br>• 6 × M3 × 16 adapter → riser columns (8.8 mm thread; was 2 into columns + 2 M3 × 40 through the riser into the floor). The new pair at (133, ±42) is where the adapter is solid underneath.<br>• SO-101 → adapter M4 as before.<br>**Riser → floor: 6 screws, all reachable with the adapter and arm on**:<br>• a new rear tab, screws at (90, ±14);<br>• the ear screws, now at (170, ±63) (were (170 / 180, 60), under the adapter's edge);<br>• the front fins' screws through the ears.<br>The 4 screws inside the box are gone (the adapter covered them). The front four have a clear straight driver path with the arm raised (`high`); at stow it folds over them. The rear tab and the ears are flat lips to clamp the module to a table | `upper.ADAPTER_SCREWS`, `RISER_TAB`, `RISER_EAR`, `arm_module_check` |
| The RealSense carrier has no angle lock; the assembly order is awkward | The cradle stands on the riser's foot plate (z 190.5), and that **flat seat sets the 30°**. A **key under each ear** slides in a groove in the foot, open at the front; the groove's end stops it. Four M3 × 12 flat heads come up from under the foot (countersunk, flush) into Ø2.9 pilots in the ears. The side screws thread into the ears too (no nuts). The foot is cut only where the camera dips (x ≥ 172). Order: camera on cradle → slide in → 4 seat + 2 side screws → plug through the wall | `d435_riser.CRADLE_R`, `build_mount`, `riser_pocket` |
| The USB connector or camera hits a screw head | The plug sat on the ear screw's head at (180, −60): that screw is gone. New check: camera and plug against every screw. Nearest is 3.3 mm | `d435_riser.check_mount` (`fastener_gaps_mm`) |

**Reprint, round 2:**
- the four decks;
- the two side fins and the two front fins;
- the riser (`riser_arm`) and the adapter (`riser_adapter`);
- `bracket_d435_riser`;
- floor 2's four quarters (their laps and the riser's holes);
- the two battery stops.

**Open:**
- The front fins' screw hole through the riser's ears now runs 0.7 mm off the ears' rim (the hole audit lists it as partial). The fix is to move the fin's floor screw from u 105 to u 103 (one deck and upper rerun).
- The seat screw at x 163 meets the key's groove (partial 0.3, by design).
- v17's old pack lead hole (−128, −17), unused, has only a 1 mm wall to the 180° seam.
- Harness: as before (bend radii, the RR inline connector against the right side fin, BAT_SW 0.5 mm from the rocker's plug).
- SolidWorks: not rebuilt, waiting for Fernando's look at the STEPs.

## Dec 6 round 3: a new arm tower, one set of fin holes, floor 2 joined like the deck, and a feature audit

Fernando's review: "design a brand new arm riser from scratch"; "every fastener needs to make sense ... use the same holes on fins to
mount on each deck"; "why dovetails with no holes on upper deck ... 2 semi circular holes ... look at the lower deck"; "middle fin looks
cut out from the front, is it due to the lidar cable?"; "confirm we are not just carrying over previous designs". Decks and fins are not
printed yet, so hole positions were free to move.

### The arm tower (`tools/arm_tower.py`), replacing riser + adapter + cradle

His answers: the arm keeps its plan place over the camera; two parts; the bottom flat (the camera overhangs a table's edge); the structure's
screws thread into floor 2.

- **`riser_arm`, the tower**: one print, upside down on its top. It is a plate the SO-101's base stands on (z 216, was 222.1: 6.1 mm
  lower). Under the plate are two side walls (to x 174, so the D435's plug passes in front of them), a rear wall, and four outboard
  columns. Everything comes down to one flat bottom on floor 2 (z 186.5). The camera's bracket sits in a nest under the plate; the pocket
  round the camera is 1 mm off its body.
- **`bracket_d435_riser`, the camera bracket**: one print, on its top. Its front face is the camera's back, and the camera's two M3 pull
  the camera flat onto it. Its flat top bears on the nest's roof and its back face on the nest's back wall: together they fix the 30° and
  the position (the angle lock). Its sides run between the nest's sides.
- **Three layers of screws, one job each**:
  1. Arm → tower: 4 M3 pan heads (his call: M3, not the kit's M4), × 25 at the rear pair and × 24 at the front pair (its tip stays in
     the plate over the camera's pocket), into Ø2.9 pilots from the slot floor: 8.9 and 7.9 mm of thread, ≥ 4.6 mm of wall. The Ø6.5
     head bears on the base boss's countersink cone; an M3 flat head would drop into the Ø6.07 bore under it. The slot is filled round
     each hole (the rear pair sit in gaps in their ribs, the front pair on a ridge between two slots: no thin plate round a pilot).
     v10's adapter plate is gone.
- **The base is located by its own underside** (his request: alignment features). The plate's top is 2.2 mm above the base's seat (z
  218.2). Every rib and boss under the base (they stand 2.45 mm) drops into its own slot, +0.2 mm a side, down to the seat at z 216. That
  fixes x, y and yaw; the screws only clamp. The slots' plan comes from the official base model (`reference/so101_base_underside.json`).
  On the upside-down print they are narrow recesses in the bed face (3.4 mm bridges), so the flat top still prints on the bed. The
  base's deck clears the plate by 0.25 mm. Overlap with the base model: 0.02 mm³ (tessellation).
  2. Camera → bracket → tower: 2 × M3 × 8 into the camera (driven along tunnels from the bracket's back, on the bench), then 4 × M3 × 14
     flat heads down through the plate's top (flush, under the arm's base) into the bracket.
  3. Tower → floor 2: 6 × M3 × 35, counterbored in the tower's top, the tower's whole height down into floor 2 (8.5 mm of thread). Four
     are in columns outside the base (y ±62), two are behind it (x 110.5).
- **Order**: camera on bracket → bracket into the tower (upside down on the bench) → arm on the tower → module onto the robot (6 screws).
  The front fins have their own floor screws again; the tower's plate overhangs them.
- **Checks**:
  - no overlaps among the tower, bracket, camera and plug;
  - camera and plug 1.0 mm from the tower, ≥ 7.3 mm from the arm in every planned move;
  - no thread under 6 mm;
  - every module screw ≥ 2.8 mm of wall to its part's edge (new `edge_walls`);
  - driver paths: the four rear floor screws are clear with the arm at stow; the front pair at x 166 needs the arm moved off stow (by hand,
    unpowered).
- **Moved to make room** (his OK): the Teensy carrier to (45, −80), was (30, −66); its tray's tabs keep off the other holders' floor
  pilots (at first it took the lidar adapter's at (30, −130)). The D435's lead now runs back outside the columns at
  y −72.5.
- **Arm height**: CAD poses the arm 6.1 mm lower (`arm_pose.MOUNT_DZ`). **ros `omni_arm`'s mount and the sim's arm are not changed yet:
  VERIFY and change together once the tower is accepted.**

### Fins: one set of through holes for both decks

- Every fin pilot runs the fin's whole height. Each foot screw's pilot now also takes floor 2's screw from above: the deck's M3 × 25 goes
  up into the bottom, the floor's M3 × 18 down into the top, on one axis.
- Floor-only screws are added only where the fin's top would otherwise go 70 mm without one, or its ends 10 mm without one. They are
  off floor 2's seams.
- Result:

  | Fin | Holes (u) | Shared by deck and floor 2 | Floor-only |
  | --- | --- | --- | --- |
  | Spine | 57.6, 121.5, 190, 258.5, 327 | all 5 | none |
  | Side fins | 88, 128.7, 169.4, 214.6 | 169.4, 214.6 | 88, 128.7 (the raised nose over the pod) |
  | Front fins | 89.1, 97.9 | both | none |

  Before: the spine had 5 deck + 5 floor holes, a side fin 3 + 5, a front fin 2 + 1, all different. (`fins.floor_stations`; the stations are written to
  `validation/chassis_mid/fin_top.json`, which `upper.py` reads.)
- A shared hole sits where the fin is also solid 12 mm under its top, so the floor's screw gets full thread. The spine's nose hole moved
  from u 53 to 57.6 for this: at 53 the floor screw had 4.9 mm of thread, because the web is cut away for the lidar (below) up to u 54.3;
  at 56.6 its wall to that cutout was under 1.3 mm. It sits 3.9 mm from its foot's end (the others ≥ 4.5). That put it inside the end of
  the foot's locating key (u 59.5): its pilot broke out of the key's end over the key's 2 mm. A key now stops 3.2 mm short of a screw near
  its end (`fins.FOOT_KEY['ring']`): the nose key is u 46.6–54.3, and the deck's pocket follows.
- Feet screws are ≥ 8 mm apart, so the deck's Ø7.2 counterbores no longer merge. Before, the side fins' tail foot had two screws 4.3 mm
  apart: one merged hole in the deck for two in the fin.
- The side fins' tail column (u 225.5) is kept free of pilots: **six tie slots, z 103 to 155.5**, the tie going round the tail's end.

### Floor 2 joined like the deck

- **The seams now cross at (6, −10), as the deck's.** On x = 0 / y = 0 the rear seam ran down the spine's flange: its floor screws were
  split into two half holes (the "2 semi-circular holes"), and the keep-outs left 7 of 15 dovetails without screws, 2 not placed at all.
- On the deck's lines every fin screw is already ≥ 7 mm off a seam, and the fins' floor screws share the deck's holes.
- **Every dovetail is screwed** (2 × M3 × 10 each, as the deck's 2 × M3 × 16). Where a device stands over a lap, its heads are flat,
  countersunk flush. 14 laps (4 + 4 + 2 + 4); the front seam beyond x 102 is tied by the arm tower's floor screws.
- The rear seam's tabs belong to RL and reach into RR (−y). From RR they reached +y over the spine's floor screws and its Ø7 channel holes,
  and none fitted.
- The quadrants are no longer equal (his OK).

### The spine's front cutout

It is not for the lidar's cable (the cable lies lower, on the pedestal). It is the lidar's blind angle. In the scan band (z 140–172) the
web stops at u 54.4, not at the nose (u 44): the web's shadow is its width over its distance, 5.3° now, about 6.5° if the web ran to the
nose. The flange above and the foot below are whole. **Kept: say if 1.2° of blind angle is worth a plainer nose.**

### Feature audit (decks, fins, floor 2, tower; the pods are mature and not audited)

| Part | Feature | Why it is there | Verdict |
| --- | --- | --- | --- |
| Deck | 4 pieces, dovetail half-laps (14 × 2 M3 × 16), centre key over the seams' crossing (2 M3) | Bed size: the Ø458 deck prints in four. The laps carry bending across each seam; the key ties the crossing, where no lap fits | Keep |
| Deck | Seams crossing at (6, −10) | Off the spine (y 0) and every fin screw | Keep; floor 2 now uses the same lines |
| Deck | Pods' hanger, beam and tower screws; alignment pockets | The pods (mature) | Keep |
| Deck | Fin feet: counterbored M3 × 25 from below + key pockets | Fins located (keys) and held from below | Keep; now the same pilots as floor 2's |
| Deck | Lidar pedestal: 4 screws + key pocket | The lidar | **Changed Dec 7**: key and pocket gone, outline engraved (below) |
| Deck | New pack: stops' pilots, 2 strap slots | v18's pack on top | Keep |
| Deck | v17's 2 strap slots, 4 clip pilots, the old pack's solid zone under the deck | **Carried over**: his Dec 5 "leave the original strap pockets" | Kept as he asked. **Decide: drop them now?** |
| Deck | Lead hole, was (−128, −17) | Was v17's pack lead; **now the 12 V converter's leads come up through it** | **Moved** to (−128, −24): it had 1 mm of wall to the 180° seam, now 7 |
| Deck | Lead hole (−8, 22) | The 19 V converter's leads | Keep |
| Deck | 10 mm grid of Ø2.9 pilots, tie pairs on a 40 mm lattice | His mounting-grid rule (Dec 3) | Keep |
| Deck | Holder outlines and piece numbers engraved | His Dec 3 request | Keep |
| Deck | 4 stand sockets (Ø8.4) | The service stand (pods out on the bench) | Keep |
| Deck | Access windows (rounded slots) | His Nov 15 request: a few larger openings for access, ties and leads instead of mass-saving pockets | Keep |
| Deck | Bumper tabs' pilots | The bumper quarters | Keep |
| Fins | Generated lower edge, arches | Clear the pods in every pose; arches where there is no deck to stand on | Keep |
| Fins | Wedge web in the scan band | The lidar's shadow (one thin edge toward the lidar) | Keep |
| Fins | Spine nose cutout | Blind angle, 1.2° (above) | Keep, his call |
| Fins | Spine cable relief | The lidar's cable (his Dec 5 request) | Keep |
| Fins | Harness channels up from the arch crowns (spine) | Leads between the decks inside the fin's shadow | Keep |
| Fins | Tie slots along the edge; the side fins' tail column | His requests (Nov 30, Dec 5, Dec 6) | Keep |
| Fins | Foot keys (deck), flange keys (floor 2) | His "lego" alignment request (Dec 3) | Keep |
| Fins | Screws | Now one set of through pilots for both decks | **Changed** |
| Floor 2 | 10 mm plate, grid pilots, ties everywhere | His Dec 3 rules | Keep |
| Floor 2 | Seams, dovetail laps | Bed size | **Changed**: seams at (6, −10), every lap screwed |
| Floor 2 | Ø8 driver holes over the towers' upward screws | His Dec 5 request (pod service without lifting the floor) | Keep |
| Floor 2 | D435 notch | The camera's lower edge and fields | Keep |
| Floor 2 | Harness slots by the side fins | Leads climbing in the fins' shadow (Nov 11) | Keep |
| Arm | Riser, v10 adapter, D435 cradle with keys, grooves and ears | Patched over rounds 13–Dec 6 | **Replaced** by the tower and bracket |

### Checks run, round 3 (Dec 7)

Full chain r9 with SolidWorks (Dec 7 00:21–02:43, every stage exit 0; logs `logs/*.log`), then r10 (the spine's nose key only: chassis,
robot STEP, print files, SolidWorks import, frame groups, robot, paths, base interference, views; logs `logs/r10_*`).

- **Upper** (`validation/upper/checks.json`): no overlaps, none with the base; no bed-fit failure; no screw short of 6 mm. Hole audit:
  no partial holes, no heads in parts, no pilot off the rule, no thread over 10 mm. The mic array's own four screws thread into the
  array (no_hole, vendor). 14 floor-2 laps placed and whole.
- **Tower** (`arm_module`): arm screws 8.9 / 7.9 mm of thread, camera seat screws 9.0; walls ≥ 3.8 mm (floor screws), 4.6 (front arm
  pair), 4.3 (seat screws in the bracket). Driver paths: the four rear floor screws are clear at stow; x 166 needs the arm off stow.
- **Deck** (`validation/chassis_mid/checks.json`, r10): 145 screws, least thread 7.0 mm, none short; no pilot off the rule, no thread
  over 10 mm, no blind holes, no heads in parts; every part on its bed; lidar blind angle 20.9° (unchanged); all 14 laps whole. The 46
  partial rows all read 0.15, the by-design floor (the laps' hex recesses, the towers' pockets); the spine's nose (0.79 in r9, the key's
  end) is gone.
- **Harness** (not changed this round): the RR motor lead's inline connector still sits in the right side fin (18.8 mm³) and on the
  XT30 block's plugs m1–m4 (up to 107 mm³); BAT_SW 0.7 mm from the rocker's plug; bend radii as before.
- **SolidWorks** (`solidworks/V18_robot.SLDASM`): base interference (r10, `validation/solidworks/interference_base.json`): the only part-to-part rows are the rocker's snap fingers in
its stand (5.0 mm³ × 2, their preload, intended); the rest are vendor internals, bearing and spigot press fits. Harness interference (r9): the
  battery lead into the pack (its exit point drawn inside), the RR inline connector above, the carrier's plug touches.

**Reprint, round 3:**
- `riser_arm` and `bracket_d435_riser`: new parts (the tower), replacing `riser_arm` / `riser_adapter` / the cradle of round 2;
- the four decks (fin feet: one set of holes; the spine's pocket);
- all five fins (`support_spine`, `support_side_L/R`, `support_front_L/R`): through pilots for both decks;
- floor 2's four quarters (new seams at (6, −10), screwed laps, the tower's and the moved Teensy carrier's holes);
- `tray_carrier` (moved to (45, −80); its tabs).

## Dec 7: the pedestal without its key, the bin deck's posts keyed

His notes: "remove mounting features from lidar pedestal, on mount and on decks keep the outline"; "add mounting features to the columns
that support the 3rd deck, right above the computer. Mounting features on 2nd deck for easy alignment and no rotation."

- **Lidar pedestal**: the v17 key under its flange is gone, and so is the deck's pocket for it. The flange's outline is engraved in the
  deck's top (0.6 × 0.4 mm groove, as the holders' outlines). The pedestal's four M3 × 14 still locate it (`fins.build_pedestal`,
  `chassis_mid.build`). (v17's README row on the key is history.)
- **Bin-deck posts** (the four 14 mm columns from floor 2 to the bin deck over the computer): each has a **square key** under it, 2 mm
  tall (the post's section less 1.5 a side, R1 corners). The key drops into a **pocket in floor 2's top** (+0.15 a side, 2.2 deep), so a
  post stands located and can't turn while its one screw goes in from below (`upper.POST_KEY`, `post_key_plan`). Keys keep 2.5 mm off
  floor 2's seams.
  - The front posts stood 4 mm from the x 6 seam, where a key would have left 0.05 mm of wall round the pilot. They moved 2 mm forward,
    to (12, ±84), and the bin deck's front edge with them (x 18 → 20). Front keys are 9 × 11 mm, the rear 11 × 11. Each pilot keeps ≥ 2 mm
    of wall in its key.
  - Floor 2's grid pilots and ties keep off the pockets.
- **Reprint**: the pedestal, the four decks (the pocket becomes an outline), the four posts, floor 2's four quarters, the bin deck.
- **Checks (chain r11, build123d only; logs `logs/r11_*`)**:
  - Base: as round 3 (145 screws, ≥ 7.0 mm thread, the 46 by-design partials only, beds, lidar 20.9°, laps whole).
  - Upper: no overlaps (keys in their pockets), none with the base, beds, no short screws, hole audit clean, 14 laps whole. The posts'
    floor screws now thread 8 mm (the key adds 2). Floor 2: 1155 grid pilots, 130 tie pairs.
  - Harness: as round 3.
  - **Open, found in r9 (round 3) and still there:** C12_OUT is drawn up the left slot, back under floor 2, then up through the solid
    plate near (−145, 8) (its centreline 2.4 mm into `floor2_RL`).
  - **SolidWorks** (he asked, r12, all 14 stages; logs `logs/r12_sw_*`): base interference unchanged (only the rocker's intended snap
    fingers); harness interference: no lead or plug on the posts, pedestal or bin deck; C12_OUT through `floor2_RL` (419 mm³, the open
    item above) and the usual inline connectors / plugs on shared bundles. Stage 10 hung once on a SolidWorks process grown to 30 GB
    (paging); it was stopped and the run resumed from stage 10 on a fresh one (60 s).
  - Not run: the arm sweep (the bin deck's front edge moved 2 mm toward the arm).

## Dec 9: floor 2 prints top up; its fin keys become glue-in parts

His note: "the top deck parts have protrusions that match the support fins. These protrusions force me to print the part upside down,
deck floor to the 3d printer bed which would make that part shiny. I want to be able to print the decks upside up. Create additional
parts that will act as those protrusions that I can glue to the already printed fins. On the upper decks make those protrusions
cavities instead."

- **Floor 2's four quarters** (`upper.build_floor`):
  - The Dec 3 keys under the plate (2 mm, into the fins' top pockets) are gone. Each is now a **pocket**, the key + 0.15 a side and 2.2
    deep.
  - Nothing else hangs under the plate (each quarter is 10.0 mm tall, z 176.5–186.5). The laps' tabs lie on the bed, as the deck's do.
  - **Print top up** (`print_beds`: `floor2` `+z`). The lap sockets' 3.5 mm covers bridge 8–11 mm, as on the deck.
- **13 glue-in keys, `key_fin_0`…`12`** (Dark Gray; `upper.GLUE_KEY`, `glue_keys`), one per fin pocket that had a floor key over it:
  - **The base** fills the fin's printed pocket: the pocket's plan less 0.15 a side, for the glue. It is 2.15 tall, sits on the pocket's
    floor, and stops 0.05 under the fin's top, so floor 2 still bears on the fins.
  - **The boss** on the base is the old key, 2 mm, with a 0.4 mm lead-in step at its top.
  - **Printing**: on the base, bosses up, no support.
  - **The fins are not changed.**
  - **Labels**: each key has its number engraved on top, reading toward the robot's centre. Three are one-way:
    - `key_fin_0`'s boss stops 2.5 mm short at its seam end;
    - `key_fin_8` and `key_fin_11` have only part of a boss (floor 2's seam cuts their old keys short).

  Turned round or swapped with a twin, those three would hold floor 2 off. Glue each where the table says, its number reading toward
  the centre. Dry-fit floor 2 before the glue sets.

| Key | Fin | Pocket centre (x, y) |
| --- | --- | --- |
| `key_fin_0` | `support_spine`, the front pocket (54 long) | (30.5, 0) |
| `key_fin_1` … `6` (interchangeable) | `support_spine`, front to rear | (−18.6, 0), (−52.9, 0), (−87.1, 0), (−121.3, 0), (−155.6, 0), (−189.9, 0) |
| `key_fin_7`, `8`, `9` | `support_side_L` (+y), nose to tail | (41, 74.5), (11, 102.7), (−19.9, 131.9) |
| `key_fin_10`, `11`, `12` | `support_side_R` (−y), nose to tail | (41, −74.5), (11, −102.7), (−19.9, −131.8) |

The front fins' tops carry no key (too short for one).

**Checks:**
- `upper.py all` (`logs/dec9b_upper.log`): no overlaps, none with the base (the keys against the fins included); every part on its bed;
  no short screws; hole audit clean; 14 floor laps whole.
- Against the **printed** fins (`printed/fins_dec7`, `validation/upper/glue_keys_vs_printed_fins.json`), every key:
  - touches neither a fin nor floor 2;
  - sits on its pocket's floor (0.1 lower meets it);
  - has 0.15 of play each way (0.25 meets the walls);
  - leaves 0.2 under floor 2's pocket roof.
- **SolidWorks** (Fernando asked, Dec 10; `logs/dec9_sw_*`, every stage exit 0). The stages run:
  - `sw_robot_parts` (20 part STEPs changed);
  - import: floor 2's quarters, `key_fin_0`…`12`, `housing_switch`, `bracket_imu`; `bumper_RR` was rewritten, with the same geometry;
  - the upper, electronics and fastener groups;
  - `robot` (1147 components, no mate errors);
  - `test` (the four pods flexible, the suspension travel as expected);
  - `paths`;
  - base interference.

  The base interference matches Dec 7 row for row (645 interferences):
  - the only part-to-part rows are the rocker's snap fingers (5.0 mm³ × 2, intended);
  - the only fastener past its thread is the M3×18 into `usb_hub` (78 mm³). It was already there Dec 7, from the vendor model;
  - nothing from the keys, floor 2 or the IMU holder.

  The Pi 4 carrier is not in SolidWorks (it is not in upper's build). Not run: `robot_step.py` and the harness.

**Print:** floor 2's four quarters (top up) and the 13 keys (`step_export/upper/parts/key_fin_*.step`).

## Dec 8: a sturdier switch housing (gray), a smaller IMU holder, a temporary Pi 4 carrier

His notes: "improve the design of V18_housing_switch, it has thin features that will break, make it color grey"; "create a temporary
RPI4 mount/carrier that would go where the main computer sits right now"; "make a smaller IMU mount"; the lower decks are printed (first
section).

- **`housing_switch`** (`electrical.ROCKER`, `rocker`). The thin features were:
  - the 3 mm gussets met the panel over only 1 mm of their thickness and stood 2 mm proud of its sides;
  - the −y gusset's foot was trimmed by the wheel keep-out to a sliver;
  - the panel left 3.5 mm of frame round the Ø27 recess;
  - there was 2 mm of base under the counterbored heads.

  Now:
  - The panel is 38 × 6 (the base's width), its top at z 146 (was 144; clear to 148), rounded R4. Its frame round the recess is 5.5 mm,
    6 thick.
  - The Ø20.2 hole's 2.5 mm web, where the snap fingers grip, is unchanged. It is now a ring held all round. The recess is 3.5 deep; the
    fingers reach r 12.3, inside r 13.5.
  - The gussets are 4 mm, flush with the panel's sides, each ending 1 mm inside the cut-back base.
  - A 4 × 4 mm 45° wedge runs along the panel's root.
  - The base is 6 mm (3 mm under the heads); the M3 × 12 threads 9 mm into the deck.
  - **The base's plan and its three deck pilots are unchanged, so the frozen deck is untouched.** It still prints on its outer face.
  - **Dark Gray** (`palette.py`).
- **`bracket_imu`** (`upper.imu`, `imu_plan`). It was a 51 × 29.5 plate; now it is the hull of the two standoffs and two screw tabs:
  - 20 × 30 mm, 1.4 cm³;
  - screws on the grid pilots (70, −40) and (80, −40), under the board's edge, 3.5 mm below it. Screw the holder down before fitting the
    board;
  - the board does not move (its TF stays);
  - floor 2's IMU outline engraving follows the new shape (`floor2_FR`). The other trays still keep off the old plate's box
    (`IMU_TRAY_KEEP`), so none of them moved.
- **`bracket_rpi4`, temporary** (`tools/rpi4_carrier.py`, its own script, not part of upper's build: the baseline keeps the M5 Ultra):
  - **The frame**: 3 mm, 112 × 66.5, 11.3 cm³. Two rails under the Pi's hole rows and two end bars, with a window between the rails, so
    floor 2's ties stay usable.
  - **Floor screws**: four M3 × 12 into floor 2's grid pilots, at (−120, ±20), (−20, −30) and (−20, 20); 9 mm of thread. It fits inside
    the computer's clips, so they can stay.
  - **Standoffs**: four Ø6 × 6 with M2.5 pilots Ø2.2 through standoff and frame (VERIFY the M2.5 pilot on a print). M2.5 × 8 pans hold
    the board, 6.6 mm of thread.
  - **The Pi**: centred on the computer's centre (−70, 0), USB / Ethernet toward +x, the USB-C and micro-HDMI edge toward −y. Its board
    is at z 195.5, its tallest part 26.6 mm under the bin deck.
  - **Marks**: an engraved arrow to the USB end and "RPi4".
  - **The model**: the Pi is an envelope drawn from the RPi 4B mechanical drawing (ASSUMED, VERIFY). No heatsink or case is drawn.
  - **Order**: frame, then Pi, then plugs. The front floor screws are under the USB plugs' path.
  - **5 V**: the Pi's supply is not drawn. v18 has no 5 V converter block (Dec 3: a 5 V buck lives inline in the harness of what it
    powers), so the Pi's 5 V / 3 A buck would be one of those.

**Checks:**
- `upper.py all` (log `logs/dec8_upper.log`): no overlaps among the upper parts or with the base; no bed-fit failure; no screw short of
  6 mm; hole audit clean. The rocker's snap fingers are the only intended fit, 9.98 mm³ as before.
- `rpi4_carrier.py all` (`validation/rpi4/checks.json`, `logs/dec8_rpi4.log`):
  - one valid solid, fits the bed;
  - no clash between the carrier, the Pi, its USB-C plug, the I/O plug zone or the screws and floor 2 or the clips.
  - Not checked: the harness. Its leads are routed to the M5 Ultra's ports.
- `print_files.py`: the deck files it rewrote are identical to `printed/deck_dec7/` (0 mm³ both ways).
- **Not run:** `robot_step.py` (robot_assembly.step still shows the old switch and IMU parts) and the harness. SolidWorks was
  rebuilt Dec 10 with the Dec 9 changes (see Dec 9 above).

**Print (his decision):**
- `housing_switch` (gray);
- `bracket_imu`;
- `bracket_rpi4` (`step_export/rpi4/parts`);
- `floor2_FR` only if the IMU outline engraving matters.

The housing's and the IMU holder's print STEPs are in `step_export/upper/parts`.

## Checks run on v18 (Dec 5–6)

Fernando picked "STEPs + quick checks", then asked for SolidWorks too. Logs are in `logs/`.

**Run, all passing:**
- `wheel_motor all`
- `pod_mid all`: no interference at droop, nominal or bump; bed fits; hole audit clean (the tie bolts and the beam's inner pivot relieved to 10 mm of thread).
- `plunger`
- `chassis_mid all`:
  - every printed part is one valid solid and fits the bed; no base part overlaps the pods.
  - the straps clear FL and RL static by 4.3 mm; the stops by 12.3 mm.
  - hole audit: no thread under 6 mm or over 10 mm, no blind holes, and only v17's by-design lap partials.
  - lidar blind angle 20.9° (unchanged).
- `pod_mid export` (beam access holes)
- `d435_riser motion`
- `upper all`:
  - no overlaps among the upper parts or against the base; no short threads; the hole audit is as v17's (the fin screws' 0.49 mm seam partials, the mic array's vendor holes).
  - D435: arm clearance 11–18 mm; the mount stays 15 mm over the scan plane.
- `robot_step`: `step_export/robot_assembly.step`, 1705 solids, Ø458, z −11.4..419.5.
- `print_files`: 61 STEPs in `print_files/First floor`.

**Results of the new features:**
- **Driver holes:** cut over 3 of the 8 tower screws, at (39, 90), (−39, 90) and (−39, −90).
  - The outer four, at (±124, ±175), sit at r 214.5: an Ø8 hole there would break floor 2's edge (R 218). An open notch in the rim would reach them, if wanted.
  - The one at (39, −90) is under the carrier's tray.
- **Lidar cable:** checked against the built STEPs. It clears the spine by 1.5 mm (the relief) and the side fins by 15 mm or more, and it lies on the pedestal's top face (0.3 mm).
- **Converters:** under the deck, 5.2 mm in plan from the pods' swept moving parts. Upper's check against the base finds no overlap.

**First passes that failed and were fixed:**
- The first strap slots (x ±40) cut FL's and RL's up-screws (3.3 mm of thread) and their under-deck loops met the pods.
- The stops' first places (±60, 150) had no grid pilot.
- A converter plate's rib came out zero-width; a pad on the window's rim already ties it in, so the rib is skipped.

**Harness (rerun for SolidWorks):** `harness_route`, `harness all`, `harness_table` and `electrical_step` were rerun on v18's geometry.
- **Routes:** every lead routes. In the drawing no lead adds lidar blind angle (pinned in fin shadows), and the moving pods clear every lead by 4 mm or more, except C12_OUT at 3.95 mm from RL's tread at bump.
- **Balance plug:** off the pack's +x end it met the stop. It now lies on the pack's top at that end; overlap 0.
- **Open, as in v17:** bends under the allowed radius (no smoothing pass yet); the RR motor Wago against the block's plugs; leads touching the computer's plugs by about 1 mm. The router's raw paths would add 0.7–1.2° of blind angle for four crossings, because v17's pins aren't tuned to v18's layout.

**Not run:** the arm sweeps; `service.py` (not carried).
- **VERIFY:** the lidar cable's Ø and bend; the lidar TF's yaw (the body turned 180°); the servo adapter's port ends; the pack's straps (20 mm hook-and-loop assumed).

**SolidWorks (Dec 6):** `cad/v18/solidworks/V18_robot.SLDASM`, every stage `sw_parts` through `views_close`.
- **Path check:** passes; all 1119 components are files inside v18.
- **Base interference** (harness suppressed): 629 rows (v17: 639). After press fits, thread-formed screws and vendor-internal rows, the real findings are:
  - the rocker in its housing (5 mm³);
  - the D435 plug's screw;
  - the 19 V converter's own screw holes.
  
  All three were in v17 too. v17's rocker housing against RR's tread (26 mm³) is gone (the Dec 4 move). The converters under the deck hit nothing.
- **Harness interference:** the same kinds of findings as v17's (Wagos, computer plugs, inline XT30 pairs on shared paths). One new row, the pack's pigtail entering the pack, is its exit point drawn inside the pack.
- **Fixes made for SolidWorks:**
  - The lidar cable was given a group (`mounts`).
  - The spine's cable relief is now a plain prism. The first relief, chained cylinders and spheres, imported as 0 bodies. Same clearance: 1.5 mm.
  - SolidWorks started by COM came up as two processes, and the first one quit mid-import. The import was resumed on the survivor.

---

*v17's description follows (the design as drawn on Dec 5 in v17; read it with the v18 changes above).*

# cad/v17: the robot's working CAD (Nov 30 2026)

**v17 is v16 with Fernando's Nov 30 overhaul of the first floor** (his list: fins, deck rules, fin mounting, pedestal, fork harness, lug). He
allowed reprints for it ("assume we can reprint parts since it's a major overhaul") and asked to keep the number of parts that need a reprint
small, with a list of what changed (below). The rest of this README is v16's description; where v17 differs, this section wins.

v17 is a complete folder like v16 (scripts in `tools/`, `reference/`, `electronics/`, `validation/`, `step_export/`, `print_files/`); nothing in
it reads another CAD version. **SolidWorks (`solidworks/V17_robot.SLDASM`) was first built Dec 4** (he asked; results under "Regenerated (Dec 4" below).

## What changed in v17 (Fernando's list, Nov 30)

| His request | What v17 does | Where |
| --- | --- | --- |
| Threaded holes Ø2.9 (Ø2.85 under 5 mm of thread): "2.8 is too tight, screws keep stripping". **Dec 1, his rule:** under 10 mm of thread Ø2.85, 10-30 Ø2.9, over 30 Ø3.0, printed sideways Ø2.8; the fork's tie bolts and the "fork beam 50 mm fastener" (the droop lug's M3 x 50) Ø3.0 | `dims.m3_pilot(thread, sideways)`; within 0.5 mm of 10 or 30 either size passes (the printed part keeps its size). The hole audits now measure every M3 pilot's Ø in every printed part and list it against the rule (`pilots`, `pilot_rule` (off the rule: none), `pilot_except`); the thread probe starts at r 1.52, so a thread reads its full length whatever its pilot (the tie bolts thread 45-48 mm, not the 30 the old probe read). As built: Ø2.85 the forks' ring screws (7.5 mm), the retainer (6), the hub's cartridge screws (7.5), the fins' feet and floor (6-10), the deck laps (7.5) and battery clips (7); Ø2.9 the pods' screws into the deck (10-15), the beam's pivot line (9.9 / 16.9: kept, in the band), the key (11.5), the bumper (12.9), the pedestal (10.0, in the band) and the 10 mm grid (any accessory, his pick); Ø3.0 the tie bolts (45-48) and the lug bolt in the deck (12.4: his exception). Nothing in the first floor threads sideways. Exceptions: the hub's roller-axle pilots stay Ø2.7 (his Nov 14 value for exactly that case: sideways, they print large; the rule would say Ø2.8: drill them to 2.8 if he prefers) | `dims.py`, `hardware.py` |
| Wheel clearance 3-4 mm, more round the pod's parts where there is room | The deck's opening is 4 mm round the wheel's revolved envelope (v16 2.0) and 3 mm round the pod's other moving parts, coming down to v16's 2 mm only beside the pod's own screw pilots (no room: 1.5 mm of deck is kept round each). The deck's rim did not move (it is set by the pods' static parts). Pedestal to the front wheels 3.9 mm (v16 3.4) | `pod_mid.CLR`, `CLR_WHEEL_DECK`, `opening()` |
| Fewer zip-tie holes, more Ø2.9 mounting screws in a set pattern (his picks: a 10 mm square grid; half the ties, spread evenly) | 280 Ø2.9 pilots through the deck on a **10 mm square grid on the robot's origin**, square to x / y, wherever the deck is solid and free (v16: 216 on a 15 mm lattice + fill-ins). **41 tie pairs** (v16 72): one per 40 mm lattice point, each slot in a grid cell so no slot meets a pilot, 5.2 x 2.4 slots (v16 4.6 x 2.0), plus one pair beside each pod's harness exit (30-35 mm from it: nothing closer is free underneath). Plan: `validation/chassis_mid/deck_v17.png` | `chassis_mid.accessory_holes` |
| Fins: holes all the way through | Every pilot in a fin (the feet's and the second floor's) runs the fin's whole height along its print axis | `fins.build_fin` |
| Fins: lego / helper features to align on the deck (his pick: locating keys) | A 2 mm key under each foot (its width less 1.5 a side) into a 2.2 mm pocket in the deck (0.15 clearance), kept off the seams and the centre key: spine 4, sides 2 each, fronts 1 each | `fins.FOOT_KEY`, `foot_keys` |
| Fins: larger zip-tie holes, no support (triangular top) | 5.4 wide x 3.0 + a 45° gable on the side that is the roof as printed (the fins print upside down); only where the fin's edge is clear of the deck (the tie goes round it), 3.5 mm of fin under the point. Spine 5, sides 2 each, fronts 1 each | `fins.TIE_FIN_SLOT` |
| Can't fit the fins with the wheels or beams in: cut-outs in the beams | A fin's foot screw may sit over a pod only where a straight driver reaches its head from below: never over the fork and wheel's swept plan, and over the static parts only where the beam can take an access hole (`pod_mid.beam_access_plan`). Each pod's beam gets an **Ø8 access hole** under such a screw: the rear beams (RL, RR) one each, the front ones none (`validation/chassis_mid/beam_access.json`). The side fins now have 2 screws each (v16 3) and the front fins 1 (v16 2; their feet are 13 mm long now, beside the wider wheel openings): the keys and the floor's screws hold them too | `chassis_mid.layout`, `pod_mid.labelled` |
| Pedestal: a forward mark and a shallow locating feature (and the same for anything on the deck) | The pedestal's four ears are on deck grid points again, symmetric: (170, ±20) and (80, ±40). A 1.5 mm key under its flange (the flange's outline less 1.5; the ears are not symmetric front to back, so it only goes in facing forward), FRONT engraved on a flat on the tube's front, an arrow on each front arm. Fins: the keys above; towers, hangers and beam already had theirs (Nov 15). **Not keyed:** the battery clips and the bumper's tabs (each prints on the very face that meets the deck, and the deck prints top up, so neither side can carry a boss) and the electrical cradles (they sit on grid screws) | `fins.PED_*`, `build_pedestal` |
| Fork harness: the zip tie is hard to reach and may hit things; guide the leads so they leave near the pivot | The v16 tie hole is gone. A **Ø5 tunnel through the motor plate** (spline, 78 mm): the leads run back along the plate's rim from the XT30, dive in at y 26, pass under the spring pads and come out of the plate's top just behind them, **23.8 mm from the pivot axis: they move 5.3 mm over the whole travel there** (19.3 mm at the XT30). Plate round it >= 1.5 mm inside (1.0 at the mouth), tightest bend R 11.5. Thread the bare ends in from the exit (Wagos on the other side). **Dec 1 (Fernando: "is it chamfered at the top so it doesn't need supports? It doesn't have to be circular"):** the tunnel runs level as printed (its path lies in a plane parallel to the bed), so its section is a **truncated teardrop**: the Ø5 circle on the bed side, 45° flanks toward the print's up and a 1.1 mm flat roof 3.0 over the centre: no support (a curved tunnel cannot be cleaned out). Walls as before (>= 1.5, 1.0 at the mouth). **Dec 3: printed and tested by Fernando: it works** | `pod_rx.HARNESS_GUIDE`, `pod_mid.harness_guide_report` |
| Lug: mark its orientation (fitted reversed before) | Its boss loses a 5.5 mm corner (45°), so turned round it does not enter the beam's pocket; an arrow to the wheel on each side | `pod_mid.LUG_KEY_CUT`, `marks('rx_lug')` |
| Dec 1: "does the pedestal collide with the wheels? Its bottom surface can be smaller" | It did not, but it came **2.2 mm** from the front wheels' swept envelope at droop (the tube's foot at (136, ±30), where the wheels rise through their openings beside it). The front wheels' envelope + 4 mm, swept droop to bump, is cut out of it (0.2 cm³ off the tube's foot and the flange); the key keeps 1.5 mm off their deck openings. **Now 3.9 mm** (4 less the check's sampling); its thinnest wall stays the head-lobe bosses' 1.8 | `chassis_mid.pedestal_keepout`, `pedestal_wheel_gap`, `fins.PED_KEEPOUT` |
| Dec 1: "add non-supported zip tie holes on the fork just in case, above the channel perhaps" | A **tie anchor** in the motor plate under its top rim, between the XT30 and the tunnel's mouth (where the leads lie on the rim): a U tunnel in the plane x 49.7 (level as printed, the tunnel's truncated-teardrop section, Ø4: no support), its legs opening on the rim at y 8 and 16; a tie goes down one, under a 4 x 6 mm web and up the other, round the leads. Plate round it >= 2 mm. **None over the channel itself:** there the rim is the plungers' pad (the domes ride on it) and the plate over the tunnel is only 3-4 mm; nor beside the exit (the pivot's bearing housing). The tie is drawn (`lead_tie`, with the harness) so the deck's opening and the clearances take it | `pod_rx.LEAD_ANCHOR`, `pod_mid.lead_anchor_report` |
| Dec 1: "bumper screws are not reachable, they collide with the bumper. Add fillets around corner brackets" | The tab's screw sat at r 222.5, right over its 45° gusset (r 221.5 to the wall): no driver reached the head from below. Each tab now reaches in to r 209 and its screw sits at **r 214.5**: a straight driver (r 3.25, 60 long) up to the head clears everything under the tab by 4.3 mm, the gusset included (checks.json `bumper.driver_from_below`). The brackets' joins to the wall are filleted R3 on all 12 tabs (`bumper.bracket_fillets`; the wall is now true cylinders: the plan's 256-gon left facet corners at three joins that refused the fillet). Bumpers and decks were not printed in v17 form yet (the decks' bumper pilots move with the screws). Later the same day, with the flush wall (next row), the tabs moved in another 3.5 with it: r_in 205.5, screws at **r 211**, the driver's gap unchanged (4.3) | `chassis_mid.BTAB`, `bumper_quarter`, `bumper_driver_report` |
| Dec 1: "make the bumpers flush with the main OD of the robot, no need for them to be wider than the white panels. Add features at the edges so they join seamlessly and appear as a full circle" | **The wall's outside is the deck's edge** (r 229, wall r 226-229): **robot Ø458** (was Ø465, the wall 0.5 + 3 outside the deck). Every seam is a **shiplap**, 16 mm of arc centred on it: the quarter clockwise of it carries its outer half (1.4 thick) on over the next quarter's inner half (1.4), 0.2 between them; the only joints you see are a 0.2 hairline at each lap's tip (outside 8 mm counter-clockwise of 0/90/180/270°, inside 8 mm clockwise). No quarter's lap needs another to go on first. **The outer hangers (printed, r 227.2) and their pivot bolts' heads reach into the flush wall:** its inside is pocketed round them (0.5 clear, full height, so a pod still drops out with the bumper on), leaving **1.3 mm of wall** over 38 mm of arc at 62, 118, 242 and 298°; there the hanger backs it 0.5 behind. To the pods' moving parts 4.3 mm (a tab), the wall 7.2 mm outside their swept plan | `chassis_mid.bumper_rb`, `BUMPER_LAP`, `bumper_wall`, `bumper_pockets`; checks.json `bumper.flush` |

## Dec 4 late (Fernando): at most 10 mm of thread, the power rocker moved off the rollers

| His request | What v17 does | Where |
| --- | --- | --- |
| "More than 10 mm of thread should be a pass-through hole of 3.2. So the first deck, 20 mm thick: every hole 10 x 3.2 pass-through and 10 x 2.9 for thread. This avoids stripping"; "check all holes" | **No M3 threads more than 10 mm** (was 20, Dec 3): `dims.M3_THREAD_MAX` 10; `hardware.relieve` cuts Ø3.2 from the screw's entry up to its last 10 mm, now in the base too (`chassis_mid.build`, the base's screws and the pods' screws up into the deck; it was only in `pod_mid` and `upper`). **The deck's 280 grid pilots** (no screw of their own; what screws in comes from above): the **top 10 mm Ø2.9, the bottom 10 mm Ø3.2** (`chassis_mid.grid_pilot`); a cradle's M3 x 12 through its 5 mm base threads exactly those 10. Cut by the relief: the pods' screws up into the deck (12.9 / 14.9 → 10, the bottom 2.9 / 4.9 Ø3.2), the lug bolts (12.4), the bumper screws (12.9), the centre key's screws (11.5), the forks' tie bolts (45 / 47.9 → 35 / 37.9 of Ø3.2 + 10) and the beam's inner pivot screw (16.9 → 6.9 + 10). **Checked:** the base's hole audit (every screw into the deck, fins, pedestal, bumper and the pods' static parts) and the pod's: no thread over 10 mm, none under 6, no blind holes, the partial holes the same 46 by-design laps and tower nut seats as before. Floor 2 (10 mm plate) cannot thread more than 10; the wheel's threads are all under 10 (7.5 at most) | `dims.py`, `hardware.relieve`, `chassis_mid.grid_pilot`, `checks.json` `thread_relief` |
| "Move the on/off switch farther out so it doesn't collide with rollers; the carrier board for it can conform to the wheel cut-outs" | At x -200 the rocker stand's base reached 92 mm² into RR's wheel envelope above the deck (and its swept fork); its receptacles came 3.5 mm from the wheel. **Now 14 mm further out: the panel's rear face at x -214** (its corners r 219; the deck's edge r 229), and the stand (base and gussets) is **cut back round the wheel opening**: 7 mm off every wheel's revolved envelope above the deck, 6 off the pods' swept moving parts (the deck's openings are 4 / 3, so 3 mm of deck stays between them; at 1 mm the engraved outline met the opening's edge fillet and broke deck_RR's boolean). The receptacles are now ~16 mm from the wheel. The deck's engraved SW outline follows the cut-back base; its screws still land on the deck's own grid pilots | `electrical.ROCKER`, `rocker_keepout`, `rocker_plan`, `rocker` |

Also: `chassis_mid.decks_valid` stops the build at the first stage that leaves a deck piece invalid (a broken deck_RR had held the check for 9 h), and `hardware.relieve` keeps a part unrelieved (and says `CUT FAILED`) rather than accept a bad boolean.

**Reprint (his decision):** `housing_switch` (moved, cut back), and the parts the relief reaches: the **four decks** (already on the must-reprint list), `rx_beam` (its inner pivot hole: a printed v16 / v17 beam can instead be **drilled Ø3.2 for 6.9 mm from the screw's entry**), `pod_fork_outer` (the tie bolts: drill the printed ones **Ø3.2 to 35 mm / 37.9 mm** from the entry, leaving 10 mm of thread). Bumper tabs, key and fins unchanged (their screws thread in the deck).

**Not rerun:** harness routes (the rocker's leads start 14 mm further back: BAT_SW / SW_CS lengths in the table are the old ones), SolidWorks, arm sweep / D435 (nothing they see moved except the rocker, on floor 1 under floor 2). Logs `logs/dec4j_*`.

## Dec 4 harness round (Fernando): real connectors, the power chain as it will be wired, leads through the openings they will use (scripts only, STEPs not regenerated)

His answers: converters **trimmed pigtails + XT30**; INA3221 **soldered to its pads**; new holes **anywhere, listed here**; no anti-spark module (the rocker switches the pack, on **floor 1 by the INA226**); a real **e-stop on floor 2 as a signal** (NC contact to carrier J19, the Teensy stops the drives over CAN); servo adapter and lidar adapter sized from the web; USB hub still TBD.

| What | Result | Where |
| --- | --- | --- |
| Power chain | pack -> lead hole -> **rocker** (floor 1, x -200, y -30, on the deck's own pilots) -> **30 A inline fuse** -> **INA226** (-84, -30) -> XT30 block -> drives and converters: BAT_SW, SW_CS, CS_BLK (54 / 74 / 170 mm of 12 AWG pair). Anti-spark module gone. The block's bus-in is now on the side facing the INA226 | `harness.CONNECTIONS`, `electrical.rocker`, `BLOCK_PORTS` |
| E-stop | IDEC HW1B-V4F11-R (photos in `components/ESTOP`; **no free CAD found**: IDEC's is behind a login, TraceParts / GrabCAD refused), so `estop_model.py` draws it from IDEC's dimension page (Ø40 button 32 over the panel, 29.4 x 41.4 x 49.4 behind, Ø22.3 cutout + 3.2 notch; the split of heights read off the photos, +-2 mm). Stand `housing_estop` on floor 2 at (-120, -140), open at +-x for the terminals and lead. ESTOP lead (2 x 24 AWG) to J19 through the right slot | `upper.estop_stand`, `estop_model.py` |
| Connectors | modelled where they were guesses: DC5521 on the servo adapter, Dupont 1 x 6 on the INA226, the Teensy's micro-B as an **up-angle plug** (a straight one met a deck post), inline XT30 pairs on C12_OUT / C19_OUT, the fuse holder, Wago 221s on the motor leads; the lidar adapter and the INA226 are real cradled blocks; no plug on spare sockets | `harness.CONN`, `used_ports` |
| Wire path | slot crossings: C19_OUT, SIG_DOWN (CAN to J6), I2C_226, LIDAR up the right slot, C12_OUT up the left, each pinned at its own u in a fin's shadow: **scan-band blind angle 0**. Motor legs drawn at Ø4 (the tunnel) to a Wago on the deck, then the Ø8 bundle. Router: 2 mm extra on pulled-taut legs. Checks (`validation/harness/checks.json`, `logs/dec4h_*`): **no lead's centreline inside a part, none in the D435's fields, moving pods and arm sweep clear (4 mm)** | `harness.py`, `harness_route.py` |
| Moved to fit | carrier board (30, -66) (J11 off the D435 lead, the Teensy plug off the post); servo adapter x 85; lidar adapter (-5, -150); INA226 (-84, -30) at 0 deg (was over RR's motor plug) | `electrical.py` |

**Printed parts that change (reprint is his decision):** new `housing_estop`; `housing_switch` is now the **floor-1 rocker stand** (a different part; it was on floor 2); **floor 2's four quarters** (the old switch stand's screws, the new e-stop stand's four, marks STOP / SW / INA226 / LIDAR, the moved cradles' pilots and ties); `tray_carrier` and its standoffs (board moved); `bracket_servo_adapter`, `bracket_lidar_adapter`, `bracket_current_sensor` (new places); `bracket_xt30_block` (a notch for the bus-in plug); `bracket_anti_spark` is gone. **The first-floor deck is not changed** (the rocker uses existing accessory pilots).

**Still open (harness check):** (1) **bend radii**: every lead has corners under its allowed radius (tightest 0.6-4.9 mm against 6-25 allowed): the voxel route is pulled taut but not smoothed to a minimum radius; a bend-limited smoothing pass is the fix. (2) **Wago placement**: no clear straight spot found for three of four motor legs; RR's overlaps the side fin (19 mm3) and the block's plugs. (3) Three leads touch neighbouring computer plugs by about 1 mm (R19, D435, LIDARUSB); the C19_OUT XT30 pair has no clear spot either. (4) The rocker's rating (Ø20 snap-ins are 10-16 A against 30 A peak) and the e-stop's measured size need checking on the real parts. (5) Fuse and Wago sizes are ASSUMED.

## Dec 3 late round (Fernando): servo adapter off the riser, flat switch, more ties, converter detail, the vendor lidar, a short round riser, deck-style seams (scripts only, STEPs not regenerated)

| His request | What the scripts do | Where |
| --- | --- | --- |
| "Put the servo adapter somewhere else so we don't need 90° USBs" | The board stood on the riser's rear, 40 mm in front of the PC's front panel. It is now an **EL block on floor 2 at (75, 85)**, flat in a cradle on grid pilots beside the riser's +y side (mark SERVO), its USB-C (`sa_usb`) and DC (`sa_dc`) at its ends; the riser board, its spacers and the riser wall cuts are gone. The PC's three front plugs are **straight again** (the right-angle kinds stay in `devices.PLUGS`, unused); the Teensy's lead runs 9 mm straight before it turns -y, outside the D435's USB-C lead (`devices.PC_STRAIGHT`). The IMU moved 38 mm forward (`IMU_DX`) to clear the straight plugs; its holder's base is x 44-95 so it lands on the grid pilots at x 50 and 90 beside the board, with an Ø8 notch over a fin's floor screw head | `electrical.BLOCKS['servo_adapter']`; `upper.IMU_DX`; `devices.PC_PORTS` |
| "On/off switch rotated 90°, parallel with the deck, sturdier stand with 4 legs" | **Flat stand** at the open rear-right corner (-120, -140) (the old rear-rim spot sits under the bin deck): a rounded 32 mm top plate with the rocker pointing up (Ø20.2 snap hole, Ø27 finger recess, key notch), **four rounded legs**, a 3 mm base frame (54 mm square) with a middle opening for the leads, four M3 x 10 into the grid pilots at its ±20 corners, outside the plate (driven from above); the receptacles hang down inside. Prints upside down, plate on the bed. The INA3221 moved to (-105, -88) to clear it | `upper.SWITCH`, `main_switch`, `switch_plan`; `electrical.BLOCKS['ina3221']` |
| "Add 50% more zip ties" | Floor 2's tie lattice **50 x 20 staggered (odd rows +20 in x): 131 pairs (40 x 40 gave 83: +58 %)**; the 10 mm grid allows +33 % or +58 %, nothing between. Floor 2 only: the first-floor deck is printed | `upper.FLOOR_TIE_LATTICE` |
| "To the 19 V and 12 V add more mechanical detail, ribs etc, including the wires coming out (pictures in /components)" | Each converter is an **aluminium case** (flange, core, chamfered fins along x, bosses; the 12 V's corner holes, the 19 V's mid-side U-slots) with a **grommet and four leads** (red in, black x 2, yellow out) leaving one face, drawn 18 mm straight out (25 reached the side fins); the lead faces turn toward the robot's centre (12 V angle -5, 19 V 185), the harness starts at the lead ends (`('lead', 'in'/'out')` ports). Sizes from the listings' photos (ASSUMED, VERIFY) | `electrical.CONV_DETAIL`, `conv_body_local`, `conv_parts`, `conv_lead_end` |
| "Use this STEP file for lidar: components/lidar/RPLIDAR A2.STEP" | The vendor A2 (the same file in `reference/parts`) is the lidar **in the world and the robot STEP** (`fins.lidar_model`, part Y up, X → robot y, Z → robot x, base on the pedestal top), exactly inside the old Ø76 x 41 envelope; the cylinder stays for the height map, keep-outs and the harness | `fins.lidar_model`; `world.base_items`; `robot_step` |
| "Make the riser parts more organic, fillets, rounded corners"; "Why is it so long?" | **Shortened to x 100-205** (was ~62-205): the rear half carried v10's leverage screws, the old buck bosses and the servo board, and the front ears by the D435 now anchor it. A **rounded open box** (R10 outside, R6 inside, 4 mm walls, a centre web), a 4 mm foot blended into the ears on a **45° skirt**, rounded screw columns and gussets; the adapter is cut to x ≥ 100 with R10 rear corners and new rear counterbores at x 108. The D435's lead now ends at x 100 | `upper.RISER`, `arm_kit`, `riser_foot_plan`, `ADAPTER_SCREWS`; `d435_riser.LEAD_END_X` |
| "Wouldn't regular dovetails like in the first floor work?" | **Yes: floor 2's seams are now the deck's dovetail half-laps.** The lower quarter's tab (neck 8, flare 11, 13 deep) fills the plate's lower 6.5 mm; the upper quarter's socket the rest; one M3 x 10 down through each lap where it clears the devices. The old lips, ribs and separate seam half-laps are gone. 14 laps, 20 screws (RR/RL at x -205 has no room) | `upper.SEAMS`, `LAP_TAB`, `seam_layout`, `build_floor` |

Colours: the converters' cases aluminium, grommets black, leads red / black / yellow (`upper.COL`, `electrical_step.colour`). Print beds: the switch stand `-z`, the servo adapter's cradle `+z`; the riser board's entries removed.

**Regenerated (Dec 4, he asked for a full SolidWorks assembly):** `upper check` clean (no overlaps, none with the base, beds, short screws, hole audit; lidar blind angle unchanged), then `chassis_mid export`, `upper export`, harness routes + `harness all` + table, `electrical_step`, `robot_step`, `print_files` (logs `logs/dec3b_*`). The check's fixes: the IMU holder base x 44-95 (grid pilots), the switch base 54 mm, the Teensy lead's 9 mm straight, converter leads 18 mm from the grommet's face, the riser's screw columns flush, zero-volume slivers dropped from floor 2's quarters. **SolidWorks (first v17 build):** it imported the decks' and floor 2's quarters as 0 solid bodies (one top face with 100-400 holes; valid in OCC); `sw_robot_parts.sw_fix` now writes such parts split in strips along x (same geometry, the face in pieces), and holder marks keep 1.5 mm off the seams (`electrical.mark_cutter(keep_off)`). The import stopped at `harness_plug_lidar` (SolidWorks hung, closed 08:00) and resumed (`logs/dec4_sw_resume.sh`, logs `dec4_sw_*`): `pod_fork_outer_FR`, a valid solid, also imported as 0 bodies; the same shape re-read and re-written by build123d imports fine, so `sw_robot.py import` now retries such a part through that round trip (`reimport_roundtrip`) and checks the solid count before it saves (a saved bad part was skipped on reruns). **All 14 SolidWorks stages ran** (assembly, paths, interference, views `validation/robot/solidworks_robot_*_close.png`). **Base interference** (`validation/solidworks/interference_base.json`): the computer stood on two rear-fin screws' pan heads (x -62, -110, 78 mm3 each; the Dec 3 clips put it on the plate): those two are now **M3 x 18 flat heads in Ø6.5 countersinks** in floor 2 (`upper.build`; upper check clean again, chain `logs/dec4_pc_flat.sh`); the rocker's snap fingers through the stand's web (5 mm3 each, their preload, listed as an intended fit by the upper check); still open: the D435's drawn lead over the carrier board's edge (25 mm3; the shortened riser ends it at x 100, over the board) and a carrier screw, the current-sensor bracket on RL's motor lead (1.4 mm3). **Harness interference** (`interference_harness.json`, 81 pairs) shows the same open list as the harness check below plus the motor leads in the inner forks (145 mm3, pre-existing) and the servo adapter's bracket on its two plugs. **The harness check reports** (not fixed): the converters' drawn XT30s in the side fins and on each other, C19_OUT 1.5° outside the fin shadows, the lidar adapter's envelope in floor 2 and the switch stand, the hub's two plugs, the Teensy plug in a deck post, smaller plug touches (INA226, INA3221, J11 / D435).

**Legacy survey (his "other features we carry from older designs"), not changed yet:** `devices.devices()` still builds the battery, power, mcu and servo-adapter envelopes (only the computer is read); the unused right-angle plug kinds; `harness.py`'s floor tables keep holes off the 5 mm plate's lips (`LIP_W`, `BOSS_*`, kept only for them); the bin deck no longer holds the PC down (5.2 mm gap: the clips hold it in plan only); the adapter's filled v10 pilots; the deck's spare `DECK_HOLES`; the harness's lidar-adapter envelope beside the new switch.

## Dec 3 evening round (Fernando): threads, fins, marks, keys, the converters on the deck, the M5 Ultra (STEPs regenerated Dec 3, 21:21)

He asked for the scripts first and to be asked before any STEP is regenerated. What the scripts now draw:

| His request | What the scripts do | Where |
| --- | --- | --- |
| "Threaded holes: 3.2 mm holes with a 2.9 mm x 10-20 mm deep undersized threaded hole, like in the coupon (the screw didn't heat up and I stopped stripping screws); all except the rollers'" | **Every M3 thread is Ø2.9 for at most 20 mm.** Where a screw would thread further, its part gets a **Ø3.2 relief from the screw's entry, a 45° cone, then the Ø2.9 pilot for the last 20 mm** (coupon_m3 row R3.2), cut by one pass, `hardware.relieve`, from the screw records on the real solid (called by `pod_mid.build` and `upper.build`). The Dec 1 sizes by length (Ø2.85 under 10, Ø3.0 over 30, Ø2.8 sideways) and the lug bolt's Ø3.0 are gone; the roller axles stay Ø2.7 (the one exception). Today only the **fork's tie bolts** thread over 20 mm (45 / 47.9 in `pod_fork_outer`): now 25 / 27.9 of relief + 20 of thread each (tested on the fork: one valid solid, audit clean). Threads under 10 mm keep their length (≥ 6 mm rule). The audits list any thread over 20 mm as `thread_over_max` | `dims.M3_RELIEF_D`, `M3_THREAD_MAX`, `m3_pilot`; `hardware.relieve`, `audit` |
| "Reduce the number of zip ties in the top deck, way too many" | Floor 2's ties: one pair per **40 mm** lattice point (was 20: 329 pairs), still everywhere incl. under devices, plus the harness slots' end pairs | `upper.FLOOR_TIE_LATTICE` |
| "Make the opening of the upper deck where the RealSense sits smoother, it has sharp corners" | The D435 notch's back corners **R2** (they are the camera body's corners, 1.0 pad: R2 leaves it 0.17 clear; the notch can't widen, the riser's foot ears start 0.2 beside it) and its corners at the rim **R3** (R5 would undercut the riser ears' tips: 6.8 mm²; R3 1.7) | `d435_riser.floor_notch`, `NOTCH_FILLET` |
| "Holes on the edge of the fins to zip tie harnesses to the back of them as they run up to the upper deck" | Tie slots by each fin's **tail** (its far end from the lidar, where the leads climb in its shadow): 3 x 5 mm tunnels with a 45° gable (no support as printed), 3 mm of fin to the edge, every 25 mm from the deck to under the floor; the strap goes through and round the tail | `fins.TIE_EDGE` |
| "Why are the dovetails on the upper deck more complicated than the lower deck?" | Answered in the session, not changed: the deck's dovetail **is** its half-lap (one feature, 2 screws down through it); floor 2 stacks full-thickness dovetails + a separate seam half-lap + separate screws from below (its history: a 5 mm plate, where a half-lap tab would be 2.5 mm). With today's 10 mm plate the deck's scheme fits: proposed | `upper.SEAMS`, `seam_layout` |
| "The fins thin out towards the bottom, why? Same thickness throughout. Keep the arches; channels or large holes at the top of the arches to route thinner harnesses through the top deck" | **One thickness, 10 mm** (`FIN_T`), deck to floor (was a 16 mm flange, 8 below the scan band, 9-14 at the deck: v14's legs). In the scan band the fin stays inside the cone of its own lidar shadow (the 5 mm web's at its near end), so the **blind angle does not grow**; near the lidar the cone is under 10 mm and the fin widens again under the band on a 45° chamfer. An **Ø6 channel** up from each arch's crown through the fin's top (along the print axis), where the fin is full width through the band and 2 mm off its pilots; the floor has an **Ø7 hole** over each (the spine's arches: the spine lies on floor 2's seams, so each hole is a notch in two quarters) | `fins.FIN_T`, `band_cut`, `ARCH_CHANNEL` |
| "For every carrier part, a very small relief on the deck to know where it goes" | Every holder's **outline groove (0.6 wide, 0.4 deep) and short name** in the top: deck (12V, 19V, CUR, SW, XT30) and floor 2 (ARM riser, IMU, switch, PC, PCB, INA, HUB); the battery's outline in the deck's underside (where its clips go) | `electrical.MARK`, `mark_cutter`; `chassis_mid.build`; `upper.holder_marks` |
| "Lego-like features, shallow recesses / pegs between fins and lower + upper deck" | Lower: the v17 foot keys (kept). Upper: **2 mm keys under floor 2** (it prints top down, so they grow up) into 2.2 mm pockets in the fins' tops, between the floor screws, each whole in one quarter (none on the spine: both floor seams run along it) | `fins.FLANGE_KEY`, `flange_key_plans`; `upper.build_floor`; handed over in `validation/chassis_mid/fin_top.json` |
| "Do any of the power converters fit next to the battery on the bottom of the lower floor?" | **No.** Under the deck the pods leave a 55 mm corridor along x and the pack takes 46 of it: no 74 mm square fits anywhere down there (the current sensor would, beside the pack at (11, ±45)). **On the deck's top** each side lens takes a 74-76 mm square (with the height map's 2-3 mm clearances), not a walled cradle (79) | session check on `pod_fp.pkl` / `hmap.pkl` |
| "No 5 V regulator, it lives inline with the harness of whatever it powers"; the 12 V (YIPIN 16-58 V → 12 V 10 A, 74 x 74 x 32) and 19 V (9-36 V → 19 V 10 A, 74 x 74 x 32) he bought | **No 5 V block.** Both converters **on the deck**: 12 V in the left lens (17, 181), **19 V in the right lens (15, -182), down from floor 2**. Each on a **flat 7.5 mm plate** (no walls: no room), M3 x 10 through its own flange holes into the plate (corner holes / mid-side slots: ASSUMED from the listings' drawings, VERIFY), the plate on deck grid pilots under it. The face and hub's 5 V: an inline buck on the 12 V rail (ASSUMED). Harness table: BLK_5 and C5_OUT gone | `electrical.BLOCKS`, `FLANGE_PLATE`, `flanged`; `harness.CONNECTIONS` |
| "Place the current sensor close to the battery, 19 V and 12 V converters, lower deck probably" (his STEP) | On the deck at (-75, 40), beside the pack (the deck has no grid pilots over it, |y| < 30: (-66, 26) had none under its cradle) and between the two converters, in a walled cradle on 3 grid pilots; drawn from his STEP (copied to `reference/electronics/current_sensor.step`), header pins up (ASSUMED); which current it reads and its terminals VERIFY | `electrical.BLOCKS['current_sensor']`, `VENDOR_BLOCKS` |
| "USB hub will be zip tied in place so no need for a carrier board" | **No hub tray**: the hub sits straight on floor 2 at (-40, 120) on the 40 mm tie lattice; its engraved outline is its own footprint (90 x 28, ASSUMED) | `electrical.TIED` |
| "Model the ports of the computer to see where they will come off. Mini PC is [GMKtec M5 Ultra 7730U]" | **`devices.computer()`**: 128.8 wide x 127 deep x 47.8 tall, 528 g, its panels' 13 openings cut 3 mm deep; positions read off the maker's photo (ASSUMED, ±3 mm, VERIFY): front (toward the arm), from -y: power button, 3.5 mm jack, USB-C, 2 x USB-A 3.2; rear, from +y: lock slot, a stacked USB-A pair (y 33), HDMI under DP (y 10), 2 x 2.5 GbE (y -10, -31), DC jack (y -51). Plugs and bent leads drawn on the seven in use. **The front needs right-angle (up-angled) plugs**: the servo adapter's board stands on the riser's rear 40 mm in front of the panel (x 34), so straight plugs and their bends hit it (first check: 250-360 mm³); up-angled, the leads rise at x ~14 to z 231 (the bin deck 239.5): USB-C = D435 (an up-angled C-to-C lead, USB 3), USB-A = Teensy, USB-A = the hub's uplink. Rear: USB-A pair = lidar adapter (lower, turning +y: the HDMI is at its height) and mic array (upper, -y); HDMI straight, up behind the bin deck's rear edge (x -209 vs -200); DC 19 V a right-angle plug turning -y (a straight one reached the main switch's receptacles). Its top is 234.3: 5.2 mm under the bin deck (was 1: the bin deck no longer touches it; the clips hold it in plan). The clips' arms along the panels are 6 mm (were 14: the power button and DC jack sit 9-11 mm from the corners). `harness.py` routes on from the drawn leads' ends | `devices.py`, `upper.py`, `harness.py` |

Also fixed: `harness.py` did not parse (two retired-stage messages, Dec 3, had an apostrophe inside single quotes).
**Regenerated (he asked, Dec 3):** `chassis_mid export`, `pod_mid export`, `upper.py all`, `robot_step.py` (926 items, 1,654 solids read back), `print_files.py`. **Checks run:** `chassis_mid check` (every part valid and on the bed, the spine at 45°; hole audit: no pilot off the rule, no thread over 20 mm, no blind holes; lidar blind angle 20.9° as before) and `upper.py check` (no overlaps, none with the base, no bed-fit failure, no screw short of 6 mm, hole audit clean, the D435 mount adds no blind angle). The first upper check caught the straight front plugs in the servo adapter, the DC plug in the switch and the rear USB in the HDMI: fixed above. **Not rerun:** the harness routes (the 19 V now on the deck, no 5 V, the M5's ports), SolidWorks, the arm sweep and D435 views. Logs `logs/dec3_*`.

## Second floor: a plain 10 mm plate, a 10 mm mounting grid, ties everywhere, trays on the grid (Dec 3, Fernando)

His requests: "10 mm mounting holes on the 2nd floor + trays for components. Few zip ties, more holes than zip ties"; then "zip ties are for
future proofness, they should be everywhere, including under devices" and "make the upper floor 10 mm thick and a simple plate"; the arm
must not move ("only place the arm a little lower ... or tweak the current arm mount to be less tall"). The aim is that a part not yet
bought (computer, 19 V converter, INA3221, hub, the carrier PCB) can be any size: its holder is reprinted, the floor never changes.

- **Plate**: **10 mm, plain** (z 176.5..186.5, `fins.FLOOR2_T`): no bosses, no rim lips, no ribs. It grows **up** (its underside stays: the
  lidar's top is 3.8 mm under it and the fins' flanges fill the band between the lidar's scan band and the plate). Four quarters as before
  (bed fit unchanged), 1,281 cm³ of solid (the 5 mm plate with bosses, lips and ribs: 939); printed with ordinary skins and 15 % infill
  the two come out about the same mass (estimate, not sliced), and the 10 mm plate is several times stiffer in bending.
- **Seams**: the side and front seams are **half-laps inside the plate** (the lip quadrant's lower 4 mm runs 6 mm under the other's upper
  6 mm; `upper.LAP_LOW`). Their M3 x 10 come **up from below** (put in on the bench before the floor goes on), heads under the plate, 6 mm of
  thread in the upper layer, so the top stays flat for trays. The dovetail tabs as before (now 10 mm thick), the plate whole 2.5 mm round
  each. The rear seam is still the tabs on the spine's floor screws.
- **The arm does not move**: the riser is **5 mm shorter** (v10's 4 mm foot plate rises onto the new top, its walls lose 5 mm; its top and
  the adapter stay at z 212: `upper.DZ_RISER`), so the arm, its reach, the D435, the bin deck and the face are where they were. The
  adapter's long screws are 5 mm shorter (rear M3 x 40 into the floor, front M3 x 30 into the riser's foot). The servo adapter's bracket
  starts 3.5 mm higher (z 187) and its board sits 2 mm higher. The computer stands **on the plate** (its clips' floors are outside its
  footprint now): its top 238.5, 1 mm under the bin deck (was 3 mm: a computer taller than 53 mm needs longer bin-deck posts). The D435's
  cradle loses its bottom 1 mm (its bed is now the floor's top). The carrier PCB's standoffs are 3.4 mm (were 6, `electrical.CARRIER_STANDOFF`): the
  board rose with the floor into the D435's lead, which runs beside the riser at y -63..-58.5, z 195.4..199.9; it is now 0.9 mm under it
  (z 192.9..194.5; the M3 x 8 board screws still thread 6.4). Moving the board aside instead ran its tray into the 19 V converter's.
  The main switch and its housing rise 5 mm with the floor (the rocker's centre z 205).
- **Grid** (`upper.floor_layout`): **1,141 M3 pilots on a 10 mm square grid on the robot's origin** (the deck's grid, so the floors' holes line
  up), Ø`FLOOR_GRID_PILOT` = **2.9** (`dims.m3_pilot(10)`: every pilot threads the plate's full 10 mm; a holder's 3 mm tab takes M3 x 10-12).
  A grid point is kept where the plate round it is plain (2.6 mm to an edge, seam, tab, socket, slot or the D435 notch), off the fins'
  flanges, and 7 mm from other screws (fin floor screws, seam screws, the riser's; 8 from the bin-deck posts). Pilots over the lidar stay
  (a screw there must not reach 3.8 mm below the plate). **When the M3 coupon gives new sizes, change the rule in `dims.py`: every floor pilot
  follows, and their places stay put.**
- **Ties: 329 pairs, everywhere** (Fernando: "including under devices"): two beside each harness slot's ends, then one per 20 mm lattice
  point over the whole floor, the cable direction alternating x / y like a checkerboard. Each slot sits in the middle of a grid cell (pairs
  10 mm apart, slots 5.2 x 2.4), 3 mm of plate from the pilots round it, so **a tie costs no pilot**. None on a half-lap (the other layer
  would block it), over a fin's flange (the floor sits on it) or over the lidar (the strap would hang in its 3.8 mm gap).
- **The fins' floor screws** are M3 x 18 (were x 12): 10 through the plate, 8 in the fin.
- **The riser by the D435 (Dec 3, Fernando: "so it doesn't wobble, very secure and stiff")**: its front end, where the camera sits in its
  pocket, stood on the two M3 at x 158 only, over the camera's notch. Each side wall now has a 4 mm foot ear outside it (y 48..67, x 160
  to r 217) with two 4 mm gussets up the wall (14 mm high) and three M3: two M3 x 12 into floor grid pilots (170 / 180, +-60) and one M3 x 22
  through the ear and the floor into the front fin's flange (the fin's floor screw, longer: riser, floor and fin clamped in one stack on
  the deck). The riser is 128 cm³ (89), 150 x 134 mm on the bed.
- **Holders screw into grid pilots only** (25 used). The 19 V, INA3221 and hub trays: up to four tabs out to grid pilots 4-14 mm outside
  the tray (`electrical.TAB_OUT`). **The carrier's tray is new**: the board's corner holes (95 x 55 apart) can't all land on a 10 mm grid,
  so the board screws into its tray (M3 x 8 into Ø2.85 standoff pilots) and the tray screws to the floor on four tabs; a new board revision
  takes a new tray. **Computer clips**: each finds the nearest grid pilot 4.5 mm or more outside the computer's corner, the tab a hull out to it:
  another computer means moving the clips' corners in `devices.py` and reprinting four small clips. The **IMU holder** and the **main switch
  housing** pick the nearest grid pilots under their bases (the switch's are now (-190 / -170, -40 / -50)). The arm riser and the bin-deck posts
  keep their own screws (fixed parts, known sizes).
- Plan: `validation/upper/floor_plan.png`; every pilot, tie and the holders' pilots in `validation/upper/floor_grid.json`.
- Nothing on the second floor is printed yet, so nothing needs a reprint.
- **Spine fin, a fix the check found (Dec 3)**: v17's whole-height fin pilots had merged the spine's last floor screw (u 328) with its tail
  foot screw's (u 326.9) into one slot, leaving 4.6 mm of thread. That floor screw is now at u 320, x -200 (`fins.SPINE['floor']`), and the
  rear seam's last tab moved with it (`upper.SEAMS`, -208 -> -200). A spine printed from the earlier v17 files can be drilled instead: an
  Ø2.85 pilot 10 mm deep at x -200 on its centre line.
- The IMU holder's base is 2.5 mm narrower at its +y edge (to y -26.5), clear of the servo adapter's bracket.

## Parts: what to reprint (from `validation/compare_v16.json`: every print STEP against v16's, boolean difference both ways)

**Must reprint (incompatible with the v16 parts they meet):**

| Part | Qty | Why |
| --- | --- | --- |
| `deck_FL`, `deck_FR`, `deck_RL`, `deck_RR` | 4 | the grid, the wider openings, the fins' and pedestal's pockets, the fins' new screw places |
| `support_spine`, `support_side_L` / `R`, `support_front_L` / `R` (fins) | 5 | keys, through holes, new tie slots, screw places changed; a v16 fin does not match the v17 deck's screws, a v17 fin does not sit on a v16 deck |
| `pod_fork_inner` | 4 | the harness tunnel (truncated teardrop, no support), the spare tie anchor (Dec 1) and the ring screws' pilots Ø2.85; it fits every other pod part as before (a v16 inner half still works, with v16's tie) |
| `pedestal` | 1 | never printed; v17's ears are on the new deck's grid; Dec 1: 4 mm off the front wheels |
| `bumper_FL` / `FR` / `RL` / `RR` | 4 | Dec 1: flush with the deck (Ø458), shiplapped at the seams, pocketed round the outer hangers; the tabs reach further in, their screws at r 211 (reachable), the brackets filleted R3; the decks' bumper pilots moved with them. Never printed and not in the First floor print set (STEPs in `step_export/chassis_mid`) |

**Small reprint, optional:**

| Part | Qty | Why |
| --- | --- | --- |
| `rx_lug` | 4 | the keyed boss and the arrows (6 cm³ each). A v17 lug also fits a v16 beam, unkeyed (the arrows still show the way) |

**Keep the v16 print and drill (no reprint):**

| Part | Qty | What to do |
| --- | --- | --- |
| `rx_beam` RL and RR | 2 | an **Ø8 hole straight through** (vertical as fitted) at 17.4 mm from the beam's inner (IN) end and 13.5 mm from its back face: the side fin's screw and a driver go up through it. The v17 beam files also fill one corner of the lug's pocket (the key): reprint them only if you want the lug keyed |
| `rx_beam` FL and FR | 2 | nothing (they differ from v16 only by the lug pocket's keyed corner) |
| `pod_fork_outer`, `wheel_hub`, `pod_retainer` | 4, 4, 4 | **pilot-only**: open their M3 pilots from v16's Ø2.8 to **Ø2.85** (a 2.85 mm drill, or a #33 at 2.87; Dec 1 rule: all three threads are under 10 mm): fork: the 3 ring screws'; hub: the 3 cartridge screws'; retainer: its screw's. The hub's roller-axle pilots stay Ø2.7 (his Nov 14 value; the sideways rule would say 2.8) |

**Unchanged (identical to v16):** towers, hangers (both), pin, rings, 6804 cartridge cup and cap, roller cores, sleeves and treads, battery
clips, deck key.

## Checks run on v17 (Nov 30, rerun Dec 1 for the pilot rule and the tunnel's section, Dec 3 the second floor) and not run

Dec 3 (the second floor: the grid, then the plain 10 mm plate with ties everywhere): `chassis_mid export` (the spine's floor screw) and `upper all` (last run on the 10 mm plate): every printed part one valid solid on the
bed, no overlap between upper parts or against the base, every screw 6 mm or more of thread, hole audit as v16 (the servo bracket's two
by-design partial holes, the mic array's vendor holes). `upper`'s thread check now measures from r 1.52 (outside v17's largest pilot,
Ø3.0); at r 1.42 a Ø2.9 pilot read 11 % short (6.1 mm as 5.4). Not run: `chassis_mid check` (only a fin screw place changed), the harness
routes, `service.py`, SolidWorks.

Dec 1 rerun: `wheel_motor all`, `pod_mid all`, `chassis_mid all`, the beams' re-export, `robot_step`, `print_files` and the comparison with v16 (same groups as Nov 30): no M3 pilot off the rule in the pod or the base (`hole_audit.pilot_rule` empty; the four lug bolts under `pilot_except`: in the base's checks.json they were moved there by hand after the build, the exception check missed the pod prefix, fixed in `hardware.audit`), no interference, no blind holes, bed fit passes, lidar blind angle 20.9°. Nov 30 run: `wheel_motor all`, the coupons, `pod_mid all` (no interference in any pose, hole audit as v16 plus nothing new, bed fit, the guide's
report), `plunger`, `chassis_mid all` (every printed part one valid solid and on the bed, no base part against the pods, hole audit: no short
threads, no blind holes, half holes only v16's by-design laps; lidar blind angle 20.9° as v16), `robot_step`, `print_files`. **Not rerun:**
`upper` (rerun Dec 3, above), the D435 and arm checks, the harness routes
(`harness.py`'s motor leg now follows the guide; not run), the electrics (their cradles find the new grid), `service.py`, SolidWorks.

---

*v16's description follows (the design as drawn on Nov 30 v16; read it with the v17 changes above).*

# cad/v16 (history in this file): the robot's baseline CAD (Nov 19 2026)

**v16 is a clean copy of archive/cad v15's baseline** (Fernando, Nov 19: "create a v16 folder and only move the baseline design of the CAD, leave
behind any intermediate proposals or unused files"): the mid-deck robot with every choice made on v15 up to Nov 19, including **the M3 spring
plunger as the baseline** (`tools/plunger.py`) and the plunger as separate parts in SolidWorks. Left in archive/cad v15 (history, reproduction): its
dated review rounds and status notes (its README), the superseded triangle study (`studies/`), the plunger study with the M4 cap try-out
(`tools/plunger_study.py`), the Nov 14 harness notes, the bumper strategies (not drawn), the unused 12 V riser buck, XT30 and duplicate IMU
models, and every generated output. Nothing in v16 reads archive/cad v15.

v16 is a complete folder: its scripts (`tools/`, map in [tools/README.md](tools/README.md)), reference parts (`reference/`, the electronics'
SolidWorks sources in `electronics/`), checks (`validation/`), STEPs (`step_export/`), print files (`print_files/`), the SolidWorks viewing
assembly (`solidworks/V16_robot.SLDASM`) and run logs (`logs/`). It reads nothing from another CAD version; the one outside import is the
robot's own `ros/src/omni_arm` kinematics. **`./regen_all.sh` regenerates everything** in order, checks included (`./regen_all.sh sw` adds the
SolidWorks rebuild and its checks; ~2 h with SolidWorks). **For an everyday change use `./quick.sh`** (no checks): `./quick.sh pod sw` after a
pod change (towers, forks, plungers ...) rewrites the pod STEPs, print files, `robot_assembly.step` (base and upper from
`robot_step.py`'s cache) and the pod's SolidWorks parts, re-imports only the changed parts and re-mates the four pods (~7 min). Nominal CAD
and hand statics: nothing here is printed or load-tested.

The sections below describe the design as drawn; numbers quoted from checks are v15's last runs unless the section says v16 (the v16 run is in
`logs/` and `validation/`).

## The idea (Fernando, Nov 14)

- **The floor deck sits above the pods' pivots and below their spring towers** (robot z 80–100; v14's frame was z 40–62).
- **The pods hang under the deck,** bolted up from below. **A pod drops out downward;** its towers and springs stay on the deck.
- **The second floor and everything on it are v14's, in place** (z 176.5); the fins stand on the deck.
- The wheels keep v14's positions (layout F: rolling lines tangent to r 154, slid −20), so the kinematics, firmware and ROS drive are unchanged.

![plan](validation/chassis_mid/plan.png)
![with fins](validation/chassis_mid/iso_with_fins.png) ![fins](validation/chassis_mid/iso_fins.png)

## The pod (`tools/pod_mid.py`)

P4's fork, pivots and beam (archive/cad v14 Pod_reimagined_4) with **hangers** in place of its side frames. The pod hangs under the deck; its two
spring towers stand on it.

| | |
| --- | --- |
| Hangers | 14 mm under the tower, tapering to 8 behind the pivot, z 60-80, printed on the outer face (Nov 15); the pivot boss on the 627's inner race, an M3 x 35 pivot screw from the hanger's outer face through the 627 and the beam's pin into the beam (no shim: exact-length bosses, sand or shim at assembly) |
| Load path | the springs push the towers up and the pivot pulls the hangers and beam down (about 2x the wheel load). **2 x M3 x 50 per side** go up from the hanger's underside through hanger, deck and the tower's end into a hex nut in a recess in the top of each 12 mm stub tab (printed top down, the stubs need support): a clamped stack that closes the spring loop, so the deck carries only the net wheel load. 1 x M3 x 30 per hanger behind the pivot (Nov 15; was 2), 7 x M3 x 30 and the lug's M3 x 50 up through the separate lug and the beam into the deck. One M3 x 40 down through each tower keeps it when the pod is out |
| Plungers (`tools/plunger.py`, `KIND`) | **Nov 20 (Fernando: "regenerate them for a M4 screw, no sleeve"): the M4 set.** From the pad up: an **M4 x 45 button head** (ISO 7380, 7.6 x 2.2; the shortest that reaches, his longest is 50) dome down **straight on the pad** (no cap: a cup round the 7.6 head would be over Ø8.3 and could not enter the bores at bump), a **DIN 433 small M4 washer** (Ø8.0 x 0.5: the spring seat; it enters the Ø8.3 bore at bump, 0.15 round it, where a DIN 125 Ø9 would not), the **bare M4** up through the springs (0.125 round it in their 4.25 ID) and the tower's **guide Ø4.3 x 16 long** (Nov 20, Fernando; cleaned with a 4.3 drill if it prints under: 0.3 clearance, 1.1° over its 16 mm), two DIN 125 M4 washers and the M4 nyloc 1.5 over the tower's top (the tip 1.45 past it). No printed plunger parts. The M3 set (Nov 18-20: a PETG cap, an M3 button head, a printed Ø4.0 sleeve) stays in `plunger.py` (`KIND = 'M3'`); it replaced the M4 because the M4 tilted in its Ø4.4 guide and its head ground the pad (by hand, Nov 18) |
| Springs | **Nov 20 (Fernando): 7.85 OD x 4.25 ID x 20.2 free, solid at 12.0 (measured); one spring per bore, two bores per tower** ("double bore per tower but assume we will only use one spring per bore, so shorter towers"); **Ø8.3 bores** (0.45 round the spring; were Ø8.8); coil count ASSUMED. **Rate 7.6 N/mm ESTIMATED (Nov 21):** they match a JIS yellow 8 x 20 die spring (Century DJ-8X20YCS 7.62, Raymond ASF 8x20 0.78 kgf/mm). At the wheel: 3.3 N/mm at droop rising to 6.3 at bump, 2.4 N preload, the wheel 3-4 mm above droop at 8-9.6 kg. The sim confirms the drawn arrangement over one per tower or two in series; the far spring binds at +16.1, so moving the bump stop gains ~1 mm ([sim/results/springs_v16](../../simulation/v11%20sil/studies/results/springs_v16/README.md)). **The towers are set by the spring** (`pod.Z_CEIL`, from `dims.STACK_PRELOAD_AT_DROOP`): the far bore's spring just touches at full droop (0.1 compressed, the near one 0.5), 18.95 long at nominal, and keeps 0.52 off solid at bump (the near one 2.53): its 8.2 mm stroke against the far plunger's 7.58 of travel, so a spring longer than 20.2 or a seat printed high binds it at bump (measure a few). Spring ceiling z 45.65, **guide 16 long** (Fernando: "increase the length of the bushing for smoother M4 motion"; was 8), tower top 61.65 (pod), z 131.7 on the robot: 1.7 lower than Nov 19. The robot's weight settles each pod into its travel, where depends on the rate (VERIFY). Earlier on Nov 20: two springs per bore, 1.0 compressed at droop (an M4 x 60, the tip at the lidar's plane) or 1.0 off solid at bump (7.8 of preload: the fork likely sat on its droop stop); Nov 15's 5 mm stack preload bound the far pair at about +9. **Bump stop: the towers' overhang's underside** is the stop surface (the pad's top at bump) over the arm only (Nov 20: not under the base, which sits flat on the deck round its alignment boss), so the bores run down to it. Nov 19 (Fernando: so the spring doesn't catch the sharp edge): each bore's mouth in that underside is chamfered 45 deg (`pod_mid.BORE_MOUTH_CHAMFER` 1.0). The seat washer rises into its bore at bump (0.15 round it; 0.87 under the tower). **To do:** the kitchen-scale rate test, then the ride height |
| Motor leads | the XT30 faces up; the bundle is tied at a Ø4.6 hole through the motor plate (`pod_rx.HARNESS_HOLE`), then an 18 mm service loop up through the deck's opening |
| Comes out | downward: unplug the motor through the deck's opening, cut the plate's tie, take out the 4 long bolts, 4 hanger screws, 7 beam screws and the lug bolt from below |

Checks (`validation/pod_mid/checks.json`): no interference in droop / nominal / bump; hole audit clean (the long bolts graze the tower's
nut recesses by 0.15, by design); droop stop 0.89 mm at nominal; thread into the deck 12-15 mm. **Deck opening 2.0 mm round everything that
moves** (Nov 14 review; was 1.0: `pod_mid.CLR`, the wheel rule): 2.0 / 2.02 to the fork and the wheel's revolved envelope at nominal, 1.96 /
1.99 at bump. The hangers' and beam's tops now sit 96.7 % on the deck (100 % with the 1 mm opening).

## The deck (`tools/chassis_mid.py`)

| | |
| --- | --- |
| Deck | a 20 mm disc (z 80-100) in four pieces, one pod each, joined by dovetail half-laps (4 per seam, tabs 13 deep, 2 x M3 x 16 down into the tab). The seams cross at (6, -10): the spine fin runs along y 0 and no screw may straddle a seam. 1896 cm³ in all (v14's frame 1141). **Bed fit (Nov 16), the solids as exported, tabs included:** FL 236.0 x 251.6, RR 247.4 x 232.0, RL 235.0 x 239.0, FR 222.4 x 218.6, all inside the 252 mm limit (256 bed, 2 mm margin) without turning; FL has the least spare (3.7 mm at its best rotation) |
| Openings | everything of the pod above the deck's underside in every pose + 2.0 mm; robot Ø458 since Dec 1 (the bumper flush with the deck; v16 Ø465, v14 Ø450), the bumper's wall 7.2 mm outside the pods' swept moving plan |
| Accessory holes | zip-tie pairs and spare Ø2.8 M3 pilots, through, where the deck has room: **since Nov 18 (Fernando: more, for whatever gets mounted later) 217 pilots** (FL 50, RL 58, RR 66, FR 43; was 53; printed by Nov 30. The code now gives FL 49: the Nov 20 towers drop the pilot at (50, 62.5), which the printed FL deck has. The A2 pedestal's four screws use four of these) on the 15 mm lattice, its centre points (a 10.6 mm diagonal pitch) and then the pockets left, at least 10.6 mm apart within a piece (10.31 across a seam); 72 tie pairs (unchanged); plan `validation/chassis_mid/accessory_holes.png`. **None over the battery, its straps or the stand pads** (a screw from the top would reach the pack), the pods' seats, laps, marks or within 6.5 of a screw |
| Bumper | four 3 mm PLA quarters, z 40-80, outside flush with the deck's edge (Dec 1), shiplapped at the seams, 3 tabs each under the deck's rim (M3 x 16 up into the deck). Other strategies (not drawn): archive/cad v15 README "Bumper strategies" |
| Lidar pedestal | 31.7 mm on the deck (v14 69.7), the lidar at v14's height (scan plane z 163). **Nov 30 (Fernando: "the current mount doesn't fit the lidar"): redrawn for the RPLIDAR A2, fit to his STEP** (`components/lidar/RPLIDAR A2.STEP`, copied to `reference/parts/`): the A2's 4 x M3 threaded holes (Fernando; Ø2.5 tap drill in the STEP, 4 deep) are on a 41.72 mm square (r 29.5; the old top had r 26, a placeholder), its base Ø76; its lead leaves from a side edge of the base (Fernando), so the pedestal has no cable cut-outs. `fins.build_pedestal`: a 5 mm ring top flush with the Ø76 base, 4 x M3 x 8 up through it into the A2 (3 of its 4 mm), their heads in Ø7.2 lobes up the bore (in bosses at +-45 / +-135 deg) so the lidar is bolted on at the bench with a driver from below; a tube r 34 (bore r 30). **It fits the printed decks as they are** (Fernando, Nov 30: the first floor is printed; asymmetric, spread mounts allowed): four arms on its flange reach ears over accessory pilots the decks already have, FL (157.5, 22.5) r 43.7 at 31 deg, FR (165, -30) r 54.1 at -34, FL (82.5, 37.5) r 53 at 135, FR (85, -40) r 53.2 at -131 (`fins.PED_EARS`), 4 x M3 x 14 down into them from above (10 mm of thread; a straight Ø6 driver clears the A2 by 2.7 mm and the printed fins by 11). v15's four pilots on r 25.5 stay unused inside the bore. The deck and the fins are still generated from v15's pedestal (`deck_pedestal_pilots`, the r 37 keep-out, `v15_pedestal` in the height map), so they come out as printed. The front wheels' rollers rise through their deck openings just outside r 38 at +-55..75 deg, which set the tube's radius: 3.43 mm to them over 15 fork angles (3.86 at the checks' poses; 5.26 before), 6 mm to the spine, 18.5 to the printed side fins. Prints on its flange, 42 cm³, 95.5 x 90.5 on the bed. Not printed or fitted yet |
| Heights | tower tops z 131.7 (Nov 20: one spring per bore, a 16 mm guide); a wheel at bump 155; scan plane 163; second floor 176.5; nothing of the base below z 80 but the bumper (40), the battery's straps (35.5 with the HRB pack) and the pods themselves (31) |

Checks (`validation/chassis_mid/checks.json`): every piece one valid solid; every pod screw on its own piece >= 6.5 mm from an edge; the
fins, pedestal, bumper, battery and its clips against the four pods in every pose: no overlap, nearest 2.3 mm (the bumper's tabs to the pods'
static parts).

## The fins (`tools/fins.py`), redesigned Nov 14

v14's fins were patched onto the deck: shortened, front fins on M3 x 90 bolts longer than any M3 on hand, the side fins' columns standing
on a pod column that v15 does not have. They are redrawn as one rule in `tools/fins.py`:

- **Kept, so the second floor does not change:** the five rays from the lidar's axis (spine 180°, sides ±136.7°, fronts ±36°), each fin's
  top extent and flange under the floor, the floor's screw points, and in the scan band only a web that is a wedge as wide as its own shadow.
- **Generated:** each fin's lower edge comes from a height map of everything that stands on the deck. That map covers the pods in five poses
  (droop to bump, with the wheel's revolved envelope), plungers and springs, towers and their bolts, the pedestal, the lidar and the battery
  straps over the deck. The edge keeps 3 mm off moving parts and 2 mm off static ones, rounded R3. Where the deck is solid and free, the fin
  stands on it (a foot); long feet get lightening arches.
- **Fixed from below:** every foot gets M3 x 25 pan heads up through the deck (counterbored) into Ø2.8 pilots along the fin's print axis,
  placed off the seams, other screws, strap slots and stand pads. Over the battery is allowed: the heads sit recessed. No long bolts, no studs.

| Fin | Feet (u, mm from the lidar) | Screws | Lower edge | Volume |
| --- | --- | --- | --- | --- |
| spine | 87-130, 165-182, 242-259, 319-335 (2 arches) | 4 | 100-104 (the straps) | 222 cm³ |
| side L / R | 153-178, 203-237 | 2 each | up to 124: its nose (u 78-153, under the arm riser's corner) arches over the front pod and cantilevers from the first foot as a ~50 mm-deep plate | 102 cm³ each |
| front L / R | 85-108 | 1 each, + one floor screw at v14's long bolt's place | 100 | 16 cm³ each |

Lidar: **20.9° blind in all, as v14** (spine 5.3°, sides 3.7°, fronts 4.1°: `validation/chassis_mid/lidar_shadows.json`, which the harness
now reads). The spine's web starts at u 54.3 (v14's nose cove). Change the pods, the deck or what stands on it and the fins follow on the next
build.

## The battery, under the deck

Fernando (Nov 14): "move it down there". **Since Nov 16 the pack is the HRB 6S 3300 mAh** (136 x 46 x 43, 558 g; Fernando's baseline,
[components/battery](../../components/battery/README.md)); it was the OVONIC 6S 5200 (157 x 47 x 46, 706 g). It hangs under the deck's
centre, along x, x -56.5..79.5 (the OVONIC's centre, so the straps keep their slots), its 43 mm side vertical, its top against the deck's
underside (z 37-80). Under the deck the pods leave a corridor 55 mm wide from x -135 to +135, 3 mm off every pod
part in every pose. In the CAD the pack's zone keeps 9.7 mm in plan from the pods.

- **Held:** four printed corner clips (L walls 30 tall, an M3 x 10 up through each tab into the deck) locate it; two straps at its quarter
  points go round it and over the deck's top through slots right beside it.
- **Leads:** the XT90 end faces the rear (the HRB's connector is VERIFY; XT90 ASSUMED): the mated pair lies under the deck behind the pack
  (x -118..-72, unchanged, so the pigtail is drawn 15 mm longer). The board's 12 AWG lead goes up
  through a Ø12 hole (-128, -17), beside the spine, 8 mm from the nearest opening; from there it is routed to the power board (harness `BAT_PB`).
  The balance lead's XH7 stays tucked against the pack's front end.
- **Out:** robot on its stand, unplug the XT90 under the deck, open the straps, the pack drops out (the pods' way).
- **Centre of gravity:** the pack's centre comes down 146.5 mm (v14: on the second floor), about 10 mm off the robot's CG at 10 kg (est).
- The second floor's battery tray is gone; its place under the bin deck is free.

**Can the computer move down too?** It fits: the BMAX B8A Pro (126 x 112 x 52 plus 12 mm of plugs) clears every pod and tower by 3 mm on
the deck's top at the centre, its top at z 155, under the scan plane (`computer_on_the_deck` in the checks). **Not moved yet**, because it
costs:
- the spine fin runs through exactly that spot (it would have to bridge over the computer: only its web and flange, z 158-176.5);
- the computer's five leads would have to rise to the second floor through a fin's shadow (a new slot beside the spine, or the side slots);
- the bin deck, which exists to hold the computer down, could then come down to the floor, which moves the bin and the face (the e-stop left the deck on Nov 18).

Worth it for the CG (430 g down ~110 mm) and a lower bin, if you want that round.

## Service stand

Four pads on the deck's underside, one per side (x, y): (197, 17), (-21, 197), (-197, 17), (-21, -197). Each is a solid Ø24 area with a
**Ø8.4 hole through the deck** for an Ø8 peg (through: cad/solidworks.md 18, every hole through its part). They are placed where nothing hangs or drops: 5 mm off every pod's drop-out column and off the battery's
zone, the bumper's tabs and the seams. No pocket, accessory hole or fin screw goes near them.

**Stand height:** a pod's dropping part is 140 mm tall at droop. To lower it onto the bench and slide it out radially under the bumper (z 40)
between two pegs, the stand holds the pads **185 mm over the bench** (the robot's floor 105 mm up). The battery comes out the same way.
`validation/chassis_mid/checks.json` "stand".

**Service checks (`tools/service.py`, `validation/service/service.json`)** (they replace v14's `screw_access.py` and `pod_service.py`). **Not rerun in v16** (Nov 19: Fernando checks screw access visually; `regen_all.sh` skips it); the results below are v15's:
- **Drop out:** each pod's dropping part (at droop) and the battery pack lowered straight down: all five clear. The checked items that stay
  are the towers, plungers and springs; the screws that come out first are left out.
- **Driver access:** a straight Ø6 driver 100 mm out from each of the 224 screw heads: 109 meet something on the way (Nov 17, on the 13 mm
  tabs and the HRB pack; was 103; v14: 66 of 164). Most
  are the second floor's order of work (parts fitted later), as in v14. The base's and pods' cases are orders of work too:

| Screws | Blocked by | Means |
| --- | --- | --- |
| each pod's up-screws, long tower bolts, lug bolt (60) | nothing | a pod comes out from below with everything else in place |
| the beams' two front screws (8) | the fork's bar, 15 mm | known (round c): drop them in before the fork, drive with an L-key |
| the outer pivot screws (4) | the bumper, 5 mm | they stay in the dropped pod; serviced on the bench |
| the towers' hold-down screws (8) | the second floor, 60 mm | a stubby driver (the towers stay when a pod drops) |
| four side-fin feet (two per rear pod) | the rear pods' beam and lug | drop that pod first to take a side fin off |
| four spine feet | the battery | take the battery out first |
| deck laps and keys under the second floor (33 of 34) | the floor, the spine, the computer, a deck post (lap 9 under `post_deck_1`), the D435 | the deck goes together before the posts, fins and floor |

## Arm, camera and lidar re-checks

Re-run on the v15 robot (Nov 14 review, item 5): `arm_sweep.py`, `d435_riser.py`, `upper.py` check, all against `world.py`.

| Check | v14 | v15 |
| --- | --- | --- |
| SO-101 swept through every planned move (official meshes), nearest | 7.5 mm (the floor grasp 0.26 m ahead, to the bumper) | **0.5 mm**: the same grasp's gripper passes the front bumper (bumper_FR) |
| ... every other move | 18.6 mm (riser adapter) | 18.6 mm |
| Floor grasps that cannot be planned | 4 (out of reach at 0.36 m, y ±0.12) | the same 4, with either keep-out ring |
| D435 (on the riser): arm, lidar, bumper, fields, floor view | 11-18 mm from the arm; floor seen from 0.31 m | the same: 11.0 / 13.3 / 17.8 mm from the arm, 15.1 mm over the scan plane, r 209 inside the bumper (r 232.5), nothing in its depth or RGB fields, floor from 311.5 mm |
| Upper robot against the base (deck, fins, pedestal, bumper, battery, towers) | - | no overlap |
| Lidar blind angle | 20.9° | 20.9° |

**The floor grasp.** v15's bumper is 7.35 mm further out than v14's (r 232.5 vs 225.15), and the gripper's way down to the nearest floor
target (0.26 m ahead, on the centreline) passes just outside it. That costs 7 of v14's 7.5 mm of margin. Two ways back (your call):
1. pull the bumper back to v14's radius across the front ±30° (the deck's rim to about r 222 there: the front wheels are far inside that
   sector, the front fins' feet near it), or
2. move the nearest floor grasp out to about 0.27 m (an arm config change: `omni_arm`, the sim's pick).

**The robot's keep-out ring.** `ros/src/omni_arm/omni_arm/config/robot_arm.json` keeps the arm out of a ring r 0.19-0.235 only up to
z 0.085 (v14's bumper top 90, frame top 62); v15's deck rim stands at r 0.229 up to z 0.100. Here the sweep was planned both ways
(`arm_sweep.json` with v15's ring, `arm_sweep_robot_ring.json` with the robot's): the same moves, the same clearances. No planned move uses
that gap. Raise the robot ring's z1 to 0.100 anyway (the mid deck's rim; open item).

## Electrics and harness (Nov 18, Fernando: power down)

`tools/electrical.py` (every block, its cradle and its ports, both floors), `tools/harness.py` (ports, connections, the leads drawn),
`tools/harness_route.py` (routes), `tools/harness_table.py` (the table below), `tools/electrical_step.py` (the review STEP). Proposal: nothing
bought or wired; block sizes ASSUMED unless noted, port layouts per block class (VERIFY on the parts).

**Rules kept:** the deck, the pods and the fins are not modified (Fernando): every first-floor cradle screws into the deck's own accessory
M3 pilots (`chassis_mid.accessory_holes`, now also returning their positions). Nothing on the first floor over z 148 (the lidar's band; the
drive leads hop over the towers at up to z 150.5, their top 154.5, under the band rule z 163 +- (3 + r)). Every lead that changes floor
climbs a slot in a side fin's shadow.

**Where the deck has room:** a 1 mm map of the deck's top (the pods in every pose, towers, straps, fins + 2, openings: the fins' own height
map) holds exactly two converter-sized blocks, one in each side lens outside the side fins (around (22, +-182)), and small blocks in the
wedges by the spine. The 19 V module (74 x 74, with ears 92) fits nowhere on the deck, so it stays on the second floor.

| Block | Where | Size (mm), source | Held by |
| --- | --- | --- | --- |
| 12 V 8 A converter (the arm) | floor 1, left lens (22, 184) | 64 x 57 x 22 + ears (comparable 96 W units, VERIFY) | cradle: deck accessory pilots under it; its ears into the cradle |
| 5 V 5 A converter (face, hub) | floor 1, right lens (22, -184) | 66 x 60 x 22 + ears (comparable 25 W units, VERIFY) | as above |
| anti-spark switch (the main button's) | floor 1, right wedge (-68, -40) | 50 x 25 x 15 (ASSUMED) | cradle, deck pilots |
| distribution block + INA226 | floor 1, right wedge (0, -62) | 70 x 30 x 16: 7 XT30 out on top, CAN junction and pack sense on its side, the INA226 (2 mOhm shunt, 41 A) standing on it | cradle, deck pilots |
| 19 V 10 A converter (the computer) | floor 2, right (0, -165) | 74 x 74 x 32 + ears (ASSUMED) | cradle on outside tabs, new floor pilots |
| INA3221 (12 V, 19 V, 5 V) | floor 2 (-105, -100) | 32 x 25 x 8 | cradle, floor pilots |
| computer (GMKtec M5 Ultra, Dec 3; was the BMAX B8A Pro) | floor 2, under the bin (-70, 0), front panel to the arm | 127 x 128.8 x 47.8 | its four clips |
| carrier (pcb/v1, KiCad STEP + the Teensy 4.1 and CAN models from `electronics/`) | floor 2, beside the arm riser: board x 26..128, y -122..-60 (Nov 18: 4 mm back, so the top-left corner screw clears the side fin's flange) | 102 x 62 (Nov 18: M3 holes at the corners, 3.5 in), 6 mm standoffs, plugs up | one M3 x 18 per corner through the board, its standoff and the tray into a floor pilot |
| USB hub | floor 2, left (-40, 120) | 90 x 28 x 14 (ASSUMED) | cradle, floor pilots |
| ELRS receiver (HPXGRC 2.4 GHz, `components/radio receiver`) | **on the carrier** (Nov 18, Fernando): plugged into J5 (1x4 female socket) on a male header, flat along the board's top edge 11 mm up; the 40 mm T antenna drawn upright from its U.FL (top at z ~246, robot (96.5, -62)) | 20 x 11 (vendor) | J5; in the carrier's KiCad STEP (`pcb/v1/tools/elrs_model.py`); no cradle, no lead |
| main button (= e-stop, latching) | floor 2's rear rim, face at x -204, y -45, facing back (-x); the bin deck's e-stop pod is gone | Fernando's `Switch.SLDPRT` (`reference/electronics/switch.step`): round snap-in rocker, Ø20.2 hole, Ø23 bezel, 4.8 mm tabs | `housing_switch`, 4 M3 x 10 into new pilots |

**Cradles (Nov 18, after the second floor's check):** each block sits in a printed tray with 7 mm walls. The converters' trays have a
7.5 mm floor: their ear screws (M3 x 10 through the 3 mm ear) get 7 mm of thread and end 0.5 mm over the deck or floor (a 2.5 mm floor
gave 3 mm). The other first-floor trays have a 5 mm floor. First-floor trays screw into the deck's accessory pilots under them (M3 x 12),
with the heads in 7 x 3 counterbores under the device (the converters 3 each, the distribution block 2, on the denser Nov 18 pilots). The
anti-spark switch's tray, beside the battery's keep-out, still finds only one pilot. A tray with fewer than two screws gets a 5 mm pad out to the nearest deck tie pair outside
its walls (`electrical._tie_pad`; the anti-spark's: the pair at (-105, -25), next to the battery lead's +L end). The pad has the same two
slots, and a zip tie goes down one slot through pad and deck, under the deck's bridge, up the other and over the pad. One screw + one tie
stop it turning. The tie isn't modelled. Second-floor trays screw down through
3 mm tabs outside their walls into new floor pilots (M3 x 10). These screws stay off the floor's seams, the fins' flanges, the slots, the
lidar, the grid pilots and the computer. The carrier's tray clears the two side-fin floor screws under it. Raising the converters
(+5.0 mm) and the other first-floor blocks (+2.5 mm) moved their ports, so the leads are re-routed.

**Battery path (floor 1 only):** the deck's lead hole (-128, -17) -> anti-spark switch -> 30 A fuse (inline) -> INA226 -> distribution
block -> the four drives (their own leads, no fuses), the 12 V and 5 V converters, and the 19 V converter's feed up slot R. No battery or
drive lead leaves the first floor.

**USB:** front USB-A 3: the D435 and the Teensy; front USB-C: the hub (the servo bus adapter and spares); rear USB-A 2: the mic and the
lidar's adapter; rear HDMI: the face; rear DC: 19 V from the INA3221.

**Lidar-plane crossings: 6, all inside the side fins' shadows** (was 6 thick ones: the battery's and four drive bundles): slot R the 19 V
feed, the 5 V output, one 8-wire signal lead (CAN, pack sense, the INA226's I2C) and the lidar's own lead; slot L the 12 V output and the
main button's two wires. The leads' table (from where, to where, through where, length) is `validation/harness/harness_table.md`.

**Main button (Nov 18, Fernando):** his `Switch.SLDPRT`, a round snap-in rocker (latching), is the main button and so the e-stop. It
sits on the second floor's rear rim, facing straight back at z 200: the panel's face at x -204, centred at y -45 (right of the rear seam's
lip and screws, behind the computer; Fernando moved it here from the left rim for less intrusive access). The bin deck's rear edge
(x -200) is 23 mm over the rocker's top, the rocker's centre about 3 mm inside the floor's Ø436 edge. The rocker tilts up and down.
`housing_switch` is a 4 mm panel (2.5 mm at the Ø20.2 hole, with a notch for the body's key) on a 3 mm base with two webs, drawn in its
own frame and turned into place (`upper.SWITCH`: `at`, `out`). It is open at the back for the leads and held by four M3 x 10 into new
floor pilots at (-191, -35), (-191, -55), (-164, -35) and (-164, -55). Put the outer two screws in before snapping the switch in,
because they sit under its body. It prints on the panel's face, so
the hole is round. The BUTTON lead starts at two 4.8 mm insulated receptacles (ASSUMED size). Which two tabs the rocker closes is VERIFY.
The modelled snap fingers are undeflected, so they overlap the panel by design; the check reports this under `intended_fits_mm3`.

## Filament colours (baselined Nov 16, Fernando)

Five filaments, one source: `tools/palette.py` (every colour function asks it first; bought parts keep realistic colours, fasteners and
bearings stay magenta). It replaces the Nov 13 three-colour scheme (archive/cad v14); chosen from renders of the robot in many combinations.

| Filament | Hex | Where |
| --- | --- | --- |
| **Jade White** | `#ffffff` | the deck (four pieces and its key), second floor, bin deck, the SO-101's printed links, face frame / crown / speaker cover, brackets, posts, spacers, battery clips, roller cores and sleeves |
| **Dark Gray** (PLA) | `#545454` | the suspension (fork halves, hangers, beam with pin and lug, towers, rings, 6804 retainer), the five fins and (Dec 8, Fernando) the main switch's housing |
| **Orange** | `#ff6a13` | bumper quarters, bin, lidar pedestal, arm riser with the D435 cradle |
| **Black** | `#151515` (swatch `#000000`: shows no shading) | wheel hubs, wheel cartridges (cup and cap) |
| **TPU gray** | `#8e9089` | roller treads (a little darker than Silver `#a6a9aa`, which was the first pick) |

The arm stays white so the colour vision (`omni_arm/color_vision.py`, saturated hues) sees nothing of it; the orange riser is inside its 0.25 m mask.

**The first floor** (the deck and what bolts to it; 19 printed parts):

| Part | Qty | cm³ each | Filament | Seen assembled |
| --- | --- | --- | --- | --- |
| `deck_FL` / `FR` / `RL` / `RR` | 4 | 386-520 | Jade White | yes, the largest surface |
| `deck_key` | 1 | 4.7 | Jade White | small, on the deck's top |
| `bumper_FL` / `FR` / `RL` / `RR` | 4 | 47 | Orange | yes |
| `pedestal` | 1 | 54 | Orange | yes, under the lidar |
| the fins: `support_spine`, `support_side_L` / `R`, `support_front_L` / `R` | 5 | 225, 98 (x2), 16 (x2) | Dark Gray | yes |
| `bracket_battery_clip_0..3` | 4 | 2.8 | any colour | no: from below only |

**One pod** (x4 for the robot; the pod's parts are the same in both hands):

| Part | Qty | cm³ each | Filament | Seen assembled |
| --- | --- | --- | --- | --- |
| `pod_fork_outer`, `pod_fork_inner` | 1 + 1 | 72.5, 69.8 | Dark Gray | partly |
| `rx_tower_outer`, `rx_tower_inner` | 1 + 1 | 24.1 | Dark Gray | yes, they stand up through the deck |
| `rx_beam` | 1 | 52.3 | Dark Gray | glimpsed; from below |
| `rx_hanger_outer` | 1 | 17.5 | Dark Gray | glimpsed; from below |
| `rx_lug` | 1 | 6.3 | Dark Gray | glimpsed; from below |
| `wheel_hub` | 1 | 209 | Black | yes |
| `wheel_cartridge_cap` | 1 | 6.5 | Black | yes |
| `roller_core` | 12 | 15.1 | Jade White | yes, the ends between the treads |
| `roller_tread` | 12 | 15.5 | TPU gray | yes |
| `rx_hanger_inner`, `rx_ring_inner`, `rx_ring_outer`, `rx_pin`, `pod_retainer`, `wheel_cartridge` (the cup), `roller_sleeve` | 1, 1, 1, 1, 1, 1, 12 | 17.5, 2.0, 2.0, 0.4, 1.9, 5.1, 1.8 | **any colour** (spare filament) | no |

Solid volume for the base and four pods: Jade White 2,626 cm³ (decks 1,898, cores 723, key 5), Dark Gray 1,492 (fins 452, forks 569, towers 192,
beams 209, outer hangers 70; the lugs add 25), Orange 244, Black 862, TPU gray 742; about 215 cm³ of parts (clips, inner hangers, rings, pins, retainers,
cartridge cups, roller sleeves) can be any filament. Infill and walls make the real amounts smaller.

How "seen assembled" was measured: segmentation renders of the robot (SO-101 stowed, pods nominal), counting each part's visible pixels at 1200 x 900,
from 12 azimuths x 4 elevations around it and 24 close-ups of each pod, floor on; then with the floor removed to see what only shows from below.
Not seen = under 300 px in any outside view (clips 212, cups 20, sleeves 234, inner hanger 48, rings 28 / 246, pin 144, retainer 0; from below only the
clips, inner hangers and rings show to any extent). Glimpsed = 700-1,600 px (lug 767, outer hanger 1,234, beam 1,565). Open: the swatch shades on a real print.

**Print files:** `print_files/First floor/` (made by `tools/print_files.py`) holds the first floor's and the four pods' print STEPs sorted into
`White/`, `Gray/`, `Orange/`, `Black/`, `TPU gray/` and `Agnostic/` (the parts nobody sees), one folder per part type with every pod's file in it,
and `Print tracker.xlsx` for what is printed and what is left (per pod; by colour). The wheel hub and the droop lug are the only parts that come
in two hands (pods 1 FL and 4 RR are mirrored); the bumper is left out for now (`--bumper`).

## SolidWorks assembly

Open `solidworks/V16_robot.SLDASM`: a viewing assembly of imported STEP bodies, not native features (cad/solidworks.md 17), all inside v16:
- every fastener and bearing in magenta;
- the electronics, the RPLIDAR A2 (Nov 30: Fernando's STEP, imported as `V16_rplidar`; it was the A2-size RPLIDAR.SLDPRT, now unused in `reference/parts/`; rebuilt Nov 30 for the first A2 pedestal; the pedestal on the printed decks' pilots is not in SolidWorks yet), the D435 and its see-through fields of view, the SO-101 at stow;
- the battery group (pack, clips, straps) under the deck;
- the four pods, flexible. **Each spring plunger is its own rigid sub-assembly `V16_spring_plunger_<k>` of its seven parts** (Nov 19,
  Fernando: "split it into its actual parts so I can inspect each one"; since Nov 20 the M4 set, re-imported Nov 20 (motion test not rerun): the M4 x 45 screw, the
  seat washer, two top washers and the nyloc, magenta; the M3 set added the PETG cap, yellow, and the sleeve, cyan). The shaft is concentric in
  its tower's guide and the dome (the M4 head's R4.38; the M3 cap's R8)
  tangent to its arm's pad; the coil springs (green) stand in the static sub-assembly at nominal.

Built by `tools/sw_robot_parts.py` (part STEPs + `manifest.json`), then `tools/sw_robot.py`'s stages (`./regen_all.sh sw`).

![iso](validation/robot/solidworks_robot_iso_close.png) ![right](validation/robot/solidworks_robot_right_close.png)

| Check (`validation/solidworks/`) | What it checks |
| --- | --- |
| Motion (`motion_test.json`), both hands | the axle and every plunger lift against build123d at droop / nominal / bump; dragged past either end, the travel limit holds; no mate errors |
| Paths (`paths.json`) | every component file inside v16 |
| Interference without the harness (`interference_base.json`) | part / part findings and fasteners past their thread (press fits, spigots, thread-formed screws, vendor models' insides and the D435's fields of view listed by design) |
| Each harness lead alone against the whole robot (`interference_harness.json`) | findings per lead |

STEPs (`step_export/`): `robot_assembly.step` (every printed part plus every fastener and bearing in magenta, each plunger's parts and the
coil springs; re-imported in `validation/robot/robot_step.json`), `chassis_mid/` (each printed base part, and `v16_mid_base_assembly.step`
with the pods and all hardware), `pod_mid/` (with the M3 set, the plunger's cap and sleeve in print orientation), `plunger/` (the plungers and towers at
droop / nominal / bump), `wheel_motor/`, `upper/`, `harness/`, `electrical/`, `coupon_627/`, `coupon_687/`, `coupon_dovetail/`.

## Open items

- **Nov 30, the first floor is printed** (decks, suspensions, pods, fins; Fernando): keep mechanical changes to it to a minimum. Against the committed STEPs it was printed from, the regenerated first floor is identical (0.000 mm³ either way) except for:
  - **The FL deck:** the code no longer cuts the pilot at (50, 62.5). This comes from the Nov 20 towers, whose STEPs were committed without regenerating the first floor.
  - **The two side fins:** the code makes them up to 1.6 mm lower over the front towers (`edge_max_z` 133.7, printed 135.3).
  The printed side fins clear the current pods by 5.01 mm in all five poses (the regenerated ones 5.00).
- **Nov 30, the A2 pedestal (on the printed decks' existing pilots):** the base, its checks, the robot STEP and the print files are regenerated. The SolidWorks assembly was rebuilt for the first A2 pedestal (ears at ±30 / ±150 deg) and **not yet for this one**. **Not rerun:** SolidWorks interference (`interference_base`) and the D435 / arm checks (delete `validation/d435/view_world.npz` first). The harness's lidar port is unchanged (the base's right rear, z 136): which side edge the A2's lead leaves from is VERIFY.
- **Nov 20: the towers now give the full travel** (above; they were binding at about +9 mm). The SolidWorks assembly has them (Nov 20; `./quick.sh pod sw`, now with the plunger stage; its motion test not rerun). At bump the plungers' nuts reach robot z 146.2 and the M4's tip 147.6.
- **The M4 plunger (Nov 20), to verify on prints:** the M4 sliding in the Ø4.3 guide (the Nov 18 M4 tilted in a
  Ø4.4 guide and its head ground the pad: the reason for the M3 cap and sleeve, now dropped; smoothing ideas: dry PTFE lube, PTFE tape over
  the guided length, polished crests, a 4 mm ID oilite bushing in the tower), the DIN 433 Ø8 seat washer in the Ø8.3 bore at bump.
- **Nov 18: the D435's drawn lead crosses the carrier's top edge** 3-8 mm over the board (its XH row and the ELRS receiver): raise the lead
  over it or move the carrier toward -y. The ELRS antenna next to the arm's base: rerun the arm sweep after the STEP review. The receiver's
  pad pitch (2.54 assumed, the pictures read 2.3-2.45) is VERIFY before the carrier is ordered (pcb/v1 README).
- **The arm's nearest floor grasp passes 0.5 mm from the front bumper** (v14 7.5): pull the front bumper back to r 225, or grasp from 0.27 m (above).
- **Deck openings: 2.0 mm, as asked**, against the general 3 mm rule for the chassis to moving parts (cad/solidworks.md 18); 1.96 mm at bump.
- **The spring rate** (kitchen-scale test), then the ride height (two springs in series per bore since Nov 15; preload set by the towers since Nov 20).
- **Nov 15:** the wheel is now located axially at both ends (VERIFY no binding); the hangers need a 6 mm support block under their rear part
  as printed; the SolidWorks assembly was rebuilt for it on Nov 16; the deck's stiffness (proposals: blind pockets, a centre cross plate, a
  continuous bumper clamp ring, more / deeper laps) is not analysed.
- **The computer onto the deck** (it fits; the spine, bin deck and leads follow: above). Not done.
- **The bumper** (strategy B recommended, not drawn).
- **The arm's keep-out ring** in `ros/src/omni_arm/omni_arm/config/robot_arm.json` to z1 0.100 (the mid deck's rim).
- **Sim and Nav2** follow the mid deck: robot radius 0.2325 (Ø465), the battery's new place (mass and CG).
- **Harness:** the motor bundles' 18 mm service loops are drawn tighter than their R16 (slack when built); BAT_PB is 583 mm through the left slot.
- **Printing, as checked** (`validation/chassis_mid/checks.json` "printed"): the upper deck pieces' lap sockets roof over as bridges (RL, FR:
  about 1.6k mm² each, as v14's frame); the spine (286 x 16) fits the bed only across its diagonal; the pedestal's top plate has a 45° cone
  under it since this round.
- **Inherited from v14's upper floor:** the power stack's four corner screws are M3 x 80, longer than the longest M3 on hand (50).
- Nominal CAD: nothing printed, load-tested or wired.
