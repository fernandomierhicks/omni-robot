# Temporary lidar + D435 + IMU mount (Dec 2 2026)

This is a temporary mount for the printed first floor. It holds the RPLIDAR A2, the robot's one RealSense D435 and the IMU
(GY-BNO08X). It is not part of the robot assembly. It replaces the first A2 pedestal (`../solidworks/step_parts/pedestal.step`), which
is fitted turned, on hand-drilled holes.

**The decks it is checked against are Fernando's.** Deck #1 (FL) is the Nov 17 print: the 15 mm grid of pilots only, copied to
`reference/deck_FL_nov17.step` from git b2b9d79. Deck #2 (FR) has the Nov 18 pilots (the v16 deck STEP). Every deck screw goes into a
pilot those decks have, with no new holes. The front fins are not fitted.

## Prints (orange, no supports)

| File | What | Print |
| --- | --- | --- |
| `base_tilt10.step` / `15` / `20` | The tube, the camera wall at that tilt, the IMU pad | as it stands (flange down), ~70 cm³ |
| `ring.step` | The A2's ring with three tabs | upside down (the ring face on the bed), 14 cm³ |

`assembly_tilt*.step` holds both prints with the A2, the D435, a USB-C plug, the IMU on its standoffs, the screws (magenta), the
decks and the fins.

## Hardware

- 11 x M3 x 12 pan, down into the deck:
  - inside the tube: (101.97, ±18.03) and (138.03, ±18.03), the old v15 pedestal pilots
  - beside the tube: (87.5, ±17.25)
  - (85, -40)
  - in front: (180, 15), (180, 30), (180, -30) and (220, -15)
- 4 x M3 x 8 pan: the A2 to the ring, from below.
- 3 x M3 x 10 pan: sideways through the ring's tabs into the tube, at +20, -20 and -160 deg. Use a short driver or a 2 mm L-key.
- 2 x M3 x 8 pan: the D435's two rear holes, through the wall, from behind with an L-key.
- IMU: 2 x M3 x 10 male-female standoffs screwed into the pad (7.5 mm pilots), and 2 x M3 screws through the board. The holes are
  20.2 mm apart, from Fernando's `components/imu/IMU BNO085.SLDPRT`, exported to `reference/imu_bno085.step`.

## Assembly order

1. At the bench, bolt the A2 to the ring (4 x M3 x 8 up through it).
2. Fit the base to the deck: all 11 screws from above, the camera off and the ring off.
3. Drop the ring and lidar onto the tube; the lidar screws' heads go into pockets in the tube's top. Fit the 3 sideways screws.
4. Fit the D435 on the wall, and the IMU on its standoffs.

## Checks (`checks_tilt*.json`, from `lidar_d435_mount.py --all`)

- **Parts:** one solid each, and both fit the bed.
- **Screws:** every deck screw is on one of his pilots, and a straight driver reaches each one in that order.
- **Clashes:** nothing overlaps the decks, the side fins, the spine, the lidar, the camera or the IMU.
- **Wheels:** clear of the pods' map (their tops + 3 mm, every pose; built here without the old pedestal, which had hidden the
  rollers next to the lidar). The base's foot is notched where the front wheels' rollers rise through their openings beside the
  tube. The ring's rim steps up 1 mm outside r 37.
- **Size and height:** everything stays inside the rim; the camera's glass corners are at r ~222 (rim 229). Outside the lidar's
  footprint, everything is under the scan plane: the base's top is z 142-144 and the camera's is z 147-148 (scan plane z 163).
- **Camera view:** neither field touches the deck, bumper or mount. The nearest floor seen beyond the rim:

  | Tilt | Depth | RGB |
  | --- | --- | --- |
  | 10° | 146 mm | 202 mm |
  | 15° | 119 mm | 163 mm |
  | 20° | 96 mm | 133 mm |

- **Lidar:** at the CAD place (x 120, y 0, scan plane z 163) and square to the robot. The as-built pedestal is turned, which likely
  causes the ~6 deg yaw in the Dec 1 recordings.

**Not checked:**

- **Uncovered underside:** about 600 mm² of the base's underside has no deck under it. That is mostly the deck's own tie slots and
  pilots, the FL/FR seam gap and a few mm at the IMU plate's rear corner.
- **Fit:** print strength and real fit.
- **D435 thread depth:** the depth of the D435's rear threads (VERIFY).
- **IMU board:** taken from his SLDPRT.

After fitting, re-run the lidar and IMU mounts in the console's Calibrate tab. The IMU is moved, and the board sits along robot x
with its pins toward the centreline.
