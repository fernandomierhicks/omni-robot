# The touch target (Dec 8)

This is one white PLA print that lies on the floor in front of the arm. The D435 measures it (its tags in the colour,
its flat tops in the depth), and the arm touches it (the fixed fingertip seated in a cone socket on each of four posts). Camera
and arm are then tied to the same physical object, with no model of either in between. The procedure and the solver
are in the arm README's "Short picks, and the calibration scheme (Dec 8)" section (`pen.py target`, `target_cal.py`).

    C:/Users/ferna/.venvs/omni-robot-sim/Scripts/python.exe cal_target.py      # build, check, write out/

## What it is

The target's frame: the plate's bottom face, centred; x points away from the camera when it lies in front of the arm,
y left, z up.

| Part | Where (mm) | Purpose |
| --- | --- | --- |
| Plate 170 × 120 × 5 | the base | its top is the depth's 5 mm level; its bottom is the floor the arm finds |
| Post P20, 26 × 26 | x −66, y +36, top z 20 | near the camera, but to the side, so it hides no tag (straight in front, it hid a third of tag 103 from the pen camera) |
| Post P35 | x +66, y +36, top z 35 | far side |
| Post P50 | x +66, y −36, top z 50 | far side |
| Post P15 (Dec 8) | x −66, y −36, top z 15 | the lowest apex (7 mm up), nearest the grasps' height. Not lower: the moving jaw, 0–20° open, hangs beside a seated finger only 0.1–2 mm above the apex (its mesh), so an apex under ~6 mm would put it on the plate |
| Cone socket in each post | 90°, 16 mm across, apex 8 mm down | the fixed fingertip, straight down, sits on its wall 2–3.4 mm above the apex; it centres itself |
| Tags 103, 101, 102 (tag36h11, 30 mm) | (−25, 0), (20, +30), (20, −30) on the plate's top | the colour's pose of the target |
| Engraved labels (0.4 mm) | | CAMERA on the near edge, each post's height, each tag's id |

The seat point, the place in the gripper's frame that sits on the apex, comes from the official finger mesh
(`../tag_cube/reference/wrist_roll_follower_so101_v1.stl`): S_G = (−10.2, −0.2, −106.2) mm. A finger tilted t°
off vertical moves it by about 2 mm × sin t, so 0.35 mm at 10°. `pen.py target` flags tilts over 12°.

## Print and set up

- **Print:** white PLA (the depth sees white best), the plate's bottom on the bed, no supports. The sockets open
  upward with 45° walls, and the bed edge has a 0.4 mm chamfer. The plate is 170 × 120 mm and weighs about 90–140 g.
  The checks in `out/check.json` (one valid solid, fits 252, no overhang) pass.
- **Tags:** use the spare set of ids 101–103 on the tag cube's sheet (`../tag_cube/out/tag_cube_tags.pdf`, printed at
  100%). The cube and the target are never in view together. Glue each tag into its recess with its top edge at the
  recess's notch, toward the CAMERA edge (`TAG_TOP` in `cal_target.py`). The printed target has them this way
  (Dec 8). The first drawing had them the other way, so the first look fitted the tags at 95 px; turned in the
  drawing, it fits at 0.55 px.
- **Outputs:**
  - `out/cal_target.step`
  - `out/cal_target.stl`, which the solver reads as the depth's model
  - `out/cal_target_geometry.json`: the sockets, the tags' poses and the seat point
  - `out/check.json`

## Where it goes

- **Pen:** its middle at x 0.34–0.36 m (base_link), turned up to ±25°. Every tag is in the colour frame there, and
  no post hides one. Every socket is in the arm's reach with the fingers down. At 0.38 one or two posts are out of
  reach, and at 0.40 two. At 0.32, tag 102 is partly out of frame when the target is turned.
- **Robot** (`robot_arm_cal.json`, the camera higher): tag 103 leaves the bottom of the frame nearer than x 0.42 m, but
  the arm reaches less far out than that. Not worked out yet. Options: look and touch from two base positions (the
  base can move), or tags placed farther out on the plate.
