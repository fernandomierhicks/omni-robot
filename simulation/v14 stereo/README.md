# simulation/v14 stereo: a forward Arducam stereo pair and a D435 tilt (Dec 15 2026)

Fernando, Dec 15: add two *Arducam 120fps Monochrome Global Shutter USB Camera Modules (800P, 130°D M12 lens)* as a stereo
pair; see how easy an STS3215 tilt for the RealSense would be; simulate the tilt and "see how much better we can get to not
crash into things that the LiDAR cannot see"; simulate the pair's accuracy "from render images ... with all the noise that we
expect"; and answer **is the tilt servo worth it** and **are these cameras good enough for dense stereo in a house**.
Compute is not a constraint (a stronger computer comes later).

v14 is a layer on `v11 sil` (engine, home world, D435 noise) and `v13 final` (the baseline robot's params): no copy. The
CAD of the pair is `cad/v19` (`tools/stereo_mount.py`; the tilt study `tools/d435_tilt_study.py`).

## The answers (Dec 15)

**1. Is the D435 tilt worth it? Yes: it is the cheapest way to stop hitting what the lidar can't see, and the only sensor
that did it every time.** Six est hazards (sofa, coffee table, bed rail, floating console, a shoe, a plain wall), 0.5–2 m/s,
straight and 40° diagonal, the robot's own guard law and latencies:

| What the guard sees | Hits (of 48) | Note |
|---|---|---|
| lidar only (today) | 40 | only the wall stops it |
| + D435 fixed at 30° (today's mount) | 32 | its top ray is −0.5°: overhangs above ~0.19 m are invisible |
| + D435 at 25° | 8 | all eight on the coffee table (top's underside 0.36 m) |
| **+ D435 at 20°** | **0** | stops 2–12 cm off everything |
| + D435 at 10° / 0° | 0 / 0 | the same |
| + the Arducam pair (SGBM), D435 at 30° | 8 | all at the 40° heading: plain fabric seen obliquely gives no match |

But **the pick needs 30°**: it looks at the thing 0.165 m ahead of the D435 (x 0.363), and the depth image's nearest floor
straight ahead is 0.31 m at 30°, 0.36 m at 20° (the thing on the image's edge), 0.43 m at 10° (cad/v19
`validation/stereo/d435_tilt.json`). No fixed angle does both, so the tilt pays: **20° while driving, 30° to look and pick**
(only 10° of travel). Mechanics: cad/v19 README (a cradle pivoting at the camera's front-top edge, hard stops, a lock screw
for a servo-less install). Until it exists, a fixed 20° bracket would make the guard safe and cost the pick its view.

**2. Are the Arducams good enough for dense stereo in a house? Not as the guard's depth, and not as a D435 replacement.**
In the photographed home at 200 lux, with every noise source, matched at 640 × 400: **52 % of pixels within 3 cm with SGBM,
61 % with a learned matcher (RAFT), against the D435's 93 %** (its own active-IR noise model). Plain walls, fabrics and
furniture fronts are where it fails (fabric 25 %, wall 57 %, wood fronts 33 %; noise-free images reach only 64 %, so it is the
texture, not the sensor). Near obstacles (0.25–0.5 m), which the guard needs most, are found 30 % (SGBM) / 14 % (RAFT) of the
time: the wide 154 mm baseline loses a fifth to a third of the near view to the other camera's field. It did see what the
D435 at 30° can't (overhangs: 0 hits straight ahead) and covers more of the 5 cm voxels ahead than the 30° D435 (0.62 vs
0.43 within 1 m), so as a **second, wider look** it helps; it also makes a good **VIO pair** (global shutter, trigger,
design.md 4.15). What matters when it is used:
- **Trigger both cameras** from one line: free-running cameras halve the good share while turning (0.28 vs 0.51) and
  multiply the phantoms by five (0.25 vs 0.05).
- Match **binned 640 × 400** (full res is worse: 0.43); MJPEG q85 costs nothing (raw 0.53, q60 0.50).
- Light: day 0.55, room 0.52, lamp 0.48, dim 0.39. The D435's IR dots (the OV9281 has no IR-cut filter) add 7 points
  (0.59) where they land, which at 30° is only the floor near the robot.
- A dedicated stereo network (RAFT-Stereo, CREStereo, FoundationStereo) on the coming computer should beat RAFT-as-flow
  here; untested (no weights downloaded), so the 61 % is a floor.

## Files

| File | What |
|---|---|
| `pair.py` | The camera model (`ArducamConfig`), the pair's mount (`StereoMount`: v19's pose), the D435's tilt pose, the MuJoCo model with both cameras |
| `textures.py` | Photographed surfaces (Poly Haven CC0, downloaded to `C:/Users/ferna/omni_assets/polyhaven`, outside Dropbox) on the home's materials |
| `stereo.py` | The renderer + sensor chain (`PairRenderer`), the D435's dot projector seen by the mono cameras, the SGBM matcher, truth and error measures |
| `accuracy.py` | 40 free poses in the home's rooms: depth error, fill, obstacle-band detection, phantoms and 5 cm voxel coverage, per condition; `--dump` saves the pairs |
| `learned.py` / `learned_eval.py` | A learned matcher (torchvision RAFT, in the omni-detect venv) on the dumped pairs, scored beside SGBM on the same frames |
| `tune.py` | The SGBM parameter sweep |
| `hazards.py` | The drive guard against six hazards the lidar can't see, per sensor set, speed 0.5–2 m/s, heading 0° and 40° |
| `summary.py` | The tables below from `results/*.json` |

Run everything from this folder with the sim venv (`C:\Users\ferna\.venvs\omni-robot-sim\Scripts\python.exe`), except
`learned.py` (omni-detect venv). Logs in `results/logs/`.

## The camera as simulated (listing values; VERIFY on the boards)

- OV9281, 1280 × 800, 3 µm, mono, global shutter, no IR-cut filter; M12 lens 130° D / 110° H / 90° V.
- UVC over USB 2.0: MJPG up to 120 fps at 1280 × 800; uncompressed YUY2 only 10 fps. External-trigger pads (F/G) on the board.
- Board 38 × 38, holes on a 34 mm square (M2 assumed).
- **Rectified pinhole pair** rendered directly: f = 600 px at 1280 × 800 (93.7° × 67.4°; the lens's edges are cropped by
  rectification), matched at **640 × 400 binned 2 × 2** (f 300 px). Binned matching beat full-res matching in every test.
- Sensor chain per pixel (est): 0.7 px blur, 30 % corner vignetting, full well scaled to the scene light (`LIGHT`: day /
  room / lamp / dim ≈ 800 / 200 / 60 / 20 lux at 4 ms), shot + 4 e⁻ read noise, auto-gain on the mean, 10-bit ADC, gamma,
  MJPEG q85 round trip, 2 × 2 binning. "free" = two free-running cameras (right exposure up to half a frame late);
  "drive" / "turn" = 1 m/s / 1 rad/s during a 4 ms exposure.
- The world: v11's home, its main materials replaced with photographed surfaces (wood floor, carpet, plaster, wood, fabrics).
  High-pass contrast at 2.5 mm/px: floor 6 %, carpet 20 %, wood 15–21 %, **plaster walls 2.7 %, fabrics 0.1–2.3 %**: the
  low-texture surfaces a real house has.
- Truth: MuJoCo's depth + segmentation at full res, binned like the image (a binned pixel only counts where its 4 pixels agree).
  "Good" = within max(3 cm, 3 %) of the truth.

## The pair's placement (cad/v19)

Pupils at (0.206, ±0.077, 0.223) m, 10° down, **baseline 154 mm**: two holders on floor 2's grid beside the tower, the boards
over the D435 and its plug, under the stowed arm. Narrower is better inside 2 m (more overlap: b 0.08 scored good 0.67, 0.136
0.58, 0.2 0.39 at z 0.207), but the D435 (90 mm wide) and its plug sit between the boards, so ~0.15 is the floor without
moving the D435. Nothing printed changes (cad/v19 README).

## Results

### Hazards (`hazards.py --clearing`, speeds 0.5 / 1 / 1.5 / 2 m/s × headings 0 / 40°; est furniture)

| config | sofa | table | bed | console | shoe | wall |
|---|---|---|---|---|---|---|
| lidar | **8/8 hit** (≤ 2.0 m/s) | **8/8 hit** (≤ 2.0 m/s) | **8/8 hit** (≤ 2.0 m/s) | **8/8 hit** (≤ 1.3 m/s) | **8/8 hit** (≤ 2.0 m/s) | 8 stop 1–4 cm |
| d435_30 | **7/8 hit** (≤ 2.0 m/s), 1 stop 4–4 cm | **8/8 hit** (≤ 2.0 m/s) | **8/8 hit** (≤ 2.0 m/s) | **8/8 hit** (≤ 0.8 m/s) | **1/8 hit** (≤ 0.0 m/s), 7 stop 5–8 cm | 8 stop 4–8 cm |
| stereo | **4/8 hit** (≤ 1.0 m/s), 4 stop 5–30 cm | 8 stop 5–24 cm | 8 stop 2–30 cm | **3/8 hit** (≤ 0.0 m/s), 5 stop 4–30 cm | **1/8 hit** (≤ 0.0 m/s), 7 stop 0–7 cm | 8 stop 4–25 cm |
| stereo_d435 | **4/8 hit** (≤ 0.8 m/s), 4 stop 5–30 cm | 8 stop 5–24 cm | 8 stop 2–30 cm | **3/8 hit** (≤ 0.0 m/s), 5 stop 4–30 cm | **1/8 hit** (≤ 0.0 m/s), 7 stop 5–8 cm | 8 stop 4–25 cm |
| d435_25 | 8 stop 6–11 cm | **8/8 hit** (≤ 2.0 m/s) | 8 stop 6–11 cm | 8 stop 4–12 cm | 8 stop 2–8 cm | 8 stop 6–9 cm |
| d435_20 | 8 stop 8–12 cm | 8 stop 6–12 cm | 8 stop 7–12 cm | 8 stop 8–12 cm | 8 stop 2–8 cm | 8 stop 7–9 cm |
| d435_10 | 8 stop 9–12 cm | 8 stop 5–12 cm | 8 stop 9–12 cm | 8 stop 10–12 cm | 8 stop 2–9 cm | 8 stop 8–9 cm |
| d435_0 | 8 stop 10–11 cm | 8 stop 5–10 cm | 8 stop 10–12 cm | 8 stop 9–11 cm | 8 stop 2–8 cm | 8 stop 8–9 cm |

```
By heading (all hazards, speeds 0.5-2 m/s): hits / runs, and the smallest clearance of the stops (cm)
  lidar        heading 0: 20/24 hit, min clear 1.3, stops 0.25-0.28 m | heading 40: 20/24 hit, min clear 3.7, stops 0.27-0.28 m
  d435_30      heading 0: 15/24 hit, min clear 4.4, stops 0.25-0.32 m | heading 40: 17/24 hit, min clear 4.1, stops 0.28-0.30 m
  stereo       heading 0: 0/24 hit, min clear 1.6, stops 0.25-0.54 m | heading 40: 8/24 hit, min clear 0.3, stops 0.24-0.46 m
  stereo_d435  heading 0: 0/24 hit, min clear 5.0, stops 0.25-0.54 m | heading 40: 8/24 hit, min clear 2.5, stops 0.25-0.46 m
  d435_25      heading 0: 4/24 hit, min clear 1.6, stops 0.25-0.33 m | heading 40: 4/24 hit, min clear 3.7, stops 0.26-0.31 m
  d435_20      heading 0: 0/24 hit, min clear 5.7, stops 0.26-0.33 m | heading 40: 0/24 hit, min clear 1.9, stops 0.26-0.32 m
  d435_10      heading 0: 0/24 hit, min clear 1.6, stops 0.25-0.33 m | heading 40: 0/24 hit, min clear 4.6, stops 0.27-0.33 m
  d435_0       heading 0: 0/24 hit, min clear 1.6, stops 0.25-0.33 m | heading 40: 0/24 hit, min clear 7.4, stops 0.31-0.32 m
```

"Hit" counts any contact, even at a crawl (≤ 0.0 m/s: touching while stopping). The sim's bumper reaches r 0.236 (7 mm past
v18's 0.229), so its clearances are ~7 mm pessimistic. The cameras' points are remembered with perfect odometry. What the
stereo misses at 40°: the oblique fabric fronts never matched (none of the sofa's front entered the memory in the trace of
the 0.5 m/s run); the D435 (one module, 87° wide, its own projector) has no such gap.

### Accuracy (`accuracy.py`, 40 free poses in the home's rooms; `learned_eval.py` on the same frames)

fill = share of truth pixels with a depth; good = within max(3 cm, 3 %); bad = matched but wrong; found = obstacle-band
(3–45 cm high) pixels found, by range from the robot; phantom = band points more than 5 cm off; cover = 5 cm obstacle voxels
found, of all the pair and the D435 had in view (learned_*: of the pair's own view). b = baseline m, t = the D435's tilt.

| file | condition | fill | good | bad | found 0.25-0.5 | 0.5-1 | 1-2 m | phantom | cover 0.25-1 | 1-2 |
|---|---|---|---|---|---|---|---|---|---|---|
| accuracy_b0.08_t30 | base | 0.76 | 0.67 | 0.09 | 0.55 | 0.70 | 0.65 | 0.04 | 0.76 | 0.77 |
| accuracy_b0.08_t30 | clean | 0.82 | 0.78 | 0.04 | 0.60 | 0.74 | 0.75 | 0.03 | 0.79 | 0.82 |
| accuracy_b0.08_t30 | bin1 | 0.66 | 0.58 | 0.08 | 0.38 | 0.67 | 0.58 | 0.03 | 0.76 | 0.76 |
| accuracy_b0.08_t30 | bin1_lamp | 0.58 | 0.50 | 0.08 | 0.33 | 0.61 | 0.50 | 0.04 | 0.74 | 0.70 |
| accuracy_b0.08_t30 | day | 0.78 | 0.70 | 0.07 | 0.55 | 0.71 | 0.68 | 0.04 | 0.76 | 0.78 |
| accuracy_b0.08_t30 | lamp | 0.74 | 0.63 | 0.11 | 0.53 | 0.69 | 0.60 | 0.05 | 0.75 | 0.73 |
| accuracy_b0.08_t30 | dim | 0.66 | 0.54 | 0.12 | 0.49 | 0.66 | 0.51 | 0.06 | 0.73 | 0.69 |
| accuracy_b0.08_t30 | raw | 0.77 | 0.68 | 0.09 | 0.55 | 0.71 | 0.66 | 0.04 | 0.76 | 0.77 |
| accuracy_b0.08_t30 | q95 | 0.76 | 0.68 | 0.09 | 0.55 | 0.71 | 0.65 | 0.04 | 0.76 | 0.77 |
| accuracy_b0.08_t30 | q60 | 0.75 | 0.65 | 0.10 | 0.54 | 0.70 | 0.62 | 0.05 | 0.76 | 0.75 |
| accuracy_b0.08_t30 | dots | 0.82 | 0.74 | 0.08 | 0.59 | 0.75 | 0.68 | 0.04 | 0.81 | 0.78 |
| accuracy_b0.08_t30 | dots_lamp | 0.81 | 0.72 | 0.09 | 0.59 | 0.75 | 0.65 | 0.04 | 0.81 | 0.77 |
| accuracy_b0.08_t30 | drive | 0.75 | 0.66 | 0.09 | 0.45 | 0.69 | 0.65 | 0.05 | 0.75 | 0.77 |
| accuracy_b0.08_t30 | drive_free | 0.63 | 0.36 | 0.27 | 0.42 | 0.56 | 0.24 | 0.20 | 0.65 | 0.48 |
| accuracy_b0.08_t30 | turn | 0.76 | 0.66 | 0.10 | 0.52 | 0.70 | 0.63 | 0.05 | 0.75 | 0.76 |
| accuracy_b0.08_t30 | turn_free | 0.74 | 0.27 | 0.47 | 0.55 | 0.32 | 0.07 | 0.39 | 0.36 | 0.13 |
| accuracy_b0.08_t30 | d435 | 0.94 | 0.93 | 0.01 | 0.97 | 0.95 | 0.90 | 0.00 | 0.44 | 0.38 |
| accuracy_b0.136_t0 | base | 0.64 | 0.58 | 0.07 | 0.35 | 0.59 | 0.60 | 0.03 | 0.65 | 0.68 |
| accuracy_b0.136_t0 | clean | 0.73 | 0.69 | 0.04 | 0.42 | 0.63 | 0.68 | 0.02 | 0.69 | 0.74 |
| accuracy_b0.136_t0 | bin1 | 0.53 | 0.48 | 0.05 | 0.23 | 0.54 | 0.55 | 0.02 | 0.64 | 0.67 |
| accuracy_b0.136_t0 | bin1_lamp | 0.43 | 0.38 | 0.05 | 0.19 | 0.47 | 0.46 | 0.03 | 0.61 | 0.62 |
| accuracy_b0.136_t0 | day | 0.66 | 0.60 | 0.06 | 0.36 | 0.59 | 0.62 | 0.03 | 0.65 | 0.69 |
| accuracy_b0.136_t0 | lamp | 0.61 | 0.53 | 0.08 | 0.34 | 0.58 | 0.56 | 0.04 | 0.64 | 0.65 |
| accuracy_b0.136_t0 | dim | 0.52 | 0.44 | 0.09 | 0.30 | 0.53 | 0.48 | 0.05 | 0.61 | 0.59 |
| accuracy_b0.136_t0 | raw | 0.65 | 0.58 | 0.07 | 0.36 | 0.59 | 0.60 | 0.03 | 0.65 | 0.68 |
| accuracy_b0.136_t0 | q95 | 0.65 | 0.58 | 0.07 | 0.35 | 0.59 | 0.60 | 0.03 | 0.65 | 0.68 |
| accuracy_b0.136_t0 | q60 | 0.63 | 0.55 | 0.08 | 0.34 | 0.58 | 0.58 | 0.04 | 0.65 | 0.66 |
| accuracy_b0.136_t0 | dots | 0.71 | 0.65 | 0.06 | 0.44 | 0.72 | 0.70 | 0.02 | 0.76 | 0.74 |
| accuracy_b0.136_t0 | dots_lamp | 0.71 | 0.65 | 0.06 | 0.45 | 0.74 | 0.73 | 0.02 | 0.77 | 0.75 |
| accuracy_b0.136_t0 | drive | 0.63 | 0.55 | 0.07 | 0.21 | 0.57 | 0.59 | 0.04 | 0.64 | 0.68 |
| accuracy_b0.136_t0 | drive_free | 0.50 | 0.33 | 0.17 | 0.17 | 0.53 | 0.33 | 0.10 | 0.60 | 0.53 |
| accuracy_b0.136_t0 | turn | 0.64 | 0.56 | 0.07 | 0.32 | 0.58 | 0.58 | 0.04 | 0.65 | 0.66 |
| accuracy_b0.136_t0 | turn_free | 0.62 | 0.30 | 0.33 | 0.34 | 0.38 | 0.10 | 0.26 | 0.45 | 0.18 |
| accuracy_b0.136_t0 | d435 | 0.91 | 0.88 | 0.03 | 0.96 | 0.95 | 0.93 | 0.00 | 0.90 | 0.84 |
| accuracy_b0.136_t10 | base | 0.64 | 0.58 | 0.07 | 0.35 | 0.59 | 0.60 | 0.03 | 0.67 | 0.69 |
| accuracy_b0.136_t10 | clean | 0.73 | 0.69 | 0.04 | 0.42 | 0.63 | 0.68 | 0.02 | 0.71 | 0.75 |
| accuracy_b0.136_t10 | bin1 | 0.53 | 0.48 | 0.05 | 0.23 | 0.54 | 0.55 | 0.02 | 0.66 | 0.68 |
| accuracy_b0.136_t10 | bin1_lamp | 0.43 | 0.38 | 0.05 | 0.19 | 0.47 | 0.46 | 0.03 | 0.63 | 0.62 |
| accuracy_b0.136_t10 | day | 0.66 | 0.60 | 0.06 | 0.36 | 0.59 | 0.62 | 0.03 | 0.67 | 0.69 |
| accuracy_b0.136_t10 | lamp | 0.61 | 0.53 | 0.08 | 0.34 | 0.58 | 0.56 | 0.04 | 0.66 | 0.66 |
| accuracy_b0.136_t10 | dim | 0.52 | 0.44 | 0.09 | 0.30 | 0.53 | 0.48 | 0.05 | 0.62 | 0.60 |
| accuracy_b0.136_t10 | raw | 0.65 | 0.58 | 0.07 | 0.36 | 0.59 | 0.60 | 0.03 | 0.67 | 0.69 |
| accuracy_b0.136_t10 | q95 | 0.65 | 0.58 | 0.07 | 0.35 | 0.59 | 0.60 | 0.03 | 0.67 | 0.68 |
| accuracy_b0.136_t10 | q60 | 0.63 | 0.55 | 0.08 | 0.34 | 0.58 | 0.58 | 0.04 | 0.67 | 0.67 |
| accuracy_b0.136_t10 | dots | 0.73 | 0.68 | 0.06 | 0.43 | 0.71 | 0.69 | 0.02 | 0.77 | 0.74 |
| accuracy_b0.136_t10 | dots_lamp | 0.74 | 0.68 | 0.06 | 0.44 | 0.72 | 0.72 | 0.02 | 0.78 | 0.75 |
| accuracy_b0.136_t10 | drive | 0.63 | 0.55 | 0.07 | 0.21 | 0.57 | 0.59 | 0.04 | 0.66 | 0.68 |
| accuracy_b0.136_t10 | drive_free | 0.50 | 0.33 | 0.17 | 0.17 | 0.53 | 0.33 | 0.10 | 0.61 | 0.53 |
| accuracy_b0.136_t10 | turn | 0.64 | 0.56 | 0.07 | 0.32 | 0.58 | 0.58 | 0.04 | 0.67 | 0.66 |
| accuracy_b0.136_t10 | turn_free | 0.62 | 0.30 | 0.33 | 0.34 | 0.38 | 0.10 | 0.26 | 0.46 | 0.18 |
| accuracy_b0.136_t10 | d435 | 0.93 | 0.91 | 0.02 | 0.97 | 0.96 | 0.93 | 0.00 | 0.80 | 0.84 |
| accuracy_b0.136_t30 | base | 0.64 | 0.58 | 0.07 | 0.35 | 0.59 | 0.60 | 0.03 | 0.67 | 0.71 |
| accuracy_b0.136_t30 | clean | 0.73 | 0.69 | 0.04 | 0.42 | 0.63 | 0.68 | 0.02 | 0.71 | 0.77 |
| accuracy_b0.136_t30 | bin1 | 0.53 | 0.48 | 0.05 | 0.23 | 0.54 | 0.55 | 0.02 | 0.67 | 0.69 |
| accuracy_b0.136_t30 | bin1_lamp | 0.43 | 0.38 | 0.05 | 0.19 | 0.47 | 0.46 | 0.03 | 0.64 | 0.64 |
| accuracy_b0.136_t30 | day | 0.66 | 0.60 | 0.06 | 0.36 | 0.59 | 0.62 | 0.03 | 0.68 | 0.71 |
| accuracy_b0.136_t30 | lamp | 0.61 | 0.53 | 0.08 | 0.34 | 0.58 | 0.56 | 0.04 | 0.67 | 0.67 |
| accuracy_b0.136_t30 | dim | 0.52 | 0.44 | 0.09 | 0.30 | 0.53 | 0.48 | 0.05 | 0.63 | 0.61 |
| accuracy_b0.136_t30 | raw | 0.65 | 0.58 | 0.07 | 0.36 | 0.59 | 0.60 | 0.03 | 0.67 | 0.70 |
| accuracy_b0.136_t30 | q95 | 0.65 | 0.58 | 0.07 | 0.35 | 0.59 | 0.60 | 0.03 | 0.67 | 0.70 |
| accuracy_b0.136_t30 | q60 | 0.63 | 0.55 | 0.08 | 0.34 | 0.58 | 0.58 | 0.04 | 0.67 | 0.68 |
| accuracy_b0.136_t30 | dots | 0.71 | 0.65 | 0.06 | 0.40 | 0.64 | 0.62 | 0.03 | 0.72 | 0.72 |
| accuracy_b0.136_t30 | dots_lamp | 0.71 | 0.64 | 0.06 | 0.41 | 0.64 | 0.61 | 0.03 | 0.72 | 0.71 |
| accuracy_b0.136_t30 | drive | 0.63 | 0.55 | 0.07 | 0.21 | 0.57 | 0.59 | 0.04 | 0.66 | 0.70 |
| accuracy_b0.136_t30 | drive_free | 0.50 | 0.33 | 0.17 | 0.17 | 0.53 | 0.33 | 0.10 | 0.62 | 0.55 |
| accuracy_b0.136_t30 | turn | 0.64 | 0.56 | 0.07 | 0.32 | 0.58 | 0.58 | 0.04 | 0.67 | 0.68 |
| accuracy_b0.136_t30 | turn_free | 0.62 | 0.30 | 0.33 | 0.34 | 0.38 | 0.10 | 0.26 | 0.47 | 0.19 |
| accuracy_b0.136_t30 | d435 | 0.94 | 0.93 | 0.01 | 0.97 | 0.95 | 0.90 | 0.00 | 0.44 | 0.37 |
| accuracy_b0.154_t10 | base | 0.59 | 0.52 | 0.06 | 0.30 | 0.51 | 0.55 | 0.04 | 0.61 | 0.65 |
| accuracy_b0.154_t10 | clean | 0.68 | 0.64 | 0.04 | 0.38 | 0.56 | 0.64 | 0.03 | 0.66 | 0.72 |
| accuracy_b0.154_t10 | bin1 | 0.48 | 0.43 | 0.04 | 0.18 | 0.47 | 0.50 | 0.03 | 0.61 | 0.63 |
| accuracy_b0.154_t10 | bin1_lamp | 0.39 | 0.34 | 0.05 | 0.15 | 0.41 | 0.43 | 0.03 | 0.57 | 0.56 |
| accuracy_b0.154_t10 | day | 0.61 | 0.55 | 0.06 | 0.30 | 0.52 | 0.57 | 0.04 | 0.62 | 0.66 |
| accuracy_b0.154_t10 | lamp | 0.55 | 0.48 | 0.07 | 0.29 | 0.49 | 0.52 | 0.04 | 0.60 | 0.62 |
| accuracy_b0.154_t10 | dim | 0.47 | 0.39 | 0.08 | 0.26 | 0.45 | 0.44 | 0.05 | 0.56 | 0.55 |
| accuracy_b0.154_t10 | raw | 0.59 | 0.53 | 0.06 | 0.30 | 0.51 | 0.56 | 0.04 | 0.61 | 0.65 |
| accuracy_b0.154_t10 | q95 | 0.59 | 0.53 | 0.06 | 0.30 | 0.51 | 0.56 | 0.04 | 0.61 | 0.65 |
| accuracy_b0.154_t10 | q60 | 0.57 | 0.50 | 0.07 | 0.29 | 0.50 | 0.53 | 0.04 | 0.61 | 0.63 |
| accuracy_b0.154_t10 | dots | 0.67 | 0.62 | 0.05 | 0.37 | 0.62 | 0.64 | 0.03 | 0.71 | 0.70 |
| accuracy_b0.154_t10 | dots_lamp | 0.68 | 0.63 | 0.05 | 0.39 | 0.64 | 0.68 | 0.03 | 0.73 | 0.72 |
| accuracy_b0.154_t10 | drive | 0.57 | 0.50 | 0.07 | 0.17 | 0.49 | 0.55 | 0.05 | 0.60 | 0.64 |
| accuracy_b0.154_t10 | drive_free | 0.44 | 0.31 | 0.14 | 0.13 | 0.46 | 0.34 | 0.09 | 0.56 | 0.52 |
| accuracy_b0.154_t10 | turn | 0.58 | 0.51 | 0.07 | 0.27 | 0.50 | 0.53 | 0.05 | 0.61 | 0.62 |
| accuracy_b0.154_t10 | turn_free | 0.57 | 0.28 | 0.28 | 0.28 | 0.36 | 0.11 | 0.25 | 0.44 | 0.18 |
| accuracy_b0.154_t10 | d435 | 0.93 | 0.91 | 0.02 | 0.97 | 0.96 | 0.93 | 0.00 | 0.79 | 0.83 |
| accuracy_b0.154_t30 | base | 0.59 | 0.52 | 0.06 | 0.30 | 0.51 | 0.55 | 0.04 | 0.62 | 0.67 |
| accuracy_b0.154_t30 | clean | 0.68 | 0.64 | 0.04 | 0.38 | 0.56 | 0.64 | 0.03 | 0.67 | 0.74 |
| accuracy_b0.154_t30 | bin1 | 0.48 | 0.43 | 0.04 | 0.18 | 0.47 | 0.50 | 0.03 | 0.62 | 0.65 |
| accuracy_b0.154_t30 | bin1_lamp | 0.39 | 0.34 | 0.05 | 0.15 | 0.41 | 0.43 | 0.03 | 0.58 | 0.58 |
| accuracy_b0.154_t30 | day | 0.61 | 0.55 | 0.06 | 0.30 | 0.52 | 0.57 | 0.04 | 0.62 | 0.68 |
| accuracy_b0.154_t30 | lamp | 0.55 | 0.48 | 0.07 | 0.29 | 0.49 | 0.52 | 0.04 | 0.61 | 0.64 |
| accuracy_b0.154_t30 | dim | 0.47 | 0.39 | 0.08 | 0.26 | 0.45 | 0.44 | 0.05 | 0.57 | 0.57 |
| accuracy_b0.154_t30 | raw | 0.59 | 0.53 | 0.06 | 0.30 | 0.51 | 0.56 | 0.04 | 0.62 | 0.67 |
| accuracy_b0.154_t30 | q95 | 0.59 | 0.53 | 0.06 | 0.30 | 0.51 | 0.56 | 0.04 | 0.62 | 0.67 |
| accuracy_b0.154_t30 | q60 | 0.57 | 0.50 | 0.07 | 0.29 | 0.50 | 0.53 | 0.04 | 0.62 | 0.65 |
| accuracy_b0.154_t30 | dots | 0.65 | 0.59 | 0.06 | 0.34 | 0.56 | 0.58 | 0.04 | 0.67 | 0.68 |
| accuracy_b0.154_t30 | dots_lamp | 0.65 | 0.59 | 0.06 | 0.35 | 0.56 | 0.56 | 0.04 | 0.67 | 0.67 |
| accuracy_b0.154_t30 | drive | 0.57 | 0.50 | 0.07 | 0.17 | 0.49 | 0.55 | 0.05 | 0.61 | 0.66 |
| accuracy_b0.154_t30 | drive_free | 0.44 | 0.31 | 0.14 | 0.13 | 0.46 | 0.34 | 0.09 | 0.57 | 0.54 |
| accuracy_b0.154_t30 | turn | 0.58 | 0.51 | 0.07 | 0.27 | 0.50 | 0.53 | 0.05 | 0.62 | 0.64 |
| accuracy_b0.154_t30 | turn_free | 0.57 | 0.28 | 0.28 | 0.28 | 0.36 | 0.11 | 0.25 | 0.44 | 0.19 |
| accuracy_b0.154_t30 | d435 | 0.94 | 0.93 | 0.01 | 0.97 | 0.95 | 0.90 | 0.00 | 0.43 | 0.37 |
| accuracy_b0.2_t30 | base | 0.46 | 0.39 | 0.07 | 0.21 | 0.42 | 0.50 | 0.04 | 0.51 | 0.60 |
| accuracy_b0.2_t30 | clean | 0.57 | 0.53 | 0.05 | 0.28 | 0.48 | 0.57 | 0.03 | 0.58 | 0.68 |
| accuracy_b0.2_t30 | bin1 | 0.35 | 0.31 | 0.04 | 0.13 | 0.37 | 0.46 | 0.03 | 0.53 | 0.59 |
| accuracy_b0.2_t30 | bin1_lamp | 0.28 | 0.24 | 0.04 | 0.10 | 0.32 | 0.39 | 0.03 | 0.48 | 0.52 |
| accuracy_b0.2_t30 | day | 0.48 | 0.42 | 0.07 | 0.21 | 0.43 | 0.51 | 0.04 | 0.52 | 0.62 |
| accuracy_b0.2_t30 | lamp | 0.42 | 0.35 | 0.07 | 0.20 | 0.41 | 0.47 | 0.04 | 0.50 | 0.58 |
| accuracy_b0.2_t30 | dim | 0.35 | 0.28 | 0.07 | 0.17 | 0.37 | 0.41 | 0.05 | 0.45 | 0.50 |
| accuracy_b0.2_t30 | raw | 0.46 | 0.40 | 0.07 | 0.21 | 0.42 | 0.50 | 0.04 | 0.52 | 0.61 |
| accuracy_b0.2_t30 | q95 | 0.46 | 0.39 | 0.07 | 0.21 | 0.42 | 0.50 | 0.04 | 0.51 | 0.61 |
| accuracy_b0.2_t30 | q60 | 0.44 | 0.37 | 0.07 | 0.20 | 0.41 | 0.48 | 0.04 | 0.51 | 0.59 |
| accuracy_b0.2_t30 | dots | 0.49 | 0.43 | 0.06 | 0.23 | 0.47 | 0.52 | 0.04 | 0.57 | 0.62 |
| accuracy_b0.2_t30 | dots_lamp | 0.48 | 0.43 | 0.06 | 0.24 | 0.48 | 0.51 | 0.03 | 0.57 | 0.62 |
| accuracy_b0.2_t30 | drive | 0.44 | 0.37 | 0.07 | 0.10 | 0.39 | 0.50 | 0.05 | 0.50 | 0.62 |
| accuracy_b0.2_t30 | drive_free | 0.36 | 0.25 | 0.11 | 0.08 | 0.38 | 0.39 | 0.07 | 0.48 | 0.55 |
| accuracy_b0.2_t30 | turn | 0.46 | 0.39 | 0.07 | 0.18 | 0.41 | 0.49 | 0.05 | 0.52 | 0.60 |
| accuracy_b0.2_t30 | turn_free | 0.45 | 0.22 | 0.23 | 0.19 | 0.34 | 0.13 | 0.20 | 0.42 | 0.22 |
| accuracy_b0.2_t30 | d435 | 0.94 | 0.93 | 0.01 | 0.97 | 0.95 | 0.90 | 0.00 | 0.44 | 0.36 |
| learned_b0.154_t30 | sgbm_base | 0.59 | 0.52 | 0.06 | 0.30 | 0.51 | 0.55 | 0.04 | 0.64 | 0.69 |
| learned_b0.154_t30 | raft_base | 0.64 | 0.61 | 0.03 | 0.14 | 0.49 | 0.60 | 0.01 | 0.59 | 0.66 |
| learned_b0.154_t30 | sgbm_dim | 0.47 | 0.39 | 0.08 | 0.26 | 0.45 | 0.44 | 0.05 | 0.59 | 0.59 |
| learned_b0.154_t30 | raft_dim | 0.59 | 0.55 | 0.04 | 0.10 | 0.45 | 0.53 | 0.01 | 0.52 | 0.58 |
| learned_b0.154_t30 | sgbm_drive | 0.57 | 0.50 | 0.07 | 0.17 | 0.49 | 0.55 | 0.05 | 0.63 | 0.68 |
| learned_b0.154_t30 | raft_drive | 0.65 | 0.61 | 0.03 | 0.13 | 0.51 | 0.61 | 0.02 | 0.61 | 0.66 |
| learned_b0.154_t30 | sgbm_lamp | 0.55 | 0.48 | 0.07 | 0.29 | 0.49 | 0.52 | 0.04 | 0.63 | 0.66 |
| learned_b0.154_t30 | raft_lamp | 0.62 | 0.59 | 0.03 | 0.09 | 0.47 | 0.57 | 0.01 | 0.57 | 0.62 |

The b0.08 / b0.136 / b0.2 rows are the first study (pupils at z 0.207); b0.154 is v19's placement (z 0.223). Per class
(b0.154 base, good share): floor 0.55, wall 0.57, wood 0.33, fabric 0.25; clean: 0.73 / 0.64 / 0.41 / 0.57; RAFT: 0.76 / 0.54
/ 0.37 / 0.26; the D435: 0.93 / 0.94 / 0.92 / 0.78.

### SGBM (`tune.py`, 6 poses)

At 640 × 400: block 5, P1 2·block², P2 96·block², uniqueness 15, speckle 100 / 2, left-right 1 px (good 0.35, bad 0.08 on
those poses); at 1280 × 800 the best was good 0.26.

## Caveats

- Everything optical is est: the lens is rendered as an ideal rectified pinhole (no residual calibration error, no flare),
  the textures are photographs of real materials but not this house's, the furniture is est, the light levels are est.
- RAFT is an optical-flow network used as a stereo matcher (torchvision's weights): a stand-in.
- The hazards run with perfect odometry and no other traffic; the guard is the robot's law, not its code.
