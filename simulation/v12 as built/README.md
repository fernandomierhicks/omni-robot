# v12 "as built": the sim tuned to the robot Fernando drives (Dec 2 2026)

v11's engine (MuJoCo, rollers, the AK40-10 model, the BNO085 model) with the robot **as the Pi runs it**, its unknown
physics fitted to a flight recording's MCU black box. v11 stays the simulator for the ROS stack, studies and launchers;
v12 is a layer on it (no copy), so v11's fixes reach it. Promote it into v11's `robot_export` (or a full copy) once the
values hold on more recordings.

**Source of truth: what is loaded on the robot** (Fernando, Dec 2). `robot_snapshot_2026-12-02/` is a copy of the Pi's
deployed files: `robot.yaml`, `sensor_mounts.json`, `ekf.yaml`, `fw_params_arm.h` (all identical to the repo's that day)
and `~/.omni/calibration/` (the frames in use, the Sensors run's measured frames not in use, the odometry check).

## The robot

| | v12 (as built) | v11 arm robot | Where from |
| --- | --- | --- | --- |
| Mass | **5.99 kg** with the pack | 9.63 kg | weighed, 13.2 lb (Fernando, Dec 2) |
| CG height | 0.10 m (est) | 0.126 m | first floor + the blue second floor (photos) |
| Arm | none (v11's folded arm kept at 5% mass: a stable servo plant) | SO-101 | the robot |
| Corners | v11's: 0.68 kg each (wheel 0.37, AK40-10, fork) | same | weighed quarters (1.0 kg with their deck) |
| Springs | 1.1 N/mm at the wheel, damping ratio 0.1 | 3 N/mm, 0.6 | design.md 2 (Dec 1 springs, est), no damper |
| Lidar | x 0.12 m, yaw 0, scan z 0.163 | x 0.14 | `frames_in_use.json` |
| IMU | (91, 14, 110) mm, yaw 180°, pitch −9.5° (the sim's site moved there) | centre, body axes | `frames_in_use.json` |
| D435 | the temporary mount: centre (204, 0, 133) mm, 15° down | riser, 30° | `frames_in_use.json` |
| Treads on the floor | **fitted** (`tread_hz`, `tread_zeta`: v12's own contact compliance) | stiff contact | the recording |
| Floor grip | **fitted** (`wheel_mu`) | 0.9 | the recording (hardwood) |
| Roller drag | **fitted** (`roller_friction_torque`) | 0.004 N m | the recording |

Not in use on the robot but measured (Dec 2 10:23, `frames.json`): the lidar at x 187.7 mm, yaw −6.2°. `asbuilt.params("measured")`
builds that variant.

## Files

- `asbuilt.py`: `params()`, `compile_model()` (mass, CG, the IMU site, the treads), `FIT` (read from `fit_result.json`).
- `replay.py DIR`: the plant replay. Each motor model is fed the real firmware's recorded wheel commands (whatever
  mode made them), the sim's wheels, rollers, pods and body respond, and the sim's IMU (at the robot's mount) and the
  real one go through the same scoring: motor tracking, current per wheel acceleration, grip (how much of the wheels'
  acceleration the body got, by how hard), the gyro's turn over the wheels', vertical vibration by speed, wheel
  disagreement. `--real-only` scores the robot alone. The link's drops are left out of both.
- `fit.py DIR`: a grid of replays in parallel, ranked; `--choose fit_runs/r1.json` writes `fit_result.json`.
- `lift.py DIR [--set k=v] [--tag T]`: each wheel's normal force in a replay: time off the floor by speed, the current
  drop-out signature, vibration and grip (`lift_<tag>.json`).
- `order_track.py DIR [PNG]`: the real recording's vibration against each wheel's own revolutions (orders), a Campbell
  view and the lift signs (`results/campbell_2026-12-02_170510.png`).

DIR is the black box's tables (`ros/tools/mcu_log.py`, from `rec_fetch.sh`), e.g.
`C:/Users/ferna/robot_data/recordings/2026-12-02_170510_mcu`. Run with the sim venv.

**Or the MCU's SD log's tables** (Dec 2, `ros/tools/sd_log.py NAME.sd.bin` -> `NAME_sd/`; firmware protocol 12, once a
card is fitted): the same `state.csv` / `imu.csv` columns, plus each motor's own angle (`motor.csv`, 500 Hz), the
accelerometer at 500 Hz and the commands at 1 kHz, with no link gaps. `order_track.py` then uses the measured wheel
angles (not the speed integrated) and adds an angle-synchronous average: each bump at an angle of its wheel, from the
motor's zero (mark the roller at the floor at angle 0 once to name the rollers and rows). `replay.py` feeds the motors
the 1 kHz commands, scores against the sim with the fast IMU averaged into 100 Hz reports (the sim's BNO085 and the
robot's firmware build theirs that way), and prints the real vibration at 500 Hz beside them (`vib fast`). On the
black box's 100 Hz tables both give exactly what they gave before.

## Results (Dec 2, recording `2026-12-02_170510`, black box only)

The run: 76 s of RC driving on hardwood, adult profile, to 2.16 m/s: AUTO through the firmware's ramp, then RAW (SA
down, the sticks straight to the wheels: 6-45 m/s^2 asked of the wheels). 16 USB drops of the Teensy (below) are left
out of both sides. Rounds: `fit_runs/r1.json` (36 runs: mu x tread x roller drag), `r2.json` (24: mu x tread x roller
hull); ~3.3 min each on 24 workers. **Chosen (`fit_result.json`): wheel_mu 0.50, tread 20 Hz at zeta 0.05, roller hulls
9 x 14** (score 0.93; v11's values 2.8).

| | Real | v11 values | v12 fitted |
| --- | --- | --- | --- |
| Body acceleration when the wheels ask 1-2 / 2-3 / 3-4 / 4-6 / 6-10 / 10-30 m/s^2 (median, m/s^2) | 1.69 / 2.32 / 2.78 / 3.10 / 3.36 / 3.71 | (mu 0.9: the body takes all of it) | 1.65 / 2.21 / 2.78 / 2.96 / 3.04 / 3.69 |
| The most the body held for 0.1 s | 5.1 | 5.4 (7 s window) | 4.5 |
| Vertical vibration above ~11 Hz at 0.3-0.7 / 0.7-1.1 / 1.1-1.6 / 1.6-2.3 m/s (rms, m/s^2) | 3.5 / 5.9 / 6.9 / 8.6 | 1.3 / 1.5 / 2.2 (7 s) | 3.2 / 3.8 / 3.7 / 3.4 |
| Its spectral peak (Hz) | 19-22 | 16-27 | 16-22 |
| Gyro yaw rate / the wheels' (slow / 0.5-1.5 m/s) | 0.90 / 0.77 | 1.00 | 1.00 / 0.91 |
| Wheel speed vs command (rms, rad/s) | 0.56 | 0.53 (7 s) | 0.41 |
| Motor current per wheel acceleration (A per rad/s^2) | 0.020 | 0.015 | 0.015 |

What it says:
- **Grip: mu ~0.5** for the TPU treads on this hardwood (v11 assumed 0.9). Along a body axis the real body tops out at
  ~3.5 m/s^2 (p90 4.6) however hard the wheels go; the firmware's adult table (4.26 forward, 3.69 sideways) is ~20%
  over it, and it is now the braking rate in every mode.
- **Vibration: a ~20 Hz bounce of each corner on its tread** (0.68 kg on ~11 N/mm), lightly damped, kicked by the
  rollers' handover (12 a revolution) and the rows (6). v12 matches it at walking pace; **above 1 m/s the robot shakes
  up to 2.5x more than the sim**, rising with speed where the sim's stays flat: an excitation that grows with speed
  (wheels out of round, unbalanced or wobbling on the hub, VERIFY) is not modelled.
- **Not matched:** the turn's creep (the real gyro turns 0.77-0.90 of the wheels; the sim ~0.9-1.0: roller drag didn't
  explain it), and the motor's current (the real one draws ~35% more per wheel acceleration at the weighed mass: its
  torque per amp lower than the sim's, or the reported current scaled differently; VERIFY on the bench).
- Use v12 for anything about stops, starts, traction control and the IMU on this floor; not for vibration above 1 m/s.

## Where the vibration comes from, and wheel lift (Dec 2)

Order tracking of the same recording (each wheel's speed, current and the IMU resampled on that wheel's own angle, blocks
of 3 revolutions at ~1.9 rev/s) and a Campbell view (1.28 s windows):
- **The excitation is the roller handover**: the IMU's vertical acceleration peaks at **order 12** (17-20% of its power:
  one bump per handover, two rows of six), the roll rate at **order 6** (33%: the contact jumping +-17 mm between the rows
  rocks the body), each motor's current at 6 and 12. Order 1 (an out-of-round or eccentric wheel) is small.
- **It rings a fixed ~21 Hz resonance**: the vertical peak stays at 21.2 Hz from 0.4 to 2.6 rev/s (slope 0.1 Hz per rev/s,
  correlation 0.01) until order 12 crosses it (~1.75 rev/s, ~1.1 m/s straight ahead), then follows order 12. All four
  wheels' speeds ripple at it too, so the wheels bounce, not only the IMU's mount: a 0.68 kg corner on its tread
  (~11 N/mm), held down by only its 14.7 N share (the springs add little), lightly damped.
- The real IMU's vertical specific force goes below zero (to -12 m/s^2), which a rigid body can't: the IMU's mount or the
  deck under it flexes too.

`lift.py` (each wheel's normal force in the fitted replay; "off" below 2 N; the sim shakes less than the robot above
1 m/s, so a lower bound there; MuJoCo's point contacts on convex roller hulls make the absolute share uncertain, the
ranking of fixes is the point):

| Variant (`lift_<tag>.json`) | Each wheel off at 0.3-0.7 / 1.6-2.3 m/s | Vertical vibration rms there (m/s^2) |
| --- | --- | --- |
| fitted (the robot) | 41-56% / 57-78% | 3.2 / 3.4 |
| pod damper zeta 0.6 | 40-50% / 58-82% | 2.7 / 2.4 |
| springs 3 N/mm | 41-56% / 50-76% | 3.0 / 2.2 |
| both | 40-53% / 46-77% | 2.6 / 2.2 |
| tread damping zeta 0.3 | 37-51% / 53-79% | 2.6 / 2.1 |
| smooth roller hulls (13 x 64) | 22-30% / 49-68% | 2.2 / 1.9 |
| smooth + damped tread | **17-22% / 40-66%** | **1.5 / 1.4** |

The real robot's current drop-outs (a wheel's |i| < 0.1 A while it turns: 14-18% of driving samples) match the fitted
sim's (22%), where 83% of drop-outs are a wheel off the floor. **Conclusion: the wheels hop; the fix is at the wheel
(a gentler row handover, a lossier tread), not the springs or a pod damper.**

Grip: v12 models Coulomb friction per roller (mu 0.5), the rollers turning freely along their axes. The data shows a hard
slip peaking at ~4.1 m/s^2 and settling to ~3.6 (mu ~0.6 static, ~0.52 sliding): MuJoCo has one mu, so the first
30-50 ms of a hard start are slightly underestimated; a slip-dependent mu per roller is possible here if it matters.
