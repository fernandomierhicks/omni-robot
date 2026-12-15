# SO-101 / ST3215 ESP8266 Bridge & Slider GUI

Bench controller for 6 Feetech ST3215/STS3215 smart servos (SO-101 arm) using an **ESP8266 NodeMCU Amica** over USB as a transparent 1 Mbps half-duplex bridge, plus a 6-slider Python GUI.

Run Python tools with the sim venv (`C:\Users\ferna\.venvs\omni-robot-sim\Scripts\python.exe`, `pyserial` + `pygame`; note that this venv has no `tkinter`).

## The servo link: the Waveshare adapter (Dec 11), or the ESP8266 bridge

Since Dec 11 the arm hangs on a **Waveshare Bus Servo Adapter** (CH343, `COM10` on this PC, VID:PID `1a86:55d3`): the
USB serial is the servo bus itself, at 1,000,000 bps, with no handshake and no echo of the PC's own packets. The
servos' 12 V goes into the adapter's DC jack. `tcp_bridge.py`, `bench_calibrate.py` and `servo_gui.py` find the link
themselves (`feetech.find_servo_port`): the Waveshare adapter when one is plugged in, else the ESP8266 bridge below
(CP2102, 921,600 bps, `?BRIDGE` check). `--port COMx` picks one; `tcp_bridge.py --adapter waveshare|esp8266` overrides
the guess from the chip. Everything above the relay (`tcp:127.0.0.1:5770`, arm_driver, the console) is unchanged.
First probe, Dec 11: all six ids answer, 12.0–12.2 V, 21–24 °C; ghost ids 20 / 77 / 200 silent (no echo).

## The ESP8266 bridge's wiring (Dec 5 – Dec 10)

ST3215 TTL logic accepts 2.0–5.0 V (`V_IH`) and works directly with ESP8266 3.3 V GPIO.

| NodeMCU Amica | ST3215 Bus | Notes |
| --- | --- | --- |
| `D4` (`GPIO2`) | `DATA` (`S`, yellow/white) | 1,000,000 bps half-duplex (hardware `Serial1` TX + cycle-accurate RX) |
| `GND` | `GND` (`G`, black/brown) | Common ground with external servo PSU `-` |
| — | `VCC` (`V`, red) | External 7.4 V or 12 V servo PSU `+` (match servo model; **never** power servos from NodeMCU) |
| USB | PC (`COM14`) | CP2102 at `921,600` bps, `8N1` (bridge talks `1,000,000` bps to servos) |

Note: NodeMCU `D4` (`GPIO2`) has an onboard pull-up and must stay high/idle at boot (which matches an idle-high TTL servo bus). `D0` (`GPIO16`) blinks on forwarded packets.

## Files

| Path | What |
| --- | --- |
| `esp8266_bridge/` | PlatformIO firmware (`board = nodemcuv2`, 160 MHz, Wi-Fi off) bridging USB `Serial` ↔ `D4` (`GPIO2`) at 1 Mbps |
| `feetech.py` | Minimal Feetech STS3215/ST3215 packet codec & `FeetechBus` (`PING`, `READ`, `WRITE`, `SYNC_WRITE`, `SYNC_READ`) |
| `servo_gui.py` | 6-slider `pygame` GUI for SO-101 IDs 1–6 (`shoulder_pan` .. `gripper`), plus **Setup / Cal** mode (`Tab`): scan `0–252`, assign servo IDs, zero current pose to `2048`, record min/max limits, toggle `drive_mode`, write EEPROM limits, and export `so101_calibration.json` |
| `test_arm_bridge.py` | Protocol & `FeetechBus` unit tests |
| `tcp_bridge.py` | The servo link (the Waveshare adapter, else the bridge) as a TCP servo bus (`127.0.0.1:5770`) for the robot's own `arm_driver` in WSL; `--probe` checks the link, pings 1–6 and reads the supply |
| `bench_calibrate.py` | `so101_calibration.json` in the robot's convention (see below); without `--zero`, read-only angles |
| `bench_steps.json`, `arm_bench.cmd` | The arm bench: the console's Arm page drives this arm through the robot's arm stack |
| `d435_bridge.py`, `arm_pen.cmd`, `pen.py` | The arm pen (Dec 6): the D435 on Windows as a TCP stream (`--probe`: the camera and its mount), the pen's launcher, its find / pick / trials terminal |
| `tagcal.py`, `tagcal_depth.py`, `tag_cube/` | The arm + camera calibration from the tag cube on the finger; the depth checked against the colour on the same cube (Dec 8) |
| `joint_error_study.py` | Richer joint models (sag, per-joint harmonics) scored on poses each never saw: which one tagcal installs (Dec 8) |
| `wrist_optics.py`, `wrist_cam_nominal.json` | The wrist camera (Dec 11: a cheap 640 x 480 USB module, hand-slid focus, on the official SO-101 hex-nut wrist mount): its board (`board`, 12.7 mm squares), a focusing window (`focus`); the mount's pose on the gripper from the official STL placed on the wrist roll's nut recesses (the calibration's prior: ~7 cm out beside the wrist servo, 25° in toward the fingers, the object ~19 cm away at the close look) |
| `cal_target/`, `target_cal.py` | The touch target (Dec 8): a print the camera sees and the fingertip touches; the depth camera fitted to the touches (`pen.py target`) |

## The arm bench: the console's Arm page on this arm (Dec 5)

```
console page (localhost:8090, Arm) -> mission_node -> arm_brain (plans, checks) -> arm_driver (50 Hz, C++)
  -> tcp:127.0.0.1:5770 -> tcp_bridge.py (Windows) -> COM10 -> Waveshare adapter -> servos
                                                     (until Dec 10: COM14 -> ESP8266 -> servos)
```

`ros/omni.sh arm-bench` runs its own console (page 8090, rosbridge 9092, ROS domain 42, state `~/.omni_armbench`), so it
never meets the sim's on 8080/9090. Its Fast DDS uses shared memory only (`fastdds_shm.xml`, Dec 6: over WSL's
mirrored network with two LAN interfaces, UDP discovery lost nodes one way, even on localhost, and arm_brain's commands
never reached arm_driver). A `ros2` CLI against the bench needs `ROS_DOMAIN_ID=42` and
`FASTRTPS_DEFAULT_PROFILES_FILE=<this folder>/fastdds_shm.xml`, and `--no-daemon` (a daemon started without the profile
hangs). Its one step is `hardware.launch.py mcu:=none lidar:=false nav:=false arm:=true
arm_port:=tcp:127.0.0.1:5770 arm_floor_z:=0.22` with this folder's calibration: `arm_driver` and `arm_brain` exactly as
on the robot, the planner's floor at the table top (the arm clamped on the bench).

1. **Calibrate once** (the COM port is exclusive: close `servo_gui.py` / `tcp_bridge.py` first). Hold the arm in the
   **zero pose**: upper arm straight up, forearm and gripper pointing forward, wrist roll level, gripper closed. Then
   run `bench_calibrate.py --zero`. Each servo's present position becomes 2048 (an EEPROM homing offset). The JSON's
   range is 2048 −/+ the model's joint limit, as the sim's nominal calibration has it, so 0 rad is that pose.
   servo_gui's recorded limits would put 0 rad at the middle of the physical travel instead (the gripper's half open).
2. **Start:** `arm_bench.cmd`. It opens the relay window and the WSL window, then the page at `http://localhost:8090/#arm`.
   At connect the driver writes its servo settings where they differ (P 16, D 32, current and overload limits,
   9.5–14 V: the robot's 12 V arm), turns torque on and holds where the arm is.
3. **Directions before motion:** on the Arm page press Torque off, move each joint by hand, and compare the page's drawing.
   A joint that turns the wrong way gets `"drive_mode": 1` in the JSON; restart the bench (System › Restart).
4. Then small nudges at the page's 20% speed, gripper open/close, then the named poses. Hold stops a motion. There is
   no e-stop on the bench (no MCU).

Measured Dec 5 through the relay from WSL: SYNC_READ of all six, 500/500 answered, median 4.9 ms, max 5.5 ms, inside the
driver's 20 ms cycle and 20 ms reply timeout.

## The arm pen: picking with the D435, no robot under the arm (Dec 6)

The arm on the v17 riser with the D435 in its front, standing over a play surface, this PC running the robot's own
find and pick. The D435 is plugged into Windows (WSL here has no USB passthrough and no pyrealsense2), so
`d435_bridge.py` reads it with the realsense venv, registers the colour to the depth and serves the frames on
`127.0.0.1:5772`. In WSL, `omni_arm`'s `realsense` node (`source:=tcp:127.0.0.1:5772`) publishes them as on the robot.
`arm_node` runs with `fixed_base`: it picks only what it reaches from where it stands and never drives.

```
d435_bridge.py (Windows) -> tcp:5772 -> realsense node -> /d435/depth + colour -> arm_brain (find, tidy; fixed_base)
tcp_bridge.py  (Windows) -> tcp:5770 -> arm_driver -> servos                    ^ pen.py: find / pick / trials
```

**The floor is measured, any stand height.** The vision looks for the floor within 3 cm of base_link z 0 and the arm
plans from it. `arm_pen.cmd` first runs `d435_bridge.py --probe --pen-config`: the D435 fits the surface and writes
`robot_arm_pen.json`, the robot's config with everything over the floor lowered by the difference (`pen_config.py`;
`omni.sh arm-bench --pen` passes it as `arm_config:=`, to arm_driver and arm_node). Dec 6: the v16 riser on Fernando's
stand put the D435 131.5 mm over the plate (the robot's 188.9), so the robot went 57.4 mm lower, and the fingers-down
reach became x 0.25-0.43 m. Keep anything under the riser from reaching more than 5 cm in front of the arm's pan axis
(the vision ignores what is nearer the robot's centre than x 0.23), or the camera sees it as clutter.

**The D435 on this PC (Dec 6):** it needs a USB 3 port on the motherboard (the front ports gave USB 2.1 and no frames),
and pyrealsense2 **2.55.1** (venv `C:\Users\ferna\.venvs\rs-test`): 2.59.1 hangs at the camera's first command
(firmware 5.17.3.10). `arm_pen.cmd` uses that venv.

**The Arm page on the pen (Dec 7).** `localhost:8090/#arm` shows what the D435 sees. The 3D view has its points under the
arm, with the floor found and the find's objects as boxes. The Camera card (pictures from web_video_server on 8091,
`OMNI_VIDEO_PORT`) shows **Vision**, the annotated picture: floor green, objects yellow with ids, the task's target
magenta, the tool point cyan. **Depth** is coloured by height, and **Colour** is registered to the depth, so it is black
wherever there is no depth (the arm hanging in front of the camera, for one). Click a point in either view to select
it. Then:
- **Gripper to it:** a hover in mm and a pitch, Preview, then Go.
- **Put it down:** what the arm holds goes there.
- **Find** (colour, shape), then per object:
  - **Pick + hold:** grasp, lift, hold it where the lift ended. This is the pen's pick: nothing swings behind.
  - **Pick + bin.**
  - Holding: **Put down ahead / at the point**, or **Into the bin**. The bin asks first, because the arm swings
    behind itself.

**Hold** stops a pick and holds the arm where it is. `omni_arm`'s README has the verbs. To jog, drag the tool point's
handle in the 3D view: the arrows move along one axis, the ring across the plate. Previews show as the arm's own parts,
tinted and see-through.

**The gripper in the depth (Dec 7): `arm-pen gripcal [--cube] [--apply]`.** The idea: the D435 sees the hand in the
same frames as the objects. Fit the arm's model (where the encoders put it) to what the depth sees, and the camera pose
that makes them agree removes the camera-to-arm error a pick suffers, whichever side it is on (`omni_arm.grip_fit`).
- **The run:** up to 45 tool poses over the plate (fingers down, wrist rolled ±35°, pitch 60), 3 depth frames and the
  joints each, saved to `~/omni_data/pen/gripcal_<stamp>/`. `gripfit.py <dir> --png <dir>` refits them and draws each
  pose: the depth, the points taken as the arm, the model before and after.
- **First run, bare hand (40 poses): not usable here, and not because of colour.** The fingers are white and the
  colour sees them. The Dec 7 write-up blamed black PLA, which was wrong. The cause is range: the fingers are 130–210
  mm from the D435, at its near limit, so the depth fills only 2–43% of their pixels. The wrist and forearm are out of
  view. The finger pixels that do get depth read 4–15 mm nearer than the model. A hand + floor refit (Dec 8) moves the
  camera +10.9 mm in x but leaves 5.6 mm rms on the hand. Per pose: x −4.5 ± 5.9 mm, z −22 ± 17 mm. Not applied. The
  bare hand alone is not a calibration on this pen; the touch target below is.
- **`--cube`:** the white tag cube clamped in the jaw (as for tagcal, its design pose on the finger: tagcal moved it
  0.2 mm) is what the depth fits instead. The plate must be clear: the cube is 4 cm. Not run yet. `--apply` writes
  the corrected camera into `robot_arm_pen.json` and `robot_arm_cal.json` (the old ones kept in the session dir) and
  restarts the stack.

**Dec 6 first runs, the rubber-band ball:** found every time (red round, 44 x 35 mm, x 0.35). Fixed on the way: pen.py
lost its first request (now waits for arm_node's subscription); the jaw's overload bit (its stall closed on itself at
stow) ended every tidy as unhealthy servo feedback (arm_driver now ignores the jaw's overload alone); the shoulder held
0.074 rad short of its goal under load and the task waited for ever (pick.py `sag_tol`). Then a full pick ran (over,
down, closed, bin) but **missed**: the ball stayed on the plate, pushed 3 cm, and the CAD jaw model's gap read the
empty closed jaw as 13.5 mm, "holding" (this arm's fingers meet at -1.7 deg, the model's at -9.7). Later runs: the
task's rest is the high pose in the pen (the stand's clamp is where the stow swings); the frames show the fingers
shoving the ball toward the robot during the descent, before the close (open: the descent's real path vs the ball,
the joint log `hw.csv` of one try). The camera check after a pick (`grab`) confirms the plate.

**The grip from the jaw's own current (Dec 6), the servo over the CAD.** `arm-pen jaw` cycles only the jaw (open 60
deg, close to -10 deg, past where the fingers meet) at grip_torque 500 / 300 / 200, logs /arm/servo's jaw at 50 Hz to
`~/omni_data/pen/jaw_*.csv`, fits `omni_arm.jaw_grip` and writes `~/.omni_armbench/jaw_cal.json` (arm_node reads it:
hardware.launch.py `jaw_cal_path`) and `jaw_cal.json` here. Measured, twice: closed on nothing -1.7 deg (-1.3 at 200),
open 59.4 deg, moving freely 20 mA median / ~32 mA p95, stalled closed 114 / 250-260 / 432 mA at 200 / 300 / 500 (the
torque limit sets it). Threshold 118 mA (fitted at 300; holds at 500, not at 200). Every empty close crossed it only at
the closed position (-1.1 to -1.7 deg): no false contact. The pick: held = the current climbed over it with the jaw
more than 3 deg short of closed; dropped = the jaw closed all the way. `arm-pen jawtest [s]` opens the jaw, waits for a
hand to put something between the fingers (or not), closes and reports; empty: "empty", jaw -1.8 deg, 422 mA.
To check with an object in the fingers.

**Contact on the other joints, from their current (Dec 6).** The driver's load model (design.md 4.5, `omni_cpp`
arm_load) predicts each joint's motor torque from gravity, inertia and friction; what it can't explain is an outside
torque, and a joint over its threshold for 4 cycles is strained: a guarded motion stops and backs off (the reflex).
`arm-pen loadcal` calibrates it with no one there (arm_node `cal_load` with `free`: 24 holds approached from both sides
and constant-speed sweeps of each joint, inside `pen.PEN_BOX`: pan ±35°, lift no further back than -45° for the
stand's clamp; the jaw 3° short of where it meets), ~10 min (`--quick`: ~4 min, 8 holds, too few to set thresholds
well). A pass (held-out still error under 0.15 N m) writes `~/.omni_armbench/arm_load_model.json`; the driver rereads
it and arms the reflex. Measured on this arm (full run, 3643 records): the current model beats duty; held-out still
error 0.14 N m rms (lift 0.26, elbow 0.17, the rest under 0.04) against 0.47 for the nominal model; thresholds still /
moving lift 0.78 / 1.43 N m, elbow 0.50 / 0.96, pan, flex and roll 0.10 / 0.15. At the fingers that is roughly 2.5 N
still and 5 N moving on lift and elbow, under 1 N sideways on pan.

What the first runs showed (the `contact --moves` tour, logged from /arm/servo at 50 Hz): the servos lag a fast goal by
20–30° (they are saturated, so their current says little then), and they catch up for 0.2–0.3 s after the goal stops
(up to 0.8 N m unexplained in the first 0.2 s, ~0 from then on). The detector judged a joint by its still threshold as
soon as its own goal stopped, and at a motion's start (goal speed still under the moving cut), so it tripped at almost
every stop. Now the whole arm uses the moving thresholds while any joint moves or accelerates and for `strain_settle`
(0.3 s) after. Settled, the servos hold up to 1.4° off their goals, so the deflection cue (sim value 0.7°) tripped on
nobody's push; it is 2° now and fires only on a joint that reached its goal first. Result on the final driver: 5 tours, 0 false
contacts (3 on the quick calibration, whose moving margins were thin, 2 on the full one, peaks about a third of each
threshold).

- `ros/omni.sh arm-pen loadcal [--quick]`: the calibration (runs the arm through its box: keep hands off).
- `ros/omni.sh arm-pen contact --moves`: a tour at the tidy's speed, no one touching; peaks against thresholds.
- `ros/omni.sh arm-pen contact 30`: 30 s live: push or block the arm, each strained joint is printed with its torque
  and the tool force. Not tried yet: pushes need a person.

**The camera ↔ arm calibration from a tag cube (Dec 6; first run Dec 7, below).** This replaces the ruler.

**The Dec 7 run** (session `~/omni_data/pen/tagcal_20261207_184058`; the arm on a table, nothing under its reach):
- **Preflight:** `arm-pen tagcheck [a,b,c,d,e]` moves to a pose (`_` keeps a joint) and prints where each tag is seen
  against where the config puts it. The first check missed by 213 px.
- **Coarse stage:** tagchecks with the roll, pan, elbow and flex varied (`python tagcal.py coarse <tagcheck JSONs>`)
  pinned it in 12 views (3.8 px): **the wrist roll's encoder zero sits +94.7° from the model's**, and the camera is
  within 5 mm / 1.3° of the config. The coarse config (`robot_arm_pen.json` for the run; Dec 6's kept as
  `robot_arm_pen_dec6.json`) is what the stack and the planner ran on. Ball and square-block picks can't show a 90°
  roll error.
- **The run:** 90 poses in ~8 min, 89 recorded. The corner check across a pose's 3 frames was 0.5 px and dropped 73
  of 119 sightings at still poses (real corner noise is 0.5–1 px). It is 1.5 px now (`tagcal.MAX_SPREAD_PX`): 80 views,
  117 tags.
- **Result:** rms 1.086 px (just over the 1 px limit; ~1 px is the real noise floor) and tool sigma 0.69 mm.
  - Zeros on top of the coarse: lift −1.85°, elbow −0.54°, wrist +1.08°, roll −0.97°.
  - Sag °/N m: lift 1.18, elbow 0.38, wrist −0.75. Without the sag model the rms is 1.17 px.
  - Camera 7.8 mm / 1.25° from the coarse; cube 0.24 mm.
  - At the floor grasps the tool moves 3.5 mm down against the drawing.
  - Written with `--write` (marked not passed) to `robot_arm_cal.json` and, lowered, `robot_arm_pen.json`.
  - **Installed since Dec 7 evening: the same session re-solved with the board-measured lens** (see the D435's optics
    below): 79 views, rms 1.14 px, tool sigma 0.69 mm; zeros lift −2.25°, elbow −0.43°, wrist +1.06°, roll −0.99°;
    sag lift 1.30, elbow 0.16, wrist −0.64. The factory-lens numbers above are its predecessor.
- **Checks:**
  - **Two random halves of the views** agree to 0.6–0.7 mm (median, max 1.35) at the floor grasps.
  - **8 fresh poses** (planner seed 7) are predicted within 0–4 px with the fitted sag and 12–22 px without, all
    downward.
  - **The sag is real (3–5 mm at the cube), and omni_arm's kinematics doesn't apply it yet** (`arm.compliance` is
    stored; the driver's load model is where it would act).
  - **Fitting the lens too** lowers the rms only to 1.05 px but claims cy +3.2%, moving the tool 2.5–3 mm: the
    lens/tilt degeneracy. The board settled it (below): the lens differs, but not as the cube's fit claimed.
- **Repeatability (four runs, same start config, each solved by the same code):**
  - **The fingertip at the floor grasps, in the camera's frame** (what a pick uses):
    - Runs 1–3 (identical procedure) agree to 0.2–0.37 mm median (0.55 max).
    - Run 4 (2 s wait, 5 frames) sits 0.5–0.8 mm from them (1.24 max).
    - Each run is within 0.21 mm median (0.71 max) of the mean of all four.
  - **In base_link**, 0.8–3.4 mm: the camera's place on base_link trades against the zeros (its height spans
    133.1–137.0 mm).
  - **Individual numbers don't repeat; their combined prediction does:**
    - Lift sag 0.04–1.26 °/N m and elbow sag 0.38–1.93 trade against each other.
    - The lift zero spans −0.6° to −2.05°.
    - Rms 1.06–1.13 px, tool sigma 0.69 mm every time.
- **Vibration:** at 0.4 s after the encoders settle, the cube still wobbles. Frame-to-frame corner jitter is 0.55–0.62
  px peak to peak (runs 1–3 and run 4's early burst), and 0.36 px at 2 s (5 frames).
  - The wobble is centred on the final position: the averaged corners move only 0.07 px median between 0.4 s and 2 s,
    and run 4's rms is no better (1.13 px).
  - The ~1 px residual is therefore something else: servo positioning (backlash, deadband) or the lens.
  - `arm-pen tagcal --still 2.0 --frames 5 --early` repeats the test.
- **Pose 39 of the plan** strains the pan (+0.17 N m) in every run, so the driver backs off: something resists it there
  (a cable?).
- **First pick with the calibration (Dec 7 evening, a flat plate under the D435):**
  - `arm-pen touch` (dry) measured the plate 20 mm over the installed floor and tilted 1.25°, so `pen_config.py
    --drop 77.7` lowered the config onto it; the plate then read within ±2 mm of z 0 over the pick strip.
  - `find` saw the rubber-band ball at (0.350, +0.035), 62 × 28 × 46 mm.
  - `pick 1` went over, refined, descended and closed on it (47 mm), lifted it off the plate, and the camera found the
    plate empty.
  - Fernando stopped it on the way to the bin, because there are obstacles behind the arm. `pick` and `grab` both end
    at the bin, so a pen pick that holds needs a new option. `touch --go` is not run yet.
`tag_cube/tag_cube.py` draws a 40 mm white PLA cube that slides onto the fixed jaw's finger and is clamped by the
moving jaw: a keyed socket, no screws. Print it end face down. Three tag36h11 tags, **ids 101 (+y), 102 (−y) and 103
(outer face, opposite the jaw)**, go in 0.4 mm recesses. Each tag's TOP edge sits at its recess's notch, toward the
entry face, which carries the labels. The tags are on the faces the riser D435 can see; the end face stays plain for a
future wrist camera. `tag_cube/tags_pdf.py` writes `out/tag_cube_tags.pdf`: print it at 100% on a laser printer,
check both 100 mm bars and cut on the 37.5 mm marks. `out/tag_cube_geometry.json` holds the cube's pose on the gripper
and the tags' poses on the cube, and is what the solver reads.

- `ros/omni.sh arm-pen tagcal [poses] [--cube-kg 0.04]` (unattended, cube on, hands off; ~90 poses):
  - It plans poses where the cube is clear and every visible tag is ≥ 30 px across. They lie inside `tagcal.TAGCAL_BOX`,
    which is `PEN_BOX` with lift allowed up to +80° forward, as the picks already use: the D435 sees only a low wedge
    over the plate.
  - Each pose is approached from 4° before it on every joint and settled. At each, the raw 1280×720 colour (from
    `d435_bridge.py`'s snapshot port 5773), the encoder angles and the detected corners go to
    `~/omni_data/pen/tagcal_*`.
  - The solve is `omni_calib.arm_calib.calibrate_arm`: zeros, links, sag, camera and the cube's seat, on corner
    reprojection with the cube's mass in gravity. It passes at rms < 1 px and tool sigma < 1 mm at the floor grasps.
  - A pass writes `robot_arm_cal.json`, which `pen_config.py` and `d435_bridge.py --probe` then use instead of
    `robot_arm_d435.json`. The next `arm_pen.cmd` lowers it to the probed plate as before.
  - `python tagcal.py solve <dir> [--write]` re-solves a session; `python tagcal.py selftest` checks the solver on
    synthetic truth (0.3 px, tool error ≤ 0.3 mm against a drawing 22–28 mm off).
  - **Robustness (Dec 7, selftest with errors the solver doesn't model; fingertip error at the floor grasps, median /
    max):**
    - **Tags glued 0.5 mm / 1° off** (1σ) cost 0.85 / 1.31 mm and failed the 1 px check while the solver took the tags
      as drawn. It now fits each tag's place on its face (`arm_calib` fit group `tag`): 0.15 / 0.19 mm.
    - **Encoder steps, 0.1° play and 1° bubbles** cost under 0.2 mm.
    - **The camera's lens values off by 0.5%** are the largest term left: 0.7 / 1.2 mm, all errors together 0.8 / 1.5 mm.
    - **Fitting them in the solve as well** (`--fit-intr`) isn't reliable: the cube stays in the image's low wedge, so
      the image centre trades against the camera's tilt. It helped on 3 of 6 draws and made one worse (0.8 → 1.4 mm).
    - **The planner** now also walks out to views that see two tags at once (30 of 90), which ties the tags together;
      it helps little once the tags are fitted.
- **The D435's optics, `d435_optics.py` (Dec 7; selfcal and the lens run on the camera, depthcheck/tare not yet).**
  It runs on Windows in the realsense venv (`C:\Users\ferna\.venvs\realsense`: OpenCV with ChArUco, pyrealsense2
  2.59) and writes to `C:/Users/ferna/omni_data/optics/`. The first two steps take frames from the bridge's snapshot
  port, so the pen must be running; the last needs the bridge stopped. Each step can be skipped. Suggested order:
  depth, then lens, then `tagcal`, then `touch`.
  - **The board:** `d435_optics.py board` writes `out/charuco_board.pdf`, a 7×9 ChArUco with 25.4 mm squares
    (`DICT_5X5_100`). Print it at 100% on the laser printer and glue it flat on stiff board. Measure 6 squares across
    with calipers and pass `--square-mm` (that ÷ 6).
  - **The colour lens:** `d435_optics.py intrinsics [--n 40] [--write]`.
    - Move the board through the whole image, 0.25–0.8 m away and tilted. A view is kept when the board is still, at
      least 20 corners are seen and its place, size or tilt is new.
    - It fits fx, fy, cx, cy, k1, k2, p1 and p2, and compares them with the factory's: how far each is from the
      factory value in units of the fit's own uncertainty, and how many pixels the change moves.
    - The residuals don't decide: refitting each view's pose under the factory lens hides most of a lens error.
    - `--write` keeps the result as `d435_colour_intrinsics.json`, which `tagcal.camera_from_info` then uses.
  - **The depth against the colour:** `d435_optics.py depthcheck`, with the board flat on the plate and the arm high.
    - The board's pose comes from the colour image (its known squares, with the measured lens when written). The
      factory depth-to-colour extrinsic carries it into the depth frame, where it is compared with the depth at the
      same points.
    - It reports the depth's bias in mm and in % of range, and prints the tare ground truth: the board plane's depth
      on the depth camera's axis.
  - **The camera's own calibration** (bridge stopped):
    - `d435_optics.py selfcal [--write]` runs Intel's on-chip calibration and prints its health (Intel's guidance:
      under 0.25 fine, over 0.75 recalibrate).
    - `d435_optics.py tare --mm G [--write]` takes G, the ground truth from `depthcheck`.
    - Both save the camera's current table first; `restore FILE` puts it back and `restore factory` resets it.
    - Intel's tare procedure faces the target head-on, and the plate is seen 30° down. Keep a tare only if a second
      `depthcheck` shows a smaller bias.
  - **Run on the pen's D435 (Dec 7):**
    - **selfcal:** health −0.247, fine by Intel's guidance; not written. The table before it is in
      `optics/d435_table_20261207_202950_before_selfcal.json`.
    - **Lens:** 40 board views (`optics/intr_20261207_203143`), rms 0.50 px against 0.60 px for the factory's.
      - **The measured lens:** fx 917.6, fy 917.9, cx 648.3, cy 364.5. That is fx −0.7% and cy +1.65% from the factory,
        4.2σ.
      - **The factory reports no distortion for the colour stream; the board finds k1 +0.084, k2 −0.188** (±0.003 /
        0.005). Together the differences move pixels up to 28 px at the corners (21 px in the lower half).
      - Written: `d435_colour_intrinsics.json` (delete it to go back to the factory's).
      - The square size doesn't enter the lens; it only matters for depthcheck.
    - **The four tagcal runs re-solved with it:**
      - Rms 1.01–1.14 px against 1.06–1.13 with the factory's: the cube can't tell the two lenses apart.
      - It moves the fingertip at the floor grasps 1.6 mm median (2.1 max) in the camera's frame, the same in every
        run.
      - Repeatability: 0.31 mm median (0.89 max) from the mean of the four, against 0.21 / 0.71.
      - The 8 fresh poses: within 0–6 px with the sag.
    - **Only the calibration uses the colour lens.** The bridge registers the colour to the depth stream, and find's
      3D points come from the depth, so the pick's own projection is unchanged. The lens enters only through the
      camera pose tagcal fits.
    - **The floor grasps lie low in the image, where the cube never goes.** Taking the board's 0.5 px fit there over
      the cube's extrapolation is the reason for the change. A grab or touch on a surface is what would confirm it.
  - **Checks without the camera:** `python -m pytest -q test_d435_optics.py` in the realsense venv. It renders the
    board through a known camera: a lens 5 px off is flagged at 5.8σ, and a planted 1.0% depth error is found
    (0.89%).
- `ros/omni.sh arm-pen touch [spots] [--go] [--old-cfg FILE]` checks the model with the fixed fingertip:
  - It touches the plate at up to 12 spots in x 0.27–0.39, y ±0.08, fingers down and the jaw open. It comes down in
    1 mm steps to 3 mm over the predicted plate, then in 0.25 mm steps, each settled.
  - The touch is the last step before the encoders stop following the goal; a tool force over 3 N stops it as a safety
    limit.
  - At each touch it reports the fingertip's height over the plate the D435 measures, through each model's own camera,
    for the running config and the old one (by default the last tagcal session's `config.json`).
  - Without `--go` it only plans and measures the plate. With `--go` it swaps in a copy of `robot_arm_pen.json` with
    the floor keep-out 15 mm lower and restarts the robot step through the console (8090), then restores both.
  - Results go to `~/omni_data/pen/touch_*.json`.

**Short picks, and the calibration scheme (Dec 8).** Picks went about 1 cm short and Fernando asked which to trust,
the servos or the RealSense. What was found:
- **Find's centre was short along the view.** It used the middle of the footprint, but the camera sees only an
  object's near side, so that middle sits short. Measured on synthetic depth through the pen camera:

  | Object | Before | After (clean) | After (noise) |
  | --- | --- | --- | --- |
  | Ball, r 22 mm | −10.7 mm | −2.4 mm | −3.4 mm |
  | Ball, r 15 mm | −6.9 mm | −2.2 mm | — |
  | Cube, 40 mm | −5.2 mm | −0.7 mm | −0.9 mm |
  | Cube, 25 mm | −3.6 mm | −0.6 mm | — |

  The real ball's 44 × 35 mm footprint fits this picture. Fixed in `omni_arm.floor_vision`: the centre is now the
  middle of the object's top cap along the view (`_along_top`).
- **The tags are the right size.** With the links fixed, tagcal's rms is lowest at scale 1.00 (1.656 px, against 1.83
  px at ±2%). With the links free, scale is not observable: it trades against the camera's height, 1.4 mm per 1%.
- **The bare gripper is not enough** (see gripcal above), and **neither the servos nor the RealSense should be trusted
  alone.** The touch target ties them together.

The scheme, in order:
1. **`arm-pen tagcal`** (cube on the finger), as before. It now also saves each pose's depth
   (`pose_NNN_depth.npz`). The solve then runs **`tagcal_depth.py`**: on the same cube at the same moment, the depth's
   faces are compared with the pose the colour's tags give. The result is the depth's shift and scale against the
   colour, with the error along the view at 150 and 250 mm. A tag-size or depth-scale error shows up here.
   `python tagcal_depth.py <dir>` reruns it, and `python tagcal_depth.py selftest` checks it on synthetic data.
2. **The touch target** (`cal_target/`, its README): a white print on the floor with tags for the colour, flat tops
   at 5, 20, 35 and 50 mm for the depth, and a cone socket in each post for the fixed fingertip. Run it in the
   session's order:
   - `ros/omni.sh arm-pen target new` starts a session in `~/omni_data/pen/target_<stamp>/`.
   - **`arm_target.cmd`** (double-click) runs the whole thing in one window: a new session or the latest, `place`
     rounds, then `solve --apply`.
   - Lay the target flat ahead, its CAMERA edge toward the arm, with its middle at x 0.34–0.36 m (farther, the far posts are out of reach), turned 0–25°. Then run
     `ros/omni.sh arm-pen target place`, which does the following:
     - The arm goes high, opens its jaw and looks: tags and depth. It prints where the config's camera puts the target.
     - Hold the arm and press Enter; the torque goes off.
     - For each post, seat the fixed fingertip in its socket with the fingers roughly straight down, hold it still and
       press Enter (`s` skips a post). Each touch prints the arm's seat against the camera's socket.
     - Press Enter again; the torque comes on, the arm goes high and looks again. If the target moved more than 1 mm,
       that place's touches are dropped.
   - Run `target place` at 3–4 places (9 or more touches).
   - `ros/omni.sh arm-pen target solve [--apply]` runs `target_cal.py`. In the report:
     - Each place: the depth's fit to the target's mesh (point-to-plane ICP, from the colour's pose), the depth
       against the colour, and the floor by the camera.
     - With 3 touches, the floor by the arm (the target's bottom from its sockets): height and tilt.
     - Each touch: arm − camera.
     - The camera pose in base_link that best fits the touches (Kabsch), and what that moves at the picks.
   - The fit passes at under 2 mm rms with 2 or more places. `--apply` then writes the camera into
     `robot_arm_pen.json` and `robot_arm_cal.json` (the old ones are kept in the session) and restarts the stack.
     `python target_cal.py <dir>` reruns the solve.
   - Only the camera is fitted; the arm's zeros stay tagcal's. The touches tie the depth camera to the arm's own
     account of its fingertip (encoders through the model), which is exactly the mapping a pick uses. Whatever is
     wrong, camera or model, this pick-area mapping comes out right.
   - **Self-test** (`python target_cal.py selftest`, `test_target_cal.py`): synthetic sessions with the camera about
     11 mm and 1–2° off, rendered depth, and touches 0.5 mm off each way. Over 8 draws with 4 places, the camera comes
     back to within 0.46 mm median (0.65 max) at the picks; with 3 places, 0.60 (0.75). The ICP drops depth points at
     the floor: the floor beside the plate had pulled its near wall and left 1.5 mm.
3. **Pick trials** at 25% speed from the console's Arm page (pick, then hold; never the bin on the pen).

**Dec 8 morning: the cube run, installed automatically, then checked live.**
- **`arm-pen tagcal` now installs itself on a pass.** The session's `robot_arm_pen_cal.json` becomes `robot_arm_pen.json` (the first old one kept as `before_robot_arm_pen.json` in the session) and the stack restarts. `arm-pen calinstall [DIR] [--apply]` re-solves a session and installs it (`--apply`: even on a fail).
- **The pass bar is now 1.5 px (was 1 px).** No run on this arm went under 1.06 px, so 1 px kept every good calibration out. A pass also needs the cube three ways to agree: the calibrated model within 2 mm of the tags and 4 mm of the depth (medians, `tagcal.PASS_AGREE_MM`).
- **What gets installed is the fit without sag.** omni_arm's kinematics applies no sag. The sag fit's config, used that way, missed the tags by 7.3 mm (the model held the cube higher than it hangs); the no-sag fit missed by 0.9 mm. Converting a fit into a config loses nothing. The sag fit is still reported, but not installed.
- **The run** (`tagcal_20261208_081916`, 89 poses, 87 used): rms 1.26 px without sag (1.20 with), tool sigma 0.71 mm.
  - **Model, tags and depth on the cube's centre:**

    | Pair | Before (installed Dec 7) | After |
    | --- | --- | --- |
    | Model vs tags | 9.9 mm | 0.9 mm |
    | Model vs depth | 11.4 mm | 2.7 mm |
    | Tags vs depth | 2.8 mm | 2.8 mm |

    The Dec 7 calibration had drifted: re-solving Dec 7's sessions puts the camera about 0.85° less turned than today's data does, so it was probably bumped.
  - **Depth against colour on the faces:** 0.3 mm along the view, scale +0.03%. The depth scale and the tag size are right.
  - **The official SO-101 model** (TheRobotStudio's `so101_new_calib.xml`): the fit moves its links by under 1 mm and 0.33°, except one 3.2 mm shift on the upper arm, likely the droop the no-sag fit absorbs.
- **`arm-pen cubecheck [poses]`: the live check.** It commands the cube to fresh poses (a new random plan, nothing fitted). At each, it compares where the installed config puts the cube (at the commanded joints and at the measured ones) with where the tags and the depth find it (`tagcal.check`).
  - **First run, 12 poses** (`cubecheck_20261208_084521`), medians (90% within):

    | Pair | Median | 90% within |
    | --- | --- | --- |
    | Commanded vs tags | 2.3 mm | 3.1 mm |
    | Commanded vs depth | 3.7 mm | 6.9 mm |
    | Measured vs tags | 1.7 mm | 2.6 mm |
    | Measured vs depth | 3.3 mm | 5.8 mm |
    | Tags vs depth | 3.0 mm | 5.0 mm |

  - Passed. On the cube, the depth's own noise is now the largest term: the cube is 4 cm, at 16–30 cm from the D435.
- **`--low` (tagcal and cubecheck): the cube down at the floor grasps.** The cube runs never went where a pick
  grasps, because the config's floor kept them above the plate. With the plate gone, the D435 sees nothing under the
  reach: no surface at x 0.30–0.54 m down to 10–30 cm below the old plate.
  - **How it works:** `--low` swaps in `tagcal.low_config` for the run, with the floor keep-out at −6 cm and the stand
    kept as a box behind x 0.30. A third of the poses aim at the grasps (fingers 60–100° down, the tool at x
    0.30–0.42, y ±0.08, down to 3 cm under the old floor).
  - **Afterwards:** it puts the pen's config back, first thing in cleanup and again at exit.
  - **The plan:** 90 poses, 30 low, with the cube down to 34 mm below the old floor.
  - **The low run** (`tagcal_20261208_103516`, 89 poses, 84 views used): passed and installed. rms 1.42 px without
    sag (1.30 with), tool sigma 0.69 mm. The zeros moved under 0.7° from the morning's run.
    - **The cube went less low than planned:** its centre reached 12 mm under the old floor, not 34 mm. The
      deepest poses were refused or out of the camera's view.
    - **Model, tags and depth by cube height** (medians, in-sample):

      | Cube centre | Poses | Model vs tags | Model vs depth | Tags vs depth |
      | --- | --- | --- | --- | --- |
      | Under the old floor | 8 | 0.7 mm | 3.0 mm | 2.8 mm |
      | 0–5 cm | 40 | 0.8 mm | 2.5 mm | 2.3 mm |
      | Above 5 cm | 37 | 1.8 mm | 2.7 mm | 2.2 mm |

  - **The live check after it** (`cubecheck_20261208_105036`, 12 fresh poses, 4 aimed low): passed.

    | Pair | Median | 90% within |
    | --- | --- | --- |
    | Commanded vs tags | 1.2 mm | 2.0 mm |
    | Commanded vs depth | 2.1 mm | 3.2 mm |
    | Measured vs tags | 1.1 mm | 1.8 mm |
    | Measured vs depth | 1.8 mm | 3.3 mm |
    | Tags vs depth | 1.5 mm | 3.3 mm |

    Its single pose below the old floor: 0.8 mm to the tags, 3.1 mm to the depth.
  - **Two fixes got it running:**
    - **A restarted arm_node answers nothing for its first 40–60 s.** Its first state works out
      `pick.reach_band`, about 0.5 s for each of 100 x positions (py-spy). It also numbers its events from 1
      again. `pen.restart_stack` now waits up to 180 s, re-sends `hold` until a new `holding` event comes back
      (events matched by number and time), and makes a new publisher every third try.
    - **The exit hook put the pre-run config back over the install** (the first low run's calibration was undone
      this way). `put_back` now runs once, then disarms.
  - **Earlier tries:** the first (`tagcal_20261208_090646`) was cut short when the arm was switched off. Its
    interrupt left the low copy in place; the config was restored by hand, and the cleanup is fixed.

**Dec 8 afternoon: what limits the cube runs, and the joint correction.**
- **The error budget** (the low run and its live checks):

  | Source | Measured | At the cube |
  | --- | --- | --- |
  | Tag corners on a still arm, frame to frame | 0.24 px rms (1,700 corners) | ~0.1 mm across, ~0.3 mm along the view (est) |
  | Servo stop: measured minus commanded | median ~1 encoder count (0.08–0.11°), 90% within 0.2–0.25° | ~0.5–0.8 mm on a commanded pose |
  | Encoder resolution | 0.088° | ~0.15 mm |
  | The arm model (the fit's residual) | 0.97 px per view (median) against 0.24 px of jitter | ~1 mm |
  | Tags vs depth (no arm involved) | 1.5–3 mm (median) | the floor of the three-way check |

  The camera is not the limit. Most of the fit's residual was the arm doing something the model didn't describe.
- **`joint_error_study.py`** fits richer models of the joints and scores each on poses it never saw: 5-fold within
  a session, the session's live check, and one session's fit on the other session's poses. The cube centre
  against its tags (median mm):

  | Model | Held out (low run / morning) | Its live check | Fit on the other session: its poses, its live check (low / morning) |
  | --- | --- | --- | --- |
  | Plain (what was installed) | 0.87 / 0.96 | 1.09 / 1.38 | 1.14, 1.02 / 1.02, 1.62 |
  | + sag | 0.76 / 0.84 | 0.58 / 1.11 | 1.12, 0.87 / 1.00, 1.10 |
  | **+ each joint's sin q, cos q** | **0.56 / 0.71** | **0.48 / 0.94** | **0.90, 0.92 / 0.82, 0.88** |
  | + the 2x harmonics too | 0.54 / 0.77 | 0.50 / 1.05 | 0.84, 0.85 / 0.87, 1.05 |
  | + sag and 1x, 2x | 0.51 / 0.72 | 0.47 / 1.26 | 1.14, 1.05 / 0.92, 1.02 |

  - **The 1x terms win steadily,** 0.3–0.5 mm better than the plain fit everywhere, also across sessions. The sag
    adds nothing over them: a 1x term takes up the sag's shape. The 2x terms fit noise. Their weights differ between
    sessions because they trade with the zeros and links; the predictions are what the poses pin. Pan's terms repeat
    (sin +0.9°, sin 2x −0.45°), so pan's encoder is likely non-linear (unconfirmed).
  - **Installed since Dec 8:** `tagcal.solve` fits `INSTALL_BASIS` (`omni_calib.arm_calib.harmonics(1)`, the solver's
    new `joint_basis`). `apply_to_config` writes the weights as `arm.joint_correction`.
    - omni_arm maps the servos' angles to true ones with it (`ArmKinematics.to_true` / `to_servo`; also
      `arm.compliance`, a sag, if a config has one).
    - arm_brain applies the maps at its boundary: `/arm/hw` and `/arm/joint_states` in, every `/arm/motion` out.
    - Without either key, nothing changes.
  - **Reinstalled on the low run** (`tagcal_20261208_103516`): 1.16 px (1.42 plain), the cube 0.5 mm from its tags
    (calibrated vs tags, in-sample).
  - **Live check after it** (`cubecheck_20261208_124622`, 12 fresh poses, 4 aimed low): passed.

    | Pair | Before (10:50, plain) | After (joint correction) |
    | --- | --- | --- |
    | Measured vs tags | 1.1 mm | 0.7 mm |
    | Commanded vs tags | 1.2 mm | 1.3 mm |
    | Measured vs depth | 1.8 mm | 2.5 mm |
    | Tags vs depth | 1.5 mm | 3.0 mm |

    The model now knows where the arm is better. Where it goes on command is now limited by the servos' stop (~1
    count). The depth's spread on these 12 poses (tags vs depth 3.0 mm) is the depth, not the arm.
- **Gotchas found on the way:**
  - **Old session configs carry a stale `arm.compliance`.** The morning's first install (the sag fit) left it
    behind, and nothing read it until now. `tagcal.as_run` drops it when re-analysing a session.
  - **`/arm/servo`'s goal is in servo angles.** pen.py compares it with `servo_rad(q)` (`goto_settled`). Comparing
    it with the true angles skipped every pose once the correction was installed.
  - **Stop pen.py with an interrupt (`stopmine`), never by killing its wrapper.** A kill skips its cleanup and
    leaves the low copy installed. It happened once and was restored from the live check's `config.json`.

**Where things can be picked: a thin strip.** The fingers-down grasp reaches x 0.26–0.365 m (base_link, the robot's
centre; the pan axis is at x 0.179) and the D435 sees the floor from x 0.311 m. So objects go **x 0.32–0.36 m**, i.e.
~14–18 cm in front of the pan axis or ~12–16 cm in front of the D435's glass, within ±6 cm of the centreline. On the
robot the base looks from 10 cm back and creeps in; the pen can't. A find shows anything farther, a pick then ends
`out_of_reach` and says where it is. Blocks of 2–4 cm in saturated colours on a plain matte surface first.

1. **Calibrate the arm** (above) and check each joint's direction.
2. **The camera and the mount** (the arm off): `C:\Users\ferna\.venvs\realsense\Scripts\python.exe d435_bridge.py
   --probe` prints the camera, its USB (it wants 3.x), the frame rate and a floor fit: the camera's height over the
   surface and its tilt against the robot's config, and how far to raise or lower the surface. `--save <folder>` keeps a
   depth and a colour PNG.
3. **Start:** `arm_pen.cmd` (the servo relay, the D435 bridge and `omni.sh arm-bench --pen`); the console at
   `http://localhost:8090/#arm` as for the bench.
4. **Picks from a WSL terminal:** `ros/omni.sh arm-pen find --color red` lists the candidates (base_link) and saves the
   annotated picture to `~/omni_data/pen/`; `arm-pen pick 3` picks one; `arm-pen trials 10 --color red` is the attended
   test: place a thing, Enter, it finds and picks, you say whether it is really in the bin, each row in
   `~/omni_data/pen/trials_*.csv`. `arm-pen stop` stows. The real arm has no wrist camera: the grasp goes down on the
   depth's spot after 1.5 s without a wrist frame.
5. **The bin:** the drop pose is the robot's (behind the arm, over its 12 x 12 cm bin at riser height); put a box
   there or the object drops onto the spacer.

Checks without hardware: `python -m pytest -q test_d435_bridge.py` (the mount fit, realsense or sim venv) and
`ros/src/omni_arm/test/test_pen.py` (the link and the fixed-base task on synthetic D435 depth).

## Build and flash

Set `PLATFORMIO_WORKSPACE_DIR` outside Dropbox so PlatformIO lock files succeed:

```powershell
cd characterization\arm\esp8266_bridge
$env:PLATFORMIO_WORKSPACE_DIR = "$env:USERPROFILE\pio_ws\char_arm"
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -t upload --upload-port COM14
```

## Run the GUI & tests

```powershell
cd characterization\arm
C:\Users\ferna\.venvs\omni-robot-sim\Scripts\python.exe servo_gui.py --port COM14
C:\Users\ferna\.venvs\omni-robot-sim\Scripts\python.exe -m pytest -q test_arm_bridge.py
```
