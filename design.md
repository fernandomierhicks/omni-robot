# Omni Robot — Design Baseline

The current design only: what the robot is, what it runs, what it should do and what is open. Rewritten Nov 1, compressed Nov 7, 17 and 30, and on Dec 5, 2026 around `cad/v17` and its simulation `simulation/v13 final`. Focus: the arm robot; catch is paused.

**Rules of the road.**

- State the baseline only. A change rewrites its section in place (the choice, why, the decisive evidence, what is uncertain), updates `Start here` if the status changes and adds one line to section 9. Run tables, narratives, procedures and debugging go in subsystem READMEs and study results (section 6). Stay under ~4,000 words.
- Separate **adopted**, **proposed**, **implemented (sim)** and **paused**; label simulation, hardware measurements, estimates **(est)** and physical checks **VERIFY**. Older scores do not validate a changed robot.
- Before removing substantive material, append it to [design full history.md](design%20full%20history.md) (append-only). Superseded sim and CAD versions live in [`archive/`](archive/README.md).

**History.** The latest full snapshot is **"December 4, 2026 — design.md snapshot before the v13 final compression"** in the history: the Dec 1–4 bring-up in full (CAN silences, the watchdog, the black box and SD logger, the Pi's load, the offload bench, grip and vibration), power and harness decisions, the full decision log to Dec 4. Earlier: the Nov 30, Nov 17 and Nov 7 snapshots and Appendix B; `§1–31` in code means the history's sections, legacy `design.md 10–16` its Appendix A. Section numbers are unchanged since Nov 7.

## Start here

- **The robot:** an X4 omni base with sprung pods, AK40-10 drives, an RPLIDAR A2M8, a BNO085, an SO-101 arm with a rear bin, a RealSense D435 on the arm riser, a 6S pack, a Teensy 4.1 and a GMKtec M5 Ultra. It tidies floor objects, maps and navigates a home by itself, and has a face, voice and feelings.
- **Baseline CAD: [`cad/v18`](cad/v18/README.md)** (Dec 6): v17's mid deck, a 10 mm grid floor 2 and holders for every device, with the Dec 1 springs, **the pack on the deck's top** and the converters under it (its README lists what to reprint). Not printable as a whole robot yet: the arm's stow and the bumper are open (4.4).
- **Baseline sim: [`simulation/v13 final`](simulation/v13%20final/README.md)**: the v17 robot (v18 moved only the pack and converters: not yet in it) as a layer on v11's engine, which runs the robot's own firmware and ROS stack, scored in a dynamic copy of the real house (3).
- **The temporary robot (while parts arrive):** what Fernando drives today is a partial build: the printed v16 first floor (deck, pods, motors, fins), a placeholder second floor with a **Pi 4** instead of the M5 Ultra, **no arm**, and the lidar, D435 and IMU on a **temporary mount** (`cad/v16/lidar_d435_mount`: the D435 under the lidar, 15° down), 5.99 kg. Its TF follows that mount and `simulation/v12 as built` models it. Its grip, vibration and Pi load are hardware facts; its geometry and computer are not the baseline, so don't tune the baseline to them.
- **Built and measured (hardware):** the Teensy on protocol 12 driving the four AK40-10s on CAN from the robot's ROS nodes, RC to 3.6 m/s, Go To at 0.6 m/s on the Pi, the BNO085, the A2M8 under the robot's own driver, the black box, the SD flight log, the pack on the INA3221. No validated robot exists.
- **Paused by Fernando:** the catch payload and the real-camera ball benches, until stereo global-shutter colour cameras and a mobile robot exist.
- **Next:** the first real arm (~Dec 6); the e-stop and pack wired as built; the M5 Ultra in place of the Pi; navigate-then-tidy on the real robot (8).

## 1. Goal

A mostly printed indoor home robot with omnidirectional driving, lidar SLAM, navigation, RC and browser control, a face and voice, and swappable payloads. **The immediate build is the SO-101 arm robot that tidies floor objects.** The parked catch payload catches a 74 mm foam ball and returns it to a thrower 6–7 m away. The robot's own code runs in simulation before physical validation; first real runs and flashes are attended; measurements feed back into the models.

## 2. Baseline design

Nominal cad/v18 and the v13 simulation; masses est unless weighed.

| Subsystem | Baseline |
| --- | --- |
| Base | X4, wheel centres r 146 mm; a 20 mm dovetailed deck at z 80–100 in four pieces, pods under it; bumper flush with the deck, Ø458; floor 2 a plain 10 mm plate on a 10 mm pilot grid; 9.6 kg, CG z 126 mm (est). |
| Wheels | 140 mm, two rows of six 39 mm rollers on 687 bearings; TPU treads; PLA hub on the motor's bearing and a 6804. **Grip μ ≈ 0.5 on hardwood** (measured). |
| Suspension | Sprung forks, −3/+15 mm, pivot level with the axle; two 9 × 1.0 × 30 springs per tower (~1.1 N/mm at the wheel, est), an M3 plunger, no damper. |
| Drive | 4 × AK40-10 KV170 on CAN, **servo mode**, each commanded on its own clock every 8 ms; 3.68 m/s cap; fault stop after 150 ms of silence ([ak40-10](components/ak40-10/README.md)). |
| Battery | HRB 6S 3300 mAh, 73 Wh; ramped stop at 21 V; ≈29 min typical (est). On the deck's top in the left side lens (v18), strapped, out sideways without flipping the robot. |
| Arm | SO-101 on the arm tower (v18 Dec 6: x 102–206, base z 216 in CAD; the robot code still has the old mount, 6.1 higher); finger pads, rear bin; floor reach ~0.26–0.35 m; 0.03–0.09 kg at reach (est). |
| Camera | **D435 under the arm's base, on its bracket in the arm tower, the only camera** (Fernando, Nov 5): landscape, 30° down. A forward IMX662 is proposed (4.12). |
| Lidar / IMU | A2M8 at x 120 mm, scan plane z 163, read by `omni_cpp rplidar_node`; BNO085 on floor 2 on the Teensy's SPI at 100 Hz. |
| Computer / MCU | GMKtec M5 Ultra (4.9). Teensy 4.1: safety, 1 kHz control, odometry, CAN, ELRS; a board-free core shared with the SIL. Carrier `pcb/v1` rev D (through-hole, not ordered). |
| Power | A rocker on floor 1 switches the pack, then a 30 A fuse, the INA226 and an XT30 block; **the e-stop on floor 2 is a signal to the Teensy**, which stops the drives. 19 V (computer) and 12 V (arm) converters; 5 V bucks per load; drives straight off the pack. Rocker rating and inrush VERIFY. |
| Interface | Robot-served web console, gamepad, TX15 RC; 5 in face, microphone, speaker. |
| Printing | PLA/PETG/TPU, no inserts; M3 pilots Ø2.9 threading at most 10 mm, Ø3.2 beyond (Dec 4: stops stripping); every part within 252 mm; devices only on reprintable holders on the grid (`cad/solidworks.md`). Colours: `cad/v16/tools/palette.py`. |

**Safety and limits.** Ramped stops; link and MCU watchdogs; low pack, a motor error or a silent motor latch `FAULT_STOP`. **Braking is the floor's grip in every mode.** **One global limit** (Fernando, Dec 5): the speed mode, slow / medium / fast = 0.8 / 1.4 / 2.0 m/s and 115 / 143 / 172°/s, from the RC's switch C (while linked) or the console, caps every driver (RC, sticks, Nav2, tasks, the AI) in `mode_manager` and the firmware's RC direct alike; **nothing drives above 2 m/s for now**; the AI asks slow / medium / fast, never more; arm out caps 1 m/s and 60°/s; `/drive_limits` reports what is in force. **The lidar drive guard** (`mode_manager`) caps every twist from every source so the base stops ~10 cm short of what the lidar sees, then creeps; moving away is never limited; **since Dec 4 it also refuses a command into an obstacle the measured motion can't stop short of.** Its law counts on half the firmware's direction table (2.1 m/s² forward, 1.4–1.5 diagonally, 1.85 sideways) after 0.15 s (Dec 7; was 0.65 and 0.10 s, which was the real robot's median stop with no margin, 4.7); the racing line budgets the same. **Traction control** lowers the acceleration cap when wheels slip. Direct MANUAL driving only on the RC's SA switch. Nothing outside the scan plane and the D435's view is seen; no bump sensing (4.13). The arm refuses unchecked motions and holds on bad feedback or the e-stop.

### 2.1 Software

- **Firmware** (`firmware/`): core `lib/omni_fw`, USB **protocol 12**, CAN with 64 mailboxes, CRSF input, an **SD flight log**; `pio run -e arm` / `-e catch`.
- **ROS 2 Jazzy** (`ros/`): one implementation per node, C++ where it exists; tunables are described parameters in `robot.yaml`; events executors. TELEOP by priority `/cmd_vel/joy` > `/cmd_vel/manual` > `/cmd_vel`. The **MCU black box** and a flight recorder (● Rec, full rate); **the trip log** (Dec 5) records the robot once a second always, the oldest hours going past 500 MB (`omni_console/trip_log.py`).
- **Localization:** EKF + slam_toolbox; **`loc_monitor`** reports health against the map, relocalizes when lost (the console pauses and resumes) and tracks each door from the lidar: a shut door is a no-go and a goal behind it is refused by name. Loading a map waits for the operator's position. **SLAM can run on the main PC** (Dec 5, Fernando; experimental): the band's SLAM › Run on: Main PC starts the PC's slam_toolbox on the same map at the robot's pose (`host_agent` there, `ros/tools/pc_agent.sh`); the robot's own keeps running in standby and `omni_slam slam_arbiter` gives map -> odom from the PC's, falling back to the robot's after 1.5 s of silence and back after 5 s steady. Moving it restarts SLAM (~5 s without the map frame; a map being made is refused). **The robot drives itself slower when SLAM is late or correcting a lot** (Dec 7, Fernando; `omni_slam locspeed.py` in `loc_monitor`): the cap is 0.6 m (what odometry may drive alone inside the racing line's 5 cm, est) over the lateness of SLAM's poses (arrival less scan stamp: the PC's 0.15 s leaves it free, the Pi's 0.26–0.94 s gives 2.3–0.64 m/s), lower for corrections of 5 / 15 / 30 cm (1.4 / 0.6 / 0.3 m/s) or a stall, never under 0.3; `mode_manager` applies it to Nav2's `/cmd_vel` only and the racing line plans under it; the band shows it as the guard **SLAM speed** with a switch (off: what it would cap, without capping).
- **Navigation:** Nav2 with NavFn, radius 0.24, inflation 0.55 m; **`OmniFollower` drives the racing line** (the fastest line in NavFn's route, timed by bends, clearance and the guard's law, rebuilt when blocked or when something new appears beside it) for Go To, Patrol and Explore. `heading_node` faces the path and squares to floor edges. **The height layer** (the D435's height map with memory, 4.11) sees toys, shoes and drops. **Explore** finishes a room before leaving, stows the arm and drives home; a jam check gives up, drives home and raises Stuck.
- **Arm:** `omni_arm` (kinematics, motion, vision, tidy / carry / place / tower, door, manual control) and `omni_cpp arm_driver` (servo bus, load model, reflex). No MoveIt.
- **Console** (`omni_console`): a **status band** on top (Dec 5): who drives, the limits `mode_manager` enforces, pack and Wi-Fi in %, a rack per computer with each module's icon where it really runs (`host_agent` on each computer: CPU, slack, busiest core), the guards with ON/OFF switches, STOP. **Home** lists the tasks by complexity (Move, Errands, Play and talk) beside the map, which is Go To's too (tap, Go) and turns to fit the screen. Workspaces as a left rail: Home, Map, payload, Sensors, Check, Robot; health-gated; served by the robot.
- **AI control:** Claude or Codex by task through `ros/tools/omni_mcp` (primitives and senses; the model plans); one toolkit for MCP and the voice brain; a person always wins.
- **Character, feelings and voice:** `omni_face` (4.14).

**Parked catch kit:** net funnel, padded pocket, chute feed, IR beams, tilt, two Ø70 flywheels.

## 3. Expected performance and evidence

**No hardware validation of the robot exists.** Simulation unless marked; the home's furniture is est. **v13** rows are the v17 robot in a dynamic house (Dec 4–5: two people walking, things set down and taken away, inner doors shut and reopened, people and drops on the route; single runs, [v13 README](simulation/v13%20final/README.md)). Other rows were scored on v11's robot and not rerun.

| Capability | Expected (sim unless marked) |
| --- | --- |
| Go To on the home (v13) | 10/10, then 18/20 and 16/20 over two laps; every miss a shut door or a way closed by a dropped stool, refused. Arrivals 0.01–0.15 m, pose p95 0.13 m. Clear house: 8 goals in 85 s, peak 3 m/s (v11). |
| Explore (v13) | A new map with people about: done and home in 399 s, 156 m², walls 96%. Clear house: 221–256 s, 4/4 (v11). |
| People and things (v13) | Robot-fault contacts 1–3 per run, at a person's side: ≤ 0.26 m/s on Go To after the Dec 4–5 fixes, up to 1.1 m/s in Explore (open, 7). Things on the floor: no contact after the fixes. |
| Shut doors (v13) | Seen by `loc_monitor`, refused by name, from afar and (Dec 5) at the door. |
| Tidy | 93% binned, 88 s each (v11 harness); navigate-then-tidy 6/6 (v11); the home's toys on v13: 6/6 picked in the first room, but only 2 fit the 12 cm bin (open, 7). |
| Missions | Fetch to a spot 3/3; tower 3 high; Goalie 9/12–23/25 saves (v11). **Fetch to a person 2/5.** v13 home: Dance, Message, far Fetch pass; Tower's "3 high" was 2 + 1 leaning (truth); **Goalie 0/8 in the living room** (below). |
| Changed house | Pose p95 ≤ 0.11 m; kidnap relocalized in ~4 s (3/4); doors 15/15 (v11). |
| Lidar guard | RC full stick at walls from 2 m/s: no contact (v11). |
| SLAM (A2M8) | 3.7 / 8.3 cm median / p95 (driver stamps). |
| AI control | `ai_smoke` 19/20 on `house`; 13/15 on v13's home (its object checks assume `house`). |
| Arm load sensing | Sim: no false reflexes in 25 moves; a pressed box stops at 11–12 N (est physics). **Bench SO-101 (Dec 6):** calibrated unattended (current model), no false contacts in tidy-speed tours; a push not yet tried. |
| Temporary robot (hardware) | RC to 3.6 m/s; Go To 0.6 m/s on the Pi; μ ≈ 0.5; a ~21 Hz tread bounce (4.7). |

## 4. Major findings from trades and simulations

### 4.1 Perception limits the catch (parked)

Latency, frame rate and stereo calibration stability dominate: a stiff bar, global shutter, synchronized exposure.

### 4.2 Base

- **X4 with sprung pods** (Fernando, Oct 31): Kiwi braked worse, a rigid X4 lost contact on rugs, a rocker pitched twice as much.
- **Square to edges:** above 15 mm the base meets edges square; not yet tried on a real step.
- **Damping is the gap** of the soft Dec 1 springs ([springs](simulation/v11%20sil/studies/results/springs_v16/README.md)); the roller-handover hop is fixed at the wheel (4.7).

### 4.3 Catch module and launcher (parked)

Pocket, chute feed and 35° tilt took static catches 80% → 99%.

### 4.4 Layout and CAD

- **Mid deck** (kept in v18): pods under a 20 mm deck at z 80–100, fins in the lidar's shadow, the arm/riser/carrier one module.
- **v17** (Fernando, Nov 30–Dec 4): a 10 mm Ø2.9 pilot grid on the deck and floor 2; every device on a reprintable holder (a new part means a new holder, never a new hole); keyed fins, pedestal and lug; the fork's lead tunnel; the bumper flush (Ø458).
- **v18** (Fernando, Dec 5–6): **the pack on the deck's top** (y 168–214: no flipping to swap it; the side fins' tails stand on the deck inboard of it, both sides alike), **both converters under the deck** where the pack was; the Dec 1 springs and slider plunger; the lidar's cable drawn (body turned to put it toward the spine); tie slots at the side fins' tails; Ø8 driver holes in floor 2 over the towers' screws where it is plain (3 of 8); the servo adapter on the arm's WaveShare plate. The front fins moved 4 mm inward to stand fully on the deck. Dec 6 round 3 (Fernando: "design a brand new arm riser from scratch"; "every fastener needs to make sense"): **the arm tower** (`cad/v18/tools/arm_tower.py`) replaces the riser, v10's adapter plate and the D435 cradle. It is two parts: a tower the SO-101's base bolts straight onto (base z 216, **6.1 mm lower**: just over the camera), and a bracket the D435 bolts to, located in a nest under the tower's plate (its flat top and back face set the 30°). The bottom is flat (clamp to a table, the camera over the edge). Three screw layers: arm → tower (4 M4), camera → bracket → tower, tower → floor 2 (6 × M3 × 35 the whole height). **Every fin pilot takes both decks' screws** (one hole: the deck's from below, floor 2's from above; floor-only screws only over the side fins' raised nose). **Floor 2's seams cross at (6, −10) like the deck's** and every dovetail is screwed (on x = 0 / y = 0 the rear seam had split the spine's screws, and 9 of 15 laps had no screws). Feature audit in its README. **Open: ros `omni_arm`'s mount and the sim's arm still sit 6.1 mm higher than the tower puts the base (change together once the tower is accepted)**; SolidWorks waits for Fernando's look at the STEPs; harness bends open.
- **Harness:** leads cross the lidar plane only in fin shadows; zip ties through printed slots; CAN daisy chain.
- **Open:** the arm's stow collision and floor grasp against the bumper on v17; the bumper's construction (a TPU skirt in a PLA ring recommended).

### 4.5 Arm

- Floor perception, calibration and grasp confirmation dominate; payload is torque-limited before tipping.
- **Load sensing:** outside torque from each servo's current (or duty) after gravity, inertia and friction; a back-off reflex armed only after calibration. **On the bench SO-101 (Dec 6)** the arm calibrates itself unattended (`cal_load` free: holds and sweeps, no weights or ruler) and the fit picks the current model (held-out still 0.14 N m rms against 0.47 nominal). Contact thresholds still / moving: lift 0.78 / 1.43 N m, elbow 0.50 / 0.96, pan, wrist and roll 0.10 / 0.15 (a few N at the fingers). Real servos lag fast goals by 20–30°, settle 0.2–0.3 s after a stop and hold up to 1.4° off their goal: the detector uses the moving thresholds while any joint moves and for 0.3 s after, and the deflection cue is 2° and fires only on a joint that reached its goal. The jaw senses a grip from its own current (`omni_arm.jaw_grip`).
- **Every motion is checked** against the arm, floor and robot; manual control from the console; the e-stop holds the arm. **Power on holds the arm where it is** (Dec 7): at connect, and when the servo power returns while the driver runs; a silent servo gets no goals. The servo bus stays on the USB adapter until measured.
- **Tidy approach and search:** 8 s without headway gives that object up, or ends a look drive where it stands (marked stuck); 6 looks that add under 1% of the floor end the search (Dec 5: an approach held at a jamb waited 300 s; a Tower search circled to its 900 s timeout).
- **The arm pen** (Dec 6, bench, `characterization/arm`): the arm on its riser with the D435 over a surface at the robot's floor, the camera through a Windows bridge, `fixed_base` picks (no base to move). The fingers-down grasp (0.26–0.365 m) and the D435's floor (from 0.311 m) overlap in a strip ~4 cm deep, so the pen picks from x 0.32–0.36 m only; the robot gets around it by looking from 10 cm back, then creeping in. **The real SO-101 has no wrist camera:** REFINE waited for a wrist frame for ever; now it grasps on the depth's spot after 1.5 s.
- **Camera ↔ arm calibration from a tag cube (Dec 7, bench SO-101):**
  - **Method:** a 40 mm cube keyed to the fixed jaw, with three tag36h11 tags, seen by the D435 at 90 still poses. It
    takes about 8 minutes unattended.
  - **Accuracy:** 0.7 mm at the fingertip in the camera's frame (rms 1.09–1.14 px). Fresh poses are predicted within
    4–6 px. Four runs repeat to 0.2–0.3 mm.
  - **Wrist roll:** its encoder zero was ~95° from the model's. That stays hidden in ball and square-block picks.
  - **Sag:** lift 1.2°/N m is real, 3–5 mm at the tool. omni_arm doesn't apply it yet; the driver's load model
    (`position` = encoder + zero + sag) is the natural place.
  - **Lens:** the D435's factory colour intrinsics carry no distortion. A ChArUco board measured k1 +0.084 / k2 −0.188
    and cy +1.65% (0.50 px rms, 4.2σ from the factory's). The installed calibration uses the board's lens, which moves
    the fingertip at the floor grasps by 1.6 mm. The cube alone couldn't tell the two lenses apart.
  - **First pick on it:** the rubber-band ball was found, grasped and lifted off a plate. The depth-measured plate
    sets the pen's floor.
  - **Short picks (Dec 8):** picks landed about 1 cm short. The main cause was find's centre: it took the middle of
    the footprint the camera sees, which is the near side only. That sat 5–11 mm short for a 40 mm cube or ball.
    `floor_vision` now takes the middle of the top cap along the view, which leaves 1–3 mm (synthetic). The tags are
    the right size: tagcal is best at scale 1.00.
  - **The hand in the depth is not a calibration on the pen:** the white fingers sit 130–210 mm from the D435, at its
    near limit. Depth covers 2–43% of their pixels, and those read 4–15 mm near (`gripcal`, Dec 7–8).
  - **The scheme (adopted Dec 8; Fernando asked for a printed reference):** neither the servos nor the camera is
    trusted alone.
    1. tagcal with the cube: the arm's zeros, sag and links, plus the camera. Its depth is now checked against the
       colour on the cube's faces (`tagcal_depth.py`).
    2. A printed **touch target** on the floor (`characterization/arm/cal_target`): tags, flat tops at 5–50 mm, and
       three cone sockets the fixed fingertip is seated in by hand, torque off. The depth camera is fitted to the
       touches, so the mapping a pick uses (what the depth sees → where the fingertip goes) is measured directly; the
       floor comes out in the arm's frame too. Synthetic: an 11 mm / 1–2° camera error is found to within 0.5 mm (0.65 max)
       at the picks.
    3. Pick trials.
  - **First run of the scheme (Dec 8):** the Dec 7 calibration had drifted (the camera ~1° turned). With the new
    cube run installed, fresh commanded poses put the cube 2.3 mm (median) from where its tags see it and 3.7 mm
    from where the depth sees it, against ~10 mm before (`arm-pen cubecheck`).
    - **tagcal installs automatically on a pass:** 1.5 px, tool sigma 1 mm, and the cube three ways agreeing.
    - **It installs the fit without sag,** because omni_arm applies none: the sag fit used without sag missed by 7 mm.
      Applying the sag in omni_arm is open.
  - **Open:** printing the target and running the scheme on the bench; then the same target on the robot.
- **Cabinet door (proposal):** a low bar pull, found by its AprilTag ([results](simulation/v11%20sil/studies/results/door_open.md)).

### 4.6 Localization and timing

- **The robot's own lidar driver** stamps every sample from the A2M8's clock; sllidar_ros2's late stamps doubled SLAM error.
- **slam_toolbox localization holds in a changed house; AMCL did not.** `loc_monitor` thresholds are sim-tuned. Door checks run on the live map, which draws a shut leaf the lidar sees: the check clears an opened doorway first (Dec 5).
- **On the Pi (Dec 1):** SLAM held slow driving but fell behind at RC speeds; the lidar likely yawed ~6° on its temporary pedestal (VERIFY). Heading stays the gyro's.

### 4.7 Drive, supply and printing

- **AK40-10** right-sized for 10–20 kg; **servo mode, not MIT** (MIT scales commands). **Commands on each motor's own clock**: on the Teensy's tick, motors went silent for up to 1.2 s.
- **Fork pivot level with the axle.**
- **First floor runs (Dec 1–2, hardware):** 3.62 m/s reached; **μ ≈ 0.5** (~20% under the firmware's table). **Braking (Dec 7 reading of the Dec 2 black box):** asked 2–3 / 3–4 / 4–6 m/s², the body made 2.3 / 2.8 / 3.1 (median); 3.5 only at 10–30 asked. The firmware brakes at 0.8 × table (3.4 forward, 2.3–2.5 diagonally), so a planned stop still runs ~20% long and the wheels slide (their odometry then under-reads the body's speed). Only RC driving was recorded: a measured stop test is still owed (8.1). **The robot shakes:** each corner bounces at ~21 Hz on its tread, kicked by the roller handover. **The Teensy's USB dropped** under vibration (strain relief). [v12](simulation/v12%20as%20built/README.md).
- Power ~123 W typical, ~420 W bursts (est).

### 4.8 Alternatives not adopted

| Alternative | Lasting reason |
| --- | --- |
| Kiwi, rigid X4, rocker, swerve | Home floors; pitch; size. |
| Optical-flow odometry | Height, speed and rug limits. |
| MoveIt, Gazebo, Foxglove as main UI | The exact planner, MuJoCo and the console kept. |
| Wrist or portrait D435 | Weight, minimum range, no clear fit. |
| AK40-10 MIT mode; sllidar_ros2 | Command scaling; late stamps. |
| AMCL; Regulated Pure Pursuit; frontier_exploration_ros2 | Lost in a changed house; steers into jambs; stuck here. |
| Bump sensing | 4.13. |
| Anti-spark module or contactor | A rocker and a signal-only e-stop (Dec 4). |

### 4.9 Robot computer

**GMKtec M5 Ultra** (Ryzen 7 7730U; Fernando, Dec 3); the stack is CPU-bound, a Jetson only for a named CUDA workload. DC input, fit, Linux peripherals and load VERIFY.

### 4.10 The Pi 4 (today's computer)

The stack saturates a Pi 4: `nav_profile:=pi` (lighter Nav2 and SLAM, height map at 2 Hz, thin above 0.6 m/s) is the default there; since Dec 5 the speed mode, not the profile, caps its navigation. With the events executors and the face off, ~46% busy parked with navigation; Nav2 is the biggest process. The Pi records only the MCU black box. [rpi.md](rpi.md). **Offloading to the PC over Wi-Fi** ([characterization/wifi](characterization/wifi/README.md), Dec 4–5): bandwidth is ample on 5 GHz. Driving at 0.5 m/s, the Pi's SLAM pose was 257 ms late p50 (420 max); a SLAM twin on the PC returned the same scans' poses 148 ms late (160 max), ~13 ms over the scan. The link still stalled 0.5–0.7 s a few times a minute with the Pi busy. At speed (AI Go To at 1–1.9 m/s, Dec 5) the Pi's lateness grows: 241 → 528 ms p50 (936 p95 at 1.9 m/s). The PC's stays at 147–152 ms. Nav2 succeeded on every leg either way: on a short straight line in a mapped room, odometry hides it. The bench takeover became the console's SLAM › Run on: Main PC (Dec 5, 2.1): in the sim the PC's and robot's map -> odom agreed within 3 mm; not yet tried on the Pi. The M5 Ultra is the fix; nothing that stops the robot may wait on Wi-Fi.

### 4.11 Riser D435 (the only camera)

Landscape, 30° down; floor from 0.31 m; sees nothing above itself, so table tops are invisible. **The height map** sees toys, shoes and drops, tells ramps from steps and takes the camera's pose from TF. **It remembers** (Fernando, Dec 4): a mark stays until the camera sees floor there, the lidar sees through it or the robot drives over it; mid-room marks fade after 5 min. A tall thing within 1.5 m counts from one frame. The sim renders it at 10 Hz (at 5 a shoe on a fast route was marked too late). VERIFY on the real D435 and the Pi.

### 4.12 Forward IMX662 camera (proposal)

Under the lidar, 20° up: tags from 88% of house poses, people for Follow ([report](simulation/v11%20sil/studies/results/imx662_2026-11-06.md)).

### 4.13 No bump sensing (Fernando, Nov 9)

Rug edges look like bumps to the IMU and currents; light things are missed. The guard and the height layer keep the robot off things.

### 4.14 Character, feelings and voice (sim)

Subtle, never in a task's way; every channel 0–10; a tired mood may slow navigation up to 15%. **Voice `cbt_vocoder`** (Fernando, Nov 23) from the PC; Kokoro on the robot as fallback. **The face is a 40 × 24 LED matrix** (Fernando, Dec 6: concept 7 of [characterization/face](characterization/face/README.md); `display.py`, the smooth eyes via `--style classic`): the same animation drawn as three-level dots in the mood's colour; panel look VERIFY. **The voice brain** is a Claude Code session on the PC using the AI toolkit. [omni_face](ros/src/omni_face/README.md).

## 5. Simulation

**v11 (`simulation/v11 sil`) is the engine**: MuJoCo, the Teensy core at 1 kHz as SIL, the robot's ROS stack on top. **`simulation/v13 final` is the baseline robot**: cad/v17 as SimParams overrides (lidar x 120, Ø458 bumper, the Dec 1 springs, μ 0.5) passed to the bridge through `OMNI_SIM_STUDY`, whose TF follows them; `dynamic.py` for a live house and `run_final.sh` for Go To, Explore, Tidy and the smokes. **`simulation/v12 as built`** is the temporary robot: the Pi's config, 5.99 kg, no arm, grip and tread bounce fitted to a black box. Limits: est friction, compliance and furniture; simplified optics; the coarse v10 arm; the OVONIC pack in the catalog; ~0.5× real time on the home.

**Worlds.** **`world:=home` is the testing world** (Fernando, Nov 24): the real house from its permit drawings (heights and furniture est), the family room raised 68 mm; **the den, 165 mm down, is off limits**. Maps: `home_loc` (saved, with doors; the default) and `home` (a new map). `world:=house` holds older scores.

## 6. Where things live

| What | Where |
| --- | --- |
| Working rules | `AGENTS.md`; scoped ones in `cad/`, `ros/src/omni_console/` |
| Sim engine and studies | `simulation/v11 sil/` (`params.py`, `catalog.py`, `robot_export.py`, `studies/`) |
| Baseline robot sim; temporary robot sim | `simulation/v13 final/`; `simulation/v12 as built/` |
| CAD | `cad/v18/` (baseline); `cad/v17/` (its predecessor); `cad/v16/` (the printed first floor, the temporary mount); `cad/v10 human editable/` (the sim's arm robot); rules `cad/solidworks.md` |
| Superseded versions | [`archive/`](archive/README.md) |
| Firmware; RC; electronics | `firmware/`; `radio/`; `pcb/v1/` |
| Robot software | `ros/` (`omni.sh`, `omni_cpp`, `omni_bringup`, `omni_console`, `omni_arm`, `omni_face`, `omni_slam`, `tools/omni_mcp`) |
| Parts | `components/`, `database/` |
| Benches | `characterization/`; Pi setup `rpi.md` |
| Launchers; small tasks | `Launcher.cmd`, `launcher.ps1`, `launcher_full.ps1`; `todo.md` |

## 7. Open decisions and VERIFY

- **CAD:** the arm's stow and sweep on v18; harness bends; the bumper; damping; strength of fins, riser and deck; print fits; the IMU's frame on floor 2.
- **Drive and power:** AK40-10 torque per amp; the rocker vs 30 A peaks; the HRB's sag; shutdown on power-off; the Teensy's USB under vibration.
- **Wheels:** the roller handover's hop and ~21 Hz bounce.
- **Computer:** the M5 Ultra's input, fit and load with the D435 and voice.
- **The bin is too small:** 12 × 12 × 7 cm holds ~2–3 toys; in v13's tidy six picks piled over it, and the pile shifted and spilled while driving (the sim's bin count rose and fell with no pick). A bigger bin, or a bin-full stop that empties it, before tidying a whole room.
- **Goalie's tracker takes brick for the ball:** in v13's living room it held the fireplace's brick hearth (seen end-on at the top of the D435's frame, cropped to a ball's size) as the ball and saved 0 of 8. One median over all ball-coloured pixels cannot pick the ball out of a red-brown room: needs per-blob candidates and a ball that moves to count, then VERIFY with a real ball in the real living room.
- **Arm (~Dec 6):** the USB adapter's bus rate and latency; reach and pose error; grasp confirmation; servo load units; calibration; keep-outs on v18's floor 2.
- **People in the way:** **a people-aware speed and clearance.** The guard keeps ~10 cm from what is ahead of the motion; in v13's Explore the robot touched people at their side at up to 1.1 m/s (passing close at 1.3 m/s, crossing courses the guard saw as clear). Options: slow near lidar legs (the people node needs the proposed forward camera today) or widen the racing line's clearance from people. Also: should Go To wait for a blocked way.
- **Localization and guard:** the lidar's yaw on the mount; `loc_monitor` on the real house; braking and latency on real floors (the firmware's `BRAKE_GRIP` 0.8 → ~0.65 once a stop test confirms 4.7); `self_radius` 0.23 against the real scan. The localization's speed cap (2.1) on the real robot: `odom_only_m` and the correction caps are est. The Calibrate tab's odometry factors are measured but not applied. Against SLAM (Dec 8 recording `2026-12-08_083558`, slow profile, ≤0.85 m/s, hardwood, `/pose` in the bag): the gyro is right (SLAM/gyro 1.004 over 1390°, bias ~0, heading drift 0.05°/min parked); the wheels over-report turning (SLAM/wheels 0.94; the Dec 7 run 0.92 against the IMU) and forward travel (kx 0.96 ± 0.01 over 27–108 m of intervals); sideways (ky ~0.8–0.9) is unmeasured, as only ~2 s were driven sideways. Heading and `/odom`'s yaw rate come from the IMU, so the turn factor only scales commanded spins; kx/ky would scale `/odom`'s vx, vy (not applied).
- **Traction control** on real floors; **door opening** torque and tags; **Fetch to a person** 2/5; **physical calibration** of springs, encoders, IMU and lidar.
- **Parked catch:** cameras, trigger, calibration, feed, packaging.

## 8. Path to the physical robot

One unit first; feed each measurement into the sim and rerun with the same code.

1. **Rolling base (now, on the temporary robot):** e-stop and pack wired as built; reflash the Dec 2 firmware; measure stops on real floors; RC through the guard.
2. **The v18 upper floor:** print floor 2 and holders; M5 Ultra, carrier and D435 on the riser, converters under the deck; move TF to v18's poses; run the Calibrate tab.
3. **Compute and perception:** the stack on the M5 Ultra with the real D435 and the face; map the house; soak.
4. **Arm:** the real SO-101 on a bench, then on the robot; navigate-then-tidy with logs.
5. **Catch later**, by explicit resumption.

Physical sessions are attended: current-limited and wheels up first, low speed before adult profiles.

## 9. Decision log (lasting choices)

One line each; the dated log is in the history's snapshots.

| Date | Decision |
| --- | --- |
| Oct 17–31 | Printed-first X4 home robot with sprung pods and 140 mm roller wheels; a Teensy core shared with the SIL; ROS 2; robot-served console; SO-101 tidy payload. |
| Nov 1–5 | Focus on the arm robot (catch paused); 6S; AK40-10; **the riser D435 is the only camera**; AI control as a toolkit (Fernando). |
| Nov 7–17 | One implementation per node; described parameters; servo mode; no bump sensing; harness through fin shadows; HRB pack; A2M8 with its own driver; BNO085; parts within 252 mm. |
| Nov 19–24 | `cad/v16` (mid deck); arm load sensing; feelings, voice and chat; the lidar guard under every way of driving; **the real house is the testing world** (Fernando). |
| Nov 25–28 | The height layer by default; the racing line; Explore by rooms; slam_toolbox localization with `loc_monitor` and doors (Fernando). |
| Nov 30 | **`cad/v17`**; launches default to the arm robot on `home_loc`; `archive/`. |
| Dec 1–2 | Softer springs; speed modes; each motor on its own clock; braking at the floor's grip; the MCU black box; events executors; `simulation/v12 as built`; SD flight log. |
| Dec 3 | Floor 2 a 10 mm grid plate, devices only on holders; **the M5 Ultra**; frames follow the temporary mount. |
| Dec 4 | A rocker switches the pack, the e-stop is a signal (Fernando); **M3 threads at most 10 mm, Ø3.2 beyond** (Fernando); arm self-collision and manual control; **the height map's memory** (Fernando); **`simulation/v13 final` is the baseline robot's sim** (Fernando); the guard also brakes the measured motion; the racing line rebuilds for something new beside it. |
| Dec 5 | **The speed mode is the one global limit**, 2 m/s top for now, RC direct included (Fernando). v13 fixes: a shut door is named at the door; a stalled tidy approach or look drive gives up; a search whose looks add nothing ends; the ball tracker drops colour that goes on past a ball's size; run_final.sh refuses a slot an earlier run's orphans hold; an always-on 1 Hz trip log beside ● Rec (Fernando). **Console overhaul** (Fernando agreed the layout): status band with per-computer racks and guard switches, Home task list in a fixed order, square map, rail workspaces; **SLAM may run on the main PC**, the robot's own the fallback. |
| Dec 6 | **The arm tower** replaces riser + adapter + cradle (two parts, the arm 6.1 mm lower, flat bottom); fins' holes shared by both decks; floor 2's seams on the deck's lines, every lap screwed (Fernando). **The face is the LED matrix** (concept 7, Fernando), built in `omni_face` as the default look. **`cad/v18`**: the pack on the deck's top, converters under it (Fernando). **The real arm's numbers come from its servos, not the CAD** (Fernando): the jaw's grip from its current; the load model calibrated unattended on the bench SO-101 (current model); the strain detector waits for the arm to settle, the deflection cue is 2°. |
| Dec 7 | **The lidar guard counts on half the firmware's braking table after 0.15 s** (Fernando: the real robot brakes worse than assumed; the Dec 2 black box's median stop was the old law's whole budget); the racing line budgets the same. **Self-driving slows with SLAM's lateness and corrections** (Fernando). |
| Dec 8 | **Arm calibration: tag cube, then a printed touch target** (camera and arm tied by touches; Fernando asked for a printed reference); find's centre from an object's top, not its footprint (picks were short). |
