# firmware/: the MCU (Teensy 4.1)

The robot's real-time microcontroller (design.md 2 and 2.1; history §§14, 30). It is the safety authority under the robot computer (still open; older text says "the Jetson"): it drives the four wheels (the arm robot's CubeMars AK40-10s, the baseline; the parked catch robot's DM-2325s), the catch robot's flywheels, feed and tilt, and it enforces every limit. The computer only asks.

**The same code runs in two places.** `lib/omni_fw/` (the core) has no Arduino in it:

- on the Teensy, `src/main.cpp` wraps it with the drivers;
- in the MuJoCo sim, `sil/` builds it into a library that `simulation/v11 sil/sil_robot.py` ticks every 1 ms of sim time (software in the loop, SIL).

So the sim, the ROS stack and the tests exercise the firmware that will be flashed.

## Layout

| Path | What |
| --- | --- |
| `lib/omni_fw/firmware.h/.cpp` | The top level: the 1 ms tick, modes (DISARMED, AUTO, MANUAL, ESTOP), the motor test (`DRIVE_WHEELS`: each wheel its own speed, capped and ramped, protocol 7; protocol 9: at the CMD's `a_brake` ramp up to `WHEEL_TEST_ACCEL_MAX` 2000 rad/s², else 20, and STATE `wheel_cur` carries each motor's current; a silent motor fault-stops only when the base needs it: driving, or that wheel being turned), safety rules (a CMD must pass `cmd_ok`: this protocol version, known enums, finite values in range; leaving MANUAL ramps to rest before disabling; kid off only at rest; bumpers only with `HAS_BUMPERS`), the CMD / STATE link. **RC (protocol 10, Nov 23):** the drive switch (ch 5) drives through the robot computer: STATE carries the sticks at 200 Hz, `mode_manager`'s lidar guard shapes them, they come back as CMDs. MANUAL (sticks straight to the base at `MANUAL_SPEED`, no lidar guard; Dec 2: SA middle through the controller's ramp, SA down RAW, the sticks' speeds straight to the wheels with no ramp; STATE `rc_direct` 1 / 2) **only on the direct switch, SA on ch 8** (`RC_DIRECT_CH`; Dec 1, Fernando: before, it started by itself whenever the computer couldn't drive and the drive switch was cycled, and on Dec 1 the robot came up in it), with or without the computer, and only on a flip: SA seen off on a live link since the last MANUAL (a radio switched on with SA down, or a link that returns, is no flip); it stays until SA goes off or the link goes. With no computer the drive switch drives nothing |
| `lib/omni_fw/base.h/.cpp` | X4 kinematics, the jerk-limited, direction-aware velocity controller, the braking-curve goto with an end speed (the moving catch), and wheel + BNO085 odometry. A port of the sim's `omni_control.py`. **Dec 2:** slowing down (the change against the way it goes) uses `brake_limit`, the direction table unscaled, and the adult jerk in every profile; the kid profile's `accel_scale` gentles speeding up only (`omni_control.py`, the parked catch path's, not changed) |
| `lib/omni_fw/module.h/.cpp` | Flywheel rpm loops (PI + back-EMF feed-forward on DShot eRPM) and the chute feed's one-ball-per-trigger sequence |
| `lib/omni_fw/sh2.h/.cpp` | An SH-2 report parser (a batch's samples, each with its own time), tested in SIL on built packets. Since Nov 17 the Teensy reads the BNO085 with CEVA's SH-2 library instead (`lib/Adafruit_BNO08x`, `src/main.cpp`) |
| `lib/Adafruit_BNO08x/` | CEVA's SH-2 + Adafruit's BNO08x wrapper, vendored and patched (bounded handshakes, report FIFO, INT-edge stamps): its README |
| `lib/omni_fw/dm_motor.h/.cpp` | Damiao DM-2325 CAN protocol, velocity mode: enable, disable, clear, speed frames, feedback decode (the catch variant) |
| `lib/omni_fw/ak_motor.h/.cpp` | CubeMars AK-series CAN protocol, **servo mode** (the arm variant's AK40-10s): extended frames, velocity in ERPM, zero current to coast, the 500 Hz status broadcast. Why not MIT mode, and the wheeled-leg robot's lessons, are in the header. One frame every `AK_CMD_EVERY_TICKS` ticks (2 since Dec 1: each motor every 8 ms), the motors in turn; odometry from the motors' reported speed |
| `lib/omni_fw/can_phase.h` | Dec 1: each AK40-10's 500 Hz broadcast schedule (its own clock), learned from its status frames. The Teensy (`src/main.cpp`) sends each motor's command a delay after that motor's next broadcast, the delay sliding 5 µs a second through the 2 ms cycle: commanded on the Teensy's tick, the motors went silent now and then (`components/ak40-10` README). Host check: `sil/test_can_phase.cpp` (four drifting motors, late frames: predictions mean 6 µs off, worst 109) |
| `lib/omni_fw/protocol.h/.cpp` | Computer link: COBS + CRC-16 frames; CMD (100 Hz, also the heartbeat), STATE (200 Hz), IMU (every BNO085 sample: 100 Hz since Nov 17, on the Teensy and in the sim), DIAG (10 Hz, protocol 11, Dec 1: each drive motor's frames, longest silence and silent episodes, CAN1's error flags, error counters, fault confinement, bus off, lost frames and full transmit mailboxes, the loop's longest tick and the last CMD's age: `mcu_link` publishes `/mcu/diag` and logs trouble in words), LOG_CMD / LOG_INFO / LOG_DATA (protocol 12, Dec 2: the SD flight logger, `sd_log.h`), INFO (10 Hz: `PROTOCOL_VERSION` 12 (12: the SD logger's messages; 11: DIAG; 10: STATE `rc_ok`, `rc_direct`, `rc[8]`, the RC sticks for the computer's guarded driving; 9: STATE `wheel_cur`, the motor test's asked ramp; 8: STATE `dm_err` 0xFF `DM_NO_REPLY`, a motor not answering), the build id, the RC channels, each drive motor's winding and driver temperature from its CAN feedback), TIME (each sync pulse, camera trigger and strobe, at its MCU time: design.md 10). Python mirror: `ros/src/omni_mcu/omni_mcu/protocol.py` |
| `lib/omni_fw/sd_log.h/.cpp` | **The SD flight logger's core** (Dec 2, protocol 12; the wheeled-leg robot's SDLogger redone board-free): one binary record stream on the Teensy's microsecond clock (every CAN1 frame as received: the AK40-10s' 500 Hz status with the wheel angle; every BNO085 report; each 1 ms tick's decisions: wheel commands, the controller's command, a_cap, speed cap, mode, drive mode, profile, faults, flags, the CMD's age, the tick's gap and the loop's work; every accepted CMD; RC at 100 Hz; odometry at 200 Hz; events: link up / lost, fault stop / clear, mode changes; a SYNC record a second; START header and END with the CRC32; a reserved fork-accelerometer record), ~135 kB/s. A record is a memcpy into a RAM ring (full: dropped and counted, never a wait); the card gets one 512-byte sector a tick when it isn't busy; every blocking card step (create + preallocate 128 MB, erase ahead in 1 MB steps, close, list, delete) only while the base is quiet (at rest 0.5 s, not MANUAL), one a tick, its gap not counted as late; the next file is made ahead so a start is instant; a file a reset cut is trimmed at the next boot (the first erased sector). Files `LOGnnnn.BIN`; LIST, DELETE and a chunked GET (224-byte chunks, a 48-chunk window ahead of the host's cumulative ACK, resent from it after 250 ms, CRC32 per GET, resumable) only while DISARMED at rest: arming aborts a transfer. `LogCard` is the board's card. Decoder: `ros/tools/sd_log.py`; host side: `omni_cpp sd_fetch.hpp` in mcu_link |
| `src/sd_card.h/.cpp` | The Teensy's built-in microSD as the logger's `LogCard`: SdFat over SDIO (FIFO), FAT32 or exFAT; the blocking steps feed the watchdog. No card = the logger reports none and records nothing |
| `fw_build_id.py` | The build id (a hash of `lib/omni_fw`): compiled in as `FW_BUILD` by PlatformIO (`extra_scripts`) and the SIL build; the console compares it with its own copy's |
| `lib/omni_fw/hw_io.h` | The hardware boundary: `FwHwInputs` / `FwHwOutputs`, the only things that cross between the core and a board |
| `lib/omni_fw/board_teensy41.h` | The pin map, **checked at compile time** (see below) |
| `lib/omni_fw/fw_params.h`, `fw_params_arm.h` | **Generated** from the sim's `SimParams` by `simulation/v11 sil/robot_export.py`: the catch robot's and the arm robot's kinematics, limits per profile, flywheel loop, feed, tilt range, the motors' CAN ids and ranges, `HAS_BUMPERS`, `DRIVE_DAMIAO`. Don't edit by hand. `fw_params_select.h` picks one (`-DFW_PARAMS_HEADER`, set per PlatformIO env) |
| `src/main.cpp` | The Teensy layer (drivers, 1 kHz loop) |
| `sil/` | `sil_api.cpp` (C entry points), `build_sil.py` (zig c++ on Windows, g++ in WSL), `omni_fw_sil.py` (ctypes) |
| `PINS.md` | The pin table, written from `board_teensy41.h` (`python sil/build_sil.py --pins`) |

## The pin map is checked

`board_teensy41.h` lists every signal, its pin and what that pin must do (a fixed peripheral pin such as CAN1 TX = 22, PWM, analog, or plain GPIO). Its `static_assert`s fail the build when:

- two signals share a pin;
- a signal is on a pin that can't do the job (for example, Serial3 RX not on pin 15, or the battery divider not on an analog pin);
- a signal the robot needs has no pin;
- fewer than 4 header pins are left spare.

Today 34 of the 42 header pins are used and 8 are spare. Both the Teensy build and the SIL build compile it. [PINS.md](PINS.md) has the table.

## Build, flash, test

```powershell
cd firmware
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e catch   # Teensy 4.1, the catch variant: builds today
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run            # env arm (the default): the AK40-10s
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e arm_bench -t upload --upload-port COM9   # a bare bench
#   Teensy (Nov 13): e-stop input ignored, fixed 24 V reported (neither wired); never on a robot. Attended only
#   Dec 1 diagnostics: env arm_bench_can_listen sends nothing on CAN1 (receives, ACKs, DIAG); env arm_bench_at_once
#   sends each command at once on the tick, the way before (not on its motor's clock: can_phase.h)
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -t upload  # attended sessions only (design.md 5)
& $py sil\build_sil.py --pins                                  # the SIL library + PINS.md
```

The build fetches two libraries (`lib_deps`: Adafruit BusIO, Unified Sensor, for the BNO085). PlatformIO's lock file fails inside Dropbox (`[Errno 22] ... .lock`), so set `PLATFORMIO_WORKSPACE_DIR` to a folder outside it (e.g. `$env:USERPROFILE\pio_ws\omni_fw`); the build output then lands there.

**The Teensy on the Pi** (attended): `bash firmware/flash_pi.sh [arm_bench|arm|catch]` from Git Bash builds, copies the hex, stops the console's robot step if it runs (mcu_link holds the port), flashes with `teensy_loader_cli` and starts the step again with the same arguments.

Or click **Build firmware** in `Launcher.cmd`. The firmware tests are in `simulation/v11 sil/test_v11.py`; they need no hardware. The SD logger's are in `sil/test_sd_log.py` (`& $py -m pytest -q firmware/sil/test_sd_log.py`).

**Protocol 12 needs both ends at once**: mcu_link refuses to arm an MCU of another protocol, so deploy the ROS side and flash the Teensy in the same attended session.

### SD flight log: the attended first flash (Dec 2)

1. **A card:** a name-brand microSD, 32 GB SDHC (A1 / A2, U3), formatted FAT32 with the SD Association's formatter (exFAT works too). Insert it with the Teensy unpowered. No card is fine for flashing: the logger reports `card: none` and records nothing.
2. **Check the Pi is free:** nobody else's session on it (`ssh omni-cam 'pgrep -af "ros2 launch"'`); deploy the ROS side (protocol 12) and flash the build the robot runs today, `arm_bench` (the e-stop and pack divider aren't wired yet), with `bash firmware/flash_pi.sh` from Git Bash, in one go (it stops and restarts the console's robot step).
3. **At rest, wheels up:** `/mcu/link`'s `sd` (the console's Robot › System, or `ros2 topic echo /mcu/link`) reads `card: ready`, `ready: true` within a second of boot. `block_ms` says what the boot's create cost (expect ~100 ms, before the watchdog). DIAG's `tick_max_us` with the faster BNO085: under ~1.2 ms parked.
4. **A 10 s recording parked:** ● Rec, wait, stop. Within a few seconds of the stop (disarmed) `<name>.sd.bin` appears beside the recording (`rec_fetch.sh list`); `sd_log.py` reports CRC OK, 0 dropped, the accelerometer at ~500 Hz, the gyro ~400, each motor ~500, the tick's gap p99 under ~1.1 ms and `loop_us` (the loop's work; was not measured before).
5. **The first test, on the floor (Fernando):** ● Rec, then straight runs out and back at 0.5, 1, 1.5 and 2 m/s (the medium speed mode and its RC throttle, or Go To legs), each held ~3 s, and three hard stops from 1.5–2 m/s; stop the recording, disarm. Expect a ~1 min file of ~8 MB; it lands in ~15 s. Read it with `sd_log.py`, then `order_track.py NAME_sd` (the measured wheel angles and the 500 Hz accelerometer; the angle-synchronous average puts each bump at an angle of its wheel) and `replay.py NAME_sd --real-only`.
6. **What to look at:** the END's `stall_max_us` (the card's worst write stall; the ring holds ~0.95 s) and `dropped` (must be 0); `late_ticks` and the tick gaps while driving (the 1 kHz loop with the logger and the fast IMU); the USB drops (`usb_only_drops` in `/mcu/link`): the SD log goes on through them, the black box doesn't.
7. To roll back: `flash_pi.sh` from the commit before (and its ROS side): protocol 11.

## What is done and what is not

| Part | State |
| --- | --- |
| Core: modes, watchdog, ramped stops, bumper, e-stop, kid / adult profiles, base control, odometry, flywheel loop, feed, tilt, link, DM-2325 CAN | Written and tested in SIL against the sim (design.md 30) |
| Teensy: CAN1 (FlexCAN_T4), USB link, beams, e-stop, bumpers (normally closed: a broken wire reads as pressed; none fitted on the arm robot yet), battery ADC, buzzer, LED, WDOG1 watchdog (0.5 s) | CAN1 + USB link on hardware (Nov 13, env `arm_bench`: one AK40-10 driven and read through the robot's stack, 200 STATE/s); protocol 9 flashed on the bench Teensy Nov 13; two AK40-10s timed on CAN the same day (design.md 4.7). The rest written, not yet on hardware |
| CubeMars AK40-10 CAN, servo mode (the arm robot's drives) | Written Nov 7 from the protocol as the wheeled-leg robot's AK45-10 scripts use it (the CubeMars manual was out of reach); builds for the Teensy; the v11 SIL's `AkMotor` speaks it. **Codec run on a real AK40-10 Nov 12** (UNO R4 bench, [bench/ak40_uno_r4](bench/ak40_uno_r4/README.md)): 500 Hz status decodes, velocity in both directions, ERPM scaling (14 pole pairs × 10) confirmed unloaded. The whole chain too: this core on the R4 ([bench/omni_fw_uno_r4](bench/omni_fw_uno_r4/README.md)) driven by `mcu_link` + `mode_manager` on the Pi, TELEOP odometry 1.00× the command. **VERIFY on the Teensy**: the position wrap, ERPM limit, error clearing, comm-loss timeout (console Test > Bring-up) |
| Teensy: RoboClaw packet serial (feed speeds), STS3250 bus (tilt goal and position) | Written from the protocols, builds; **VERIFY on the bench** |
| Teensy: BNO085 over SPI (Nov 17: the wheeled-leg robot's proven driver ported, `Bno085` in `src/main.cpp`, on CEVA's SH-2 through the vendored, patched [lib/Adafruit_BNO08x](lib/Adafruit_BNO08x/README.md)). The bench module has PS0/WAKE and PS1 strapped high, so reset-as-wake handshakes; game RV at 100 Hz, **calibrated gyro at 400 Hz and accelerometer at 500 Hz** (Dec 2, their tops, for the SD log: every report goes to it; the robot computer's IMU stays 100 Hz, each sample the mean of 4 gyro and ~5 accelerometer reports at their mean time, not a point sample: VERIFY the loop's timing with them, the SD log's `loop_us` / `gap_us`; before Dec 2: all three at 100 Hz, point samples); each sample stamped at the INT edge less its SH-2 delay; stalls and sensor resets recovered without a reboot (heading kept across a reset) | **On hardware Nov 17**: that robot's `test_imu` passed on this Teensy and module (at its own 400 Hz, 150 ms stall and forced reset recovered, 0 errors); the robot firmware (`arm_bench`) flashed through the Pi (`flash_pi.sh`) gives `/imu` at 100.3 Hz from `mcu_link`, no IMU_SILENT; console Test › IMU draws it. `lib/omni_fw/sh2.*` (our own SH-2 parser) is now used by the SIL tests only |
| Teensy: time references (design.md 10): SYNC_OUT (pin 25) and CAM_TRIG (pin 24) on one-shot PIT timers at the core's scheduled times, CAM_STROBE (pin 26) on both edges, CAN replies stamped by FlexCAN's timer, USB bytes stamped on read | Written, builds; **VERIFY** (FlexCAN's capture point, the PIT edges on a scope) |
| Teensy: CRSF (ELRS receiver, Serial2 420 kbaud) | **Written Nov 30**: the core's board-free parser `lib/omni_fw/crsf.h` (channels 1-16 scaled -1..1, CRC-8/DVB-S2, resync; link up while channel frames arrive within 100 ms and LINK_STATISTICS doesn't report 0 % LQ); `src/main.cpp` `crsf_poll` feeds it, channels 1-8 -> `rc[]`. SIL test `test_crsf_receiver_channels_link_and_resync` (v11). Flashed to the Pi's Teensy (`arm_bench`) Nov 30, VERIFY with the TX15. Telemetry to the radio (radio/README.md's contract) not yet sent. The sim's receiver is `/sim/rc` |
| SD flight logger (`sd_log.h`, `src/sd_card.cpp`, protocol 12) | **Written Dec 2**, in the SIL with tests (`sil/test_sd_log.py`: records decoded back exactly, a ring that never waits and drops only when full, a card stall, a start instant while driving and blocking steps only when quiet, a transfer exact through dropped chunks and an outage, aborted on arming and resumed, a reset-cut file trimmed at boot, no card; mcu_link's side against it: `ros/src/omni_cpp/test/test_sd_fetch.py`). Builds for both variants (RAM2 143 kB of 512: the 128 kB ring). **Not on hardware: no card fitted yet**; attended flash, then the card's real write stalls (STATUS `stall_ms`, the END record), the blocking steps' cost (`block_ms`) and the loop with the faster BNO085 to measure |
| Teensy: bidirectional DShot | **Stub** (marked TODO in `src/main.cpp`): without it the flywheels don't run |
| Terrain assist (design.md 25.4: the edge map) | Not ported to the firmware (the house runs without it under SIL) |

Values marked VERIFY in `fw_params.h` and `main.cpp` (the DM-2325's CAN ranges and ids, its comm-loss timeout, mounting directions, the F90's pole pairs, the RoboClaw's counts per revolution, the servo zero, the battery divider) must be checked on the real parts.
