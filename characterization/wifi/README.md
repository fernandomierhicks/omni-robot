# Offload bench: can the PC do the robot computer's heavy work over Wi-Fi?

The question (Dec 4): would SLAM or the D435's height map run faster on the main PC (Ryzen + 4070 Ti) with the results
sent back to the robot, and would the robot be more responsive for it? The robot computer today is the Pi 4
(design.md 4.10: Nav2 ~70% of a core, SLAM's pose 0.3–0.7 s late at speed on Dec 1, the height map throttled to 2 Hz at
half resolution); the GMKtec M5 Ultra is chosen (design.md 4.9), so offloading is a bridge or a GPU path, not the
long-term robot computer.

What stays on the robot whatever this finds: the Teensy's 1 kHz control, ramps and watchdogs, `mode_manager`'s lidar
guard and traction control, the EKF and odometry. Those are the reflexes; nothing in the loop that stops the robot may
depend on Wi-Fi.

## The bench

| File | Where it runs | What |
| --- | --- | --- |
| `offload.sh` | Git Bash on the PC | The driver: `deploy`, `env`, `baseline`, `soak`, `dds`, `clock`, `shadow`, `guard`, `probe`, `fetch`, `status`, `stop-all` |
| `link_test.py` | Pi (`serve`) + Windows Python | The raw link, no ROS: round trip, UDP 5–50 Mb/s and TCP each way, and a **soak** shaped like the offload's traffic (pings at 50 Hz, the robot's frames to the PC, small results back, each timed on the PC's clock alone), with the Pi's signal and bit rate in every ping reply |
| `pi_sample.py` | Pi | One row a second: busy %, each core, load, the busiest processes, signal, bit rate, access point (a change = a roam), wlan kB/s, tx retries, temperature |
| `dds_sweep.py` | Pi (`pi`) + WSL (`pc`) | ROS 2 by message size and QoS on **domain 47**: each case publishes `CompressedImage` of a given size and rate, the other side acks each message; round trip, loss, the Pi process's CPU, the system's busy % |
| `pi_bg.sh` | Pi | Background jobs by pidfile (never `pkill -f` over SSH: rpi.md Gotchas) |
| `shadow/shadow.sh` | WSL | Phase B: the PC's **twins** of the robot's SLAM and height map, fed by the robot's real topics |
| `shadow/shadow_params.py` | WSL | Their parameter files from the robot's own (`omni_bringup.stack.slam_params`, `robot.yaml`'s `height_map`), from this repo's sources |
| `shadow/tf_relay.py` | WSL | `/tf`, `/tf_static` → `/offload/tf`, `/offload/tf_static` for the twins |
| `shadow/graph_guard.py` | WSL | Lists what our `offload_*` nodes publish into the robot's graph; anything outside `/offload/*` fails (the twins are stopped) |
| `shadow/lifecycle_up.py` | WSL | Configures and activates a lifecycle node by its services (slam_toolbox in Jazzy) |
| `shadow/age_probe.py` | Pi | How old each result is on arrival at the robot: `/pose` vs `/offload/pose`, the floor grids, `/scan_filtered` as the floor. Every stamp is the Pi's clock, so the PC's clock never enters |
| `results/` | | `link_*.json` (+ `link_soak_*.jsonl`), `dds_sweep_*.json`, `pi_*.jsonl`, `probe_*.json` |

## How the twins stay out of the robot's way

**Found Dec 4: the robot's `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` does not isolate it.** A process on the PC on
domain 0 that names the Pi in `ROS_STATIC_PEERS` sees the whole robot graph (`ros2 topic list` from WSL listed the robot's
topics, `/cmd_vel` included) and could publish into it. That is what lets the twins work without touching the robot,
and it is a hazard: a sim on domain 0 in WSL with a static peer to the Pi would merge with the robot. So:

- The twins (and `guard`, `probe`) are the only things that name the Pi as a peer on domain 0. `shadow.sh start` refuses
  while any ROS runs in WSL (`OFFLOAD_FORCE=1` if it is on another domain). The link and DDS tests use their own
  ports and domain 47.
- Every twin publishes under `/offload/*`: slam_toolbox's `/map`, `/map_metadata`, `/pose` are remapped, its
  interactive markers (`/slam_toolbox/*`, the robot's names) are off; the height map's `/floor_obstacles/*` and its
  **`/speed_limit`** (a robot input) are remapped. Their TF is remapped to `/offload/tf` and fed by `tf_relay.py`, so
  slam_toolbox's map → odom can never become a second parent of the robot's odom. rosout is off in every twin.
- `graph_guard.py` runs after every start and stops the twins if any of them publishes a robot topic.
- Nothing on the robot changes: no step restart, no setting. The Pi pays only for the data the twins pull
  (`/scan_filtered`, `/tf`, `/tf_static`, `/odometry/filtered`, `/map`; with the height map, the D435's depth), which
  the Pi sampler measures.

## Clocks

The Pi is on NTP (systemd-timesyncd). The PC's Windows Time service was stopped (Dec 4: 444 ms behind the Pi; Dec 2:
1.2 s), and even running it syncs about once a week by default. `fix_pc_clock.ps1`, run once in an admin PowerShell,
starts it at boot, points it at public NTP servers in client mode, polls every 64–1024 s and adjusts the clock every
second; WSL follows Windows. Check with `offload.sh clock` (`ros/tools/clock_offset.py`: the Pi's clock minus the PC's,
from the shortest round trips; aim for a few ms). The link tests and the twins don't need it (round trips on one
clock, Pi stamps aged on the Pi); a real offload whose results the robot uses by stamp does.

## Running it

Pi parked, on the leash supply, the console's robot step running as usual:

```
bash characterization/wifi/offload.sh env                # addresses, both radios, clocks
bash characterization/wifi/offload.sh baseline parked    # ~2 min
bash characterization/wifi/offload.sh dds parked         # ~3 min, 13 cases
bash characterization/wifi/offload.sh soak 120 parked    # 2 min of offload-shaped traffic
bash characterization/wifi/offload.sh shadow start slam  # the PC's slam_toolbox on the robot's scans; guard runs
bash characterization/wifi/offload.sh probe 60 parked_slam
bash characterization/wifi/offload.sh shadow stop all
```

## What would make the offload worth building (Dec 4)

Parked, SLAM on the PC looks good (~10 ms over the local scan, the link p99 12–14 ms on 5 GHz), but making it the
robot's real SLAM is days of work (the console runs slam_toolbox on the robot, so a "SLAM on the PC" mode, the clock
fixed, a local fallback when Wi-Fi drops) and is thrown away when the M5 Ultra goes in. Nav2's controller, the lidar
guard and the EKF stay on the robot in every case. After the driving day:

- the Pi's own `/pose` ≤ ~150 ms late at the speeds wanted (it was 300–700 ms on Dec 1, before the Dec 2 executor
  fixes; parked it matches nothing, so there is no current number): no offload, wait for the M5;
- still ≥ 300 ms late, the PC twin near 150 ms, and the soak with no gap over 250 ms anywhere in the house: build SLAM
  on the PC with a local fallback, only if the M5 is more than ~2–3 weeks away.

## The driving day (battery, RC, attended)

1. `env`, then `baseline next_to_router` before driving.
2. **Soak while driving:** `soak 600 drive_house` with `pi_sample` beside it, RC at walking pace through every room
   (both bedroom ends, the family room up its ramps, the kitchen, the hall); note the time entering each room. The rows
   say where the link drops (signal, bit rate, access point, outages > 250 ms).
3. **SLAM twin while driving:** `shadow start slam` with `OFFLOAD_SLAM_ARGS="--profile full"` (the robot's own travel
   gates, so both SLAMs match the same scans), then `probe 300 drive_slam` during a Go To loop or RC at 0.6, 1.2, 2 m/s:
   `/pose` vs `/offload/pose` age is the answer to "does the PC keep up where the Pi falls behind".
4. **Height-map twin** (needs the step's D435 depth switch on): `shadow start height`, `probe 300 drive_height`.
5. **Link cut** (only once the offload is the robot's real source, not with twins): Wi-Fi off mid-goal; the robot must
   drive on odometry with the last map → odom and fall back to its own 2 Hz height map.

## Results

### Dec 4, parked (robot on the leash supply, the robot step running with navigation, no driving)

**The link as it is.** The Pi on `Minnexico_5ghz`, 5745 MHz, 433 Mb/s, −43 dBm (on the bench, near the router). **The PC
is on the 2.4 GHz network** (`Minnexico`, channel 1, 802.11n, 72–144 Mb/s): its Ethernet goes to the 192.168.0.x switch,
another network, so PC ↔ Pi is two Wi-Fi hops and the PC's 2.4 GHz leg the likely source of the tails below. The PC's
clock is **444 ms behind** the Pi's (Windows Time service stopped; the Pi is on NTP): the twins and the probe don't
depend on it (Pi stamps, Pi clock), a real offload would.

| A1 raw link (`link_all_parked_pc24_*`) | Result |
| --- | --- |
| Round trip, 64 B at 100 Hz | p50 4.5–12 ms, p95 20–72, p99 32–122, max 39–160 (two runs minutes apart); 0 loss; longest silence 161 ms |
| Round trip, 1400 B at 50 Hz | p50 5.0, p95 25, p99 82, max 128 ms |
| UDP PC → Pi | 5, 10, 25 Mb/s: 0 loss; 50 Mb/s: 0.35% loss, 44.7 Mb/s through |
| UDP Pi → PC | 5–50 Mb/s: 0 loss |
| TCP | PC → Pi 34 Mb/s, Pi → PC 66 Mb/s |

| A2 ROS 2 (`dds_sweep_parked_pc24_*`, 10 s each; Fast DDS) | Delivered | Round trip p50 / p95 / max ms | Pi process (Python) |
| --- | --- | --- | --- |
| 100 B at 50 Hz, reliable, Pi → PC | 499/499 | 5.7 / 32 / 59 | 7.1% of a core |
| scan-sized 2.7 kB at 12.5 Hz, best effort / reliable | 124/124, 124/124 | 8.7 / 22 / 34; 9.4 / 23 / 44 | 2.0%, 2.2% |
| TF-sized 400 B at 50 Hz, reliable | 499/499 | 6.1 / 22 / 101 | 7.0% |
| 50 kB (compressed depth) at 6 Hz, best effort / reliable | 59/59, 59/59 | 21 / 45 / 53; 21 / 31 / 39 | 1.7%, 1.7% |
| 200 kB (raw 424×240 depth) at 6 Hz, best effort / reliable | 59/59, 59/59 | 55 / 75 / 80; 55 / 83 / 107 | 3.6%, 5.0% |
| 200 kB at 15 Hz, best effort | 149/149 | 51 / 62 / 112 | 8.7% |
| **200 kB at 15 Hz, reliable** | 148/148 | **57 / 2170 / 2636** | 11.9% |
| 1 MB at 2 Hz, reliable | 19/19 | 238 / 408 / 408 | 9.1% |
| 2 kB results at 10 Hz, PC → Pi, reliable | 99/99 | 9.4 / 19 / 26 | 1.4% |
| 100 kB map at 0.5 Hz, PC → Pi, reliable | 4/4 | 30 / 54 / 54 | 0.6% |

**Reliable QoS on big messages at a high rate breaks down on Wi-Fi** (200 kB at 15 Hz, 24 Mb/s: seconds-late
deliveries, Fast DDS's retransmissions piling up) while best effort at the same rate stays under 112 ms: an offloaded
depth stream must be best effort, and is better compressed.

**A3 soak, 120 s parked** (`link_soak_parked_pc24_*`: pings at 50 Hz, 50 kB frames to the PC at 6 Hz, 2 kB results to
the Pi at 10 Hz, all at once): pings 0 loss, p50 4.4 / p99 39 / max 127 ms; frames 720/720, delivery p50 12 / p99 47 /
max 101 ms; results 1200/1200, p50 8 / p99 40 / max 122 ms; no silence over 250 ms. The Pi stayed at −43 dBm, 433 Mb/s,
one access point.

**B1 SLAM twin, parked** (`probe_parked_slam_every_scan.json`; the twin with the travel gates off, so it matched every
scan, the robot's own SLAM gated and idle):

| On the Pi, age at arrival (Pi clock − the scan's stamp) | n in 60 s | p50 / p95 / max ms |
| --- | --- | --- |
| `/scan_filtered` reaching a node on the Pi itself | 779 (13 Hz) | 132 / 144 / 350 |
| `/offload/pose`: matched on the PC, back on the Pi | 779 (13 Hz, every scan) | **142 / 159 / 351** |
| `/pose`, the robot's own SLAM | 0 (parked: no scan passes its travel gates) | (Dec 1, driving: 300–700 ms late) |

The PC's SLAM adds **~10 ms** over the scan simply reaching a node on the robot: the network both ways and the PC's
matching together. (The scan's 132 ms is its stamp at the turn's first sample, an 80 ms turn and the ~50 ms to ROS that
design.md 4.6 measured.) Feeding the twin cost the Pi ~5 points of busy (58 → 63%, the probe included) and ~236 kB/s
sent (scans, TF, the map).

**B2 height-map twin:** plumbing only (the step's D435 depth was off): it starts, its outputs and `/speed_limit` are under
`/offload/*` and the guard passes. Its numbers need the depth on.

**What it says so far.** Bandwidth is no constraint (raw depth at 15 Hz is 24 Mb/s; 50 Mb/s gets through Pi → PC).
Medians are a few ms; the tails (p99 40–120 ms, maxima to 160) vary from minute to minute and are most likely the PC's
2.4 GHz leg. The SLAM twin keeps up with every scan at ~10 ms over the local floor. All of it is parked next to the
router: the house's far rooms, roaming and a moving robot are the driving day's.

### Dec 4, later: the PC on 5 GHz, the same access point as the Pi

Fernando moved the PC to `Minnexico_5ghz`. The router has two 5 GHz radios under that name (channel 48, BSSID
`…b4:c8`, and channel 149, `…b4:cc`); the PC first joined 48, then moved to 149, the Pi's (802.11ax, 576 / 288–324 Mb/s,
81%). Every run below had both on `…b4:cc` (`offload.sh env` prints both BSSIDs; the PC may hop back to 48).

| Parked, same tests | PC on 2.4 GHz | PC on 5 GHz, the Pi's radio |
| --- | --- | --- |
| Round trip 64 B at 100 Hz, p50 / p95 / p99 / max ms | 4.5–12 / 20–72 / 32–122 / 39–160 | **3.4 / 6.1 / 11.9 / 59** (an earlier run 3.1 / 6.9 / 13.8 / 21) |
| Round trip 1400 B at 50 Hz | 5.0 / 25 / 82 / 128 | **3.9 / 7.2 / 12.7 / 16** |
| UDP, 5–50 Mb/s each way | 50 Mb/s to the Pi lost 0.35% | 0 loss except 0.5% in one 5 Mb/s run to the PC (once, the first test) |
| TCP to the Pi / to the PC | 34 / 66 Mb/s | **59–63 / 77–79 Mb/s** |
| ROS 100 B at 50 Hz, reliable | 5.7 / 32 / 59 (p50 / p95 / max) | 4.9 / 11 / 30 |
| ROS 50 kB at 6 Hz, best effort | 21 / 45 / 53 | 19 / 28 / 39 |
| ROS 200 kB at 6 Hz, best effort | 55 / 75 / 80 | 51 / 56 / 62 |
| ROS 200 kB at 15 Hz, best effort | 51 / 62 / 112 | 49 / 56 / 109 |
| **ROS 200 kB at 15 Hz, reliable** | 57 / **2170 / 2636** | 50 / 63 / **264** |
| ROS 1 MB at 2 Hz, reliable | 238 / 408 / 408 | 399 / 413 / 413 |
| ROS 2 kB results to the Pi at 10 Hz, reliable | 9.4 / 19 / 26 | 7.6 / 26 / 422 (one late ack) |
| Soak 120 s: pings p50 / p99 / max | 4.4 / 39 / 127 | **3.7 / 23 / 53** |
| Soak: 50 kB frames to the PC, delivery p50 / p99 / max | 12 / 47 / 101, 720/720 | **9.6 / 30 / 48**, 720/720 |
| Soak: 2 kB results to the Pi | 8 / 40 / 122, 1200/1200 | 6.6 / 26 / 40, 1199/1200 |

**The PC's 2.4 GHz leg was most of the tail:** on 5 GHz the round trip's p99 fell from 32–122 ms to 12–14 and the soak's
worst from 127 to 53 ms; reliable 200 kB at 15 Hz no longer stalls for seconds (worst 264 ms), though best effort is
still the right choice for depth. Isolated late messages remain (a 422 ms ack, a 200 ms scan): Wi-Fi, so nothing that
stops the robot may wait on it. Results: `*_parked_pc5_*`.

**Before the driving day (Fernando):** keep the PC on `Minnexico_5ghz` (wired to the router would be better still);
the PC's clock fixed (`fix_pc_clock.ps1`, "Clocks"); the step's D435 depth switch on for the height-map twin.

### Dec 5, driving in the toy room (battery, Claude driving through omni_mcp)

The robot on battery in the toy room, driven by Claude through the MCP tools: forward/back legs and spins at the AI cap
of 0.5 m/s (the console's AI speed limit), slow mode, in one room only. The Pi on channel 48 (`…b4:c8`, −41 dBm,
433 Mb/s the whole time), the PC on channel 149 (`…b4:cc`): two radios of the same router. The PC's clock was 1.3 s
behind (the clock script had not applied its peers; nothing here depends on it). Results: `*_toyroom*`.

**Baseline, parked in the toy room** (`link_all_toyroom_*`): round trip 64 B p50 3.6 / p95 14 / p99 19 / max 30 ms,
1400 B 4.0 / 15 / 20 / 23 ms, 0 loss: as good as next to the router.

**SLAM twin while driving** (`probe_drive_toyroom_slam.json`; twin with `--profile pi`, the robot's own mapping
settings and travel gates, so both SLAMs matched the same 27 scans):

| On the Pi, age at arrival (Pi clock − the scan's stamp) | p50 / p95 / max ms |
| --- | --- |
| `/scan_filtered` reaching a node on the Pi | 135 / 146 / 165 |
| `/pose`, the robot's own SLAM on the Pi | **257 / 386 / 420** |
| `/offload/pose`, matched on the PC, back on the Pi | **148 / 159 / 160** |
| `/map` robot / `/offload/map` PC | 191 / 224 / 554; 180 / 225 / 253 |

The Pi's SLAM adds 120–285 ms over the scan; the PC's adds ~13 ms, steady. The Pi was 65% busy (mean) during the probe.

**Soak while driving, 150 s** (`link_soak_drive_toyroom_*`, `pi_soak_drive_toyroom.jsonl`): nothing lost (pings
0 loss, frames to the PC 900/900, results to the Pi 1500/1500), medians unchanged (ping p50 3.6, frame delivery 9 ms),
but **7 seconds of 147 had stalls**: ping p99 143 / max 511 ms, 4 silences over 250 ms (the longest 518 ms); frames
p99 164 / max 518 ms, 10 gaps over 250 ms (the longest 673 ms); results to the Pi p99 168 / max 451 ms. The signal
stayed at −41 to −46 dBm and 433 Mb/s with no roaming and no counted retries, so the stalls aren't range. The Pi was
71% busy (mean, p95 87%, load 7.4): `unattended-upgrades` ran during the soak (~75% of a core) beside the camera
container (~80%) and `mcu_link` (~26%); a starved Pi delaying its own sends and acks is the likeliest cause, not the air.

**Reading it against the rule above.** The Pi's `/pose` at 0.5 m/s is 257 ms p50 (worst 420): between "no offload"
(≤ 150) and "build it" (≥ 300). The PC twin is at 148 ms, right at the floor the scan sets. The link has gaps over
250 ms even in one room, so the second condition fails as it stands. Not done yet: the far rooms, higher speeds (the AI
cap is 0.5 m/s; RC for 1.2–2 m/s), a soak with `unattended-upgrades` off, and the height-map twin (D435 depth off today).

**Later on Dec 5: the Pi's updates off, its SLAM found stuck, SLAM on the PC for real.**

- `unattended-upgrades` and the apt timers disabled on the Pi (rpi.md).
- PC clock fixed (`fix_pc_clock.ps1` as admin): 5.6 ms from the Pi (was 1.3 s).
- **The Pi's SLAM had stopped matching:** zero `/pose` during a full spin and a 1.2 m strafe (14:35–14:40; it matched
  27 scans at 14:04). The node was alive (lifecycle active, not paused, ~0% CPU on its main thread, its last log line
  the first loop closure's Ceres solve at 14:19). The robot kept showing a map pose because the last map -> odom is
  republished. Cause not found (guess: one bad scan stamp ahead of the clock, which slam_toolbox's gate then refuses
  everything before). A new map cleared it. Worth a `loc_monitor` check: SLAM alive but no pose for N m of travel.
- **Both SLAMs match few scans when the robot strafes and spins:** one pose each in 1.6 m of back/strafe at 0.3 m/s,
  seven in 6 m of strafes and spins (the travel gate is 0.25 m; slam_toolbox counts travel only, not turning). The
  EKF fuses vy, so it isn't lost lateral odometry. Open; it hits the Pi and the PC alike.
- **Test #2 (the Pi at speed):** not answerable yet. The AI's cap is 0.5 m/s and the stuck SLAM spoiled the first
  runs; at 0.5 m/s with fresh SLAM, see the poses above. RC at 1.2–2 m/s with `probe` running is still the test.

**SLAM on the PC, the Pi as fallback (`offload.sh takeover on|off|status`).**

| Piece | What it does |
| --- | --- |
| PC twin | `shadow.sh start slam` (`--profile full`: the robot's own gates), everything under `/offload/*`, fresh map |
| `tf_relay.py` (PC) | the robot's TF to `/offload/tf` without map -> odom; picks the PC SLAM's map -> odom out and sends it alone on `/offload/map_odom` at 20 Hz |
| `takeover_pi.sh` (Pi) | the console's slam_toolbox params in `/tmp` to standby (`transform_publish_period: 0`, `map_name: /slam_pi/map`, `.orig` kept), then the console's `slam_new`: its SLAM keeps running with nothing published to the robot |
| `arbiter.py` (Pi, bench job) | the robot's only `/map` and map -> odom (20 Hz, Pi clock + 0.2 s): the PC's, or the Pi's (its `/pose` x odom⁻¹ from `/odometry/filtered`) when the PC's hasn't arrived for 1.5 s; back to the PC after 5 s steady; status JSON on `/offload/arbiter` |

`takeover off` stops the arbiter, restores the params and starts a new map on the Pi's own SLAM. A reboot or a restart
of the robot step also restores everything (the params are temp files). If the arbiter dies, nothing publishes
map -> odom and Nav2 stops on stale TF. That's safe, but it isn't a fallback. Saving a map saves the Pi standby's (the
console's services are its).

- Tested parked: the PC SLAM frozen (SIGSTOP) → the arbiter switched to the Pi after 1.5 s; resumed → back to the PC
  31 s later (the PC's catch-up kept resetting the 5 s window).
- The two SLAMs' map -> odom differed by 2.5 cm after the first drive and 25 cm later, so a switch can jump by that much.
- **The first arbiter cost the Pi 2/3 of a core** (a Python TF listener on `/tf`, and the whole `/offload/tf` coming
  back over Wi-Fi): Pi 98.6% busy, scan age 132 → 178 ms. Now ~9%; Pi 60% busy driving, as without the takeover.
- The MCP lease ran out twice during a move, each time just after a new `ros2` CLI process joined domain 0 on the Pi
  or in WSL (discovery burst on a busy Pi; the renewal's 1 s timeout). It held with nothing spawned.

### Dec 5, speed ramp: Nav2 goals at 1–2 m/s, SLAM on the Pi vs on the PC

**The AI may now set the Go To speed itself, without RC.** Before this, Nav2 goals were held to the computer's cap
(mission_node `speed_cap`, 0.6 m/s on the Pi profile) and the AI cap of 0.5 m/s. Now `robot_goto(speed=...)` (or
`"max"`) asks for a speed. The console caps it at `ai.max_speed` (now 0.1–2.0, default still 0.5), the firmware
profile's limit and the speed mode's top. The result rides on the `nav_limits` effect as an override of the computer
cap, and only for an AI Go To. The page's own Go To got the same choice later that day: `goto.max_speed` (Go To ›
Top speed). 0, the default, keeps the automatic speed under the computer's cap. Above 0 it drives at that speed, past
the cap. Changed files: `console_ai.py` `_ai_goto`,
`missions.py` `_goto` and `_nav_limits`, `mission_node.py`, `console_defs.py`, the omni_mcp toolkit/client;
`test_ai.py` tests it.

For the bench: `ai_speed.sh V` sets `ai.max_speed`, and `probe_bg.sh LABEL S` starts the age probe without a deploy.
The probe now also reports odometry: `odom.v_max` and the SLAM poses that arrived while moving above 0.2 m/s.

**Ramp.** First a 1.5 m forward leg at 0.6 → 1.5 m/s, all fine: the 1.5 m leg took ~2.3–3 s at every cap. Then a
2.5 m east–west line (map −0.6 → 1.9, y 0.2, yaw 0: no turning, clear on both sides; the corridor beyond x 2.1 is
0.8 m wide, too narrow for speed). Out and back per run, speed mode medium (top 2.0), smoother accel 2 m/s².
`probe_line_{pi,pc}_*`:

| Run | v_max (odom) | Nav2 | End error | Poses moving | Pose age p50 / p95 ms: Pi SLAM | PC SLAM |
| --- | --- | --- | --- | --- | --- | --- |
| Pi SLAM, cap 1.0 | 1.04 | 2/2 succeeded | 1.9, 0.7 cm | 12 in 6.2 s | 241 / 438 | – |
| Pi SLAM, cap 1.5 | 1.53 | 2/2 | 0.4, 8.6 cm | 14 in 5.9 s | 353 / 490 | – |
| Pi SLAM, cap 2.0 | 1.89 | 2/2 | 3.0, 1.7 cm | 14 in 5.7 s | **528 / 936** | – |
| PC SLAM, cap 1.0 | 1.07 | 2/2 | 0.6, 1.9 cm | 12 in 6.0 s | (standby) 264 / 311 | **147 / 158** |
| PC SLAM, cap 1.5 | 1.52 | 2/2 | 4.1, 0.4 cm | 13 in 5.1 s | (standby) 261 / 345 | **149 / 160** |
| PC SLAM, cap 2.0 | 1.91 | 2/2 | 3.5, 2.8 cm | 15 in 5.6 s | (standby) 341 / 470 | **152 / 182** |

The scan's own age (the floor) was 133–136 ms p50 throughout.

- **The Pi's SLAM latency grows with speed.** It adds ~110 ms over the scan at 1 m/s and ~400 ms at 1.9 m/s (p95
  800 ms). At 1.9 m/s that is ~1 m of travel between the scan and its pose. **The PC's stays at 13–17 ms over the scan
  at every speed** (p95 ≤ 182 ms). The standby Pi SLAM matched the same scans as the PC (Pi rows 12–15 poses) and was
  as slow as the active one.
- **Nav2 didn't care, here.** All 12 fast legs succeeded on either SLAM, ending within 4 cm (one 8.6 cm). The EKF's
  odometry carries the pose between SLAM corrections, and on one straight 2.5 m line in a mapped room the corrections
  are small. The latency should matter where corrections are large: long runs, slip, the changed house, relocalizing.
  That test isn't done.
- **The takeover held at speed:** no switches (`/offload/arbiter`: source pc, 8959 PC transforms, 0 switches). The
  PC's and the Pi standby's map -> odom differed by 5 mm / 0.07° at the end (fresh map, one room).
- **SLAM sees few scans at speed:** 12–15 poses in 5–6 s of motion (≈5 m), below the 0.25 m travel gate's ~20. The
  same for both SLAMs, so it isn't the Pi.
- The Pi was ~50% busy right after the runs (camera container 57%, `mcu_link` 29%, EKF 14%).
- One console call (`robot_task`) had no reply in 5 s during a 1.5 m/s leg. The task itself had succeeded; the next
  status was fine.
- **Pack current** (`power_bg.sh LABEL S`: `power_log.py`, the INA3221's `i_bus` at 10 Hz; `power_line_*`, measured
  after the ramp, battery ~50%, 22.4–22.9 V). Parked with everything running: 0.73 A, 16.5 W. Moving at the 1.0 cap:
  mean 1.08 A / 24 W, peak 1.59 A / 36 W. At the 1.5 cap: mean 1.15 A / 26 W, peak 1.64 A / 37 W (~1.36 A at cruise).
  Sag ≤ 0.4 V. The 2.0 run wasn't logged (another AI session took the lease). The 10 Hz samples may miss spikes
  shorter than ~100 ms.
- `takeover status` printed "no arbiter" while the arbiter ran: its 4 s CLI echo missed discovery on the busy Pi. It now
  checks the process first and waits 12 s. The arbiter's log is `/tmp/offload_arbiter.log` on the Pi.

### Dec 15, parked: what offloading saves the Pi (no driving; arm not stowed)

The robot parked on its battery, the robot step as at boot (arm, lidar, navigation, a scratch map), the console's page
open. Both computers on `Minnexico_5ghz`, the same radio (`…b4:c8`, channel 48; the PC had fallen back to 2.4 GHz until
Fernando moved it: the band is now reported and warned about, rpi.md). PC clock 8 ms from the Pi. `pi_sample.py`, 75–150 s
each, `results/pi_d15_*.jsonl`.

**Two DDS faults kept the PC out of the robot's graph** (fixed in `ros/tools/pc_agent.sh` + `ros/tools/dds_peers.py`):

- `ROS_STATIC_PEERS=omni-cam.local` reaches only participant ids 0–3 (Fast DDS's UDP `maxInitialPeersRange` 4: the
  robot step's first four processes), so mission_node never heard the PC's host_agent: the console's SLAM › Run on:
  Main PC had never worked on the real robot ("The main PC isn't heard from"). The twins of Dec 4–5 only needed early
  participants. The PC now uses a profile listing the Pi's discovery port for ids 0–59.
- WSL's mirrored networking makes the PC's participants advertise `10.255.255.254` (loopback0) too, and the Pi sent
  every message there as well: 1.7 MB/s twice over its Wi-Fi (tcpdump on the Pi). The profile limits UDP to the PC's
  LAN address and localhost: the dead copy fell to 9 kB/s and the Pi's load average from 5.2 to 3.6.
- A long-running Pi node (the SLAM arbiter) that had matched the PC's processes before a PC-side restart never received
  from the new ones until it was restarted (moving SLAM to the robot and back). A PC agent restart while SLAM runs on
  the PC may therefore leave the robot on its own SLAM: open.

| Pi, parked | busy % mean (p95) | load | Pi Wi-Fi send | Biggest |
| --- | --- | --- | --- | --- |
| Baseline: all on the Pi, no depth | 64 (68) | 9.4 | 0.2 MB/s | Nav2 75 % of a core, mcu_link 23, EKF 17, mission_node 17, rosbridge 17, SLAM 8 |
| SLAM on the PC (console's feature) | 63 (67) | 11.8 | 0.27 MB/s | the standby SLAM still runs; the arbiter 9 % replaces SLAM's 8 % |
| … the first ~2 min after the switch | 89 (99.8) | 26 | | restarts and discovery: don't switch while driving |
| Nav2 on the PC (full profile), SLAM on the Pi | **43 (49)** | 8.1 | 0.54 MB/s | Wi-Fi driver 4.5 % |
| Depth on, all on the Pi (Nav2 + height layer + height map 2 Hz stride 2) | 72 (75) | 11.3 | 0.15 MB/s | Nav2 80, height map 23 (idle: arm out) |
| Depth on, Nav2 + height map (5 Hz, every pixel) on the PC | 47 (51) | 5.2 | 3.5 MB/s | the D435 driver 5.6 %; half the send was the dead copy |
| … with the LAN-only profile | **46 (49)** | **3.6** | 1.6 MB/s | |

- **SLAM on the PC saves the Pi nothing**: parked, SLAM is idle behind its travel gates, and driving its standby matches
  the same scans (Dec 5). Its value is latency: 150 ms against 250–530 ms at 0.5–1.9 m/s (Dec 5).
- **Nav2 is the lever**: ~0.85 of a core, and on the PC it runs the full profile (MPPI 2000 × 30 at 20 Hz, a 12 m local
  costmap at 5 Hz) instead of the Pi's. The PC's Nav2 came up in ~40 s on the robot's TF, scans and map, the robot's
  console reported "Nav2 is active (14/14): Go To, Patrol and Explore can run", and a ComputePathToPose on the PC
  succeeded. Not driven: its /cmd_vel over Wi-Fi to mode_manager is untested. Since Dec 15 it is the console's
  Navigation › Run on: Main PC (`omni_console/nav_host.py`, `pc_nav.py`, `omni_bringup nav_stack.launch.py`).
- **The height map**: on the PC a full frame (every pixel) takes **17 ms median** (89 max; twin with /arm/out ignored,
  outputs under /offload) against the Pi's 457 (137 at stride 2, Dec 4). The arm being out of stow skipped every frame
  on both computers, so the Pi's 23 % above is the idle node; driving it is ~40 % (Dec 4).
- **The stop path stays local**: mode_manager's guard reads only the lidar; the height map feeds only Nav2 (its layer
  and /speed_limit), so with both on the PC a lost link stops self-driving (no /cmd_vel) and the guard is untouched.

## Dec 16, the robot network (parked)

The Pi on the TP-Link's `omni-robot` (5 GHz ch 165, 20 MHz; the PC wired to it; rpi.md): 120 pings 0 lost, median 4 ms,
max 5 ms. Through the console's Navigation › Run on: Main PC (depth off): the PC's Nav2 up and reported active by the
robot; the Pi **62.6 → 32.4 %** busy (p95 66.7 → 37.0), load 12.9 → 3.2; back on the robot in ~1 min. Needed on the way:
WSL's Hyper-V firewall rule widened to 192.168.0.0/24 (WSL blocked most of the robot's DDS: the PC's Nav2 hung loading
its own components), request seqs from the clock, and silence ignored while a Nav2 starts (reports held back 19 s+ each
way by discovery).

- **Fast DDS 2.14.7 deadlocks.** The robot's Nav2 container ran on (52 % CPU) but vanished from the graph (`ros2 node
  list` showed every other process): gdb showed `dds.udp.7448` (discovery receive) in `PDP::removeWriterProxyData` →
  `WriterProxy::stop` → `ResourceEvent::unregister_timer`, waiting on `dds.ev.0`, which waited in
  `PDP::check_remote_participant_liveliness` for the PDP mutex the first holds. Any departing process (a switch, the
  arm's wake, each `ros2` CLI call) can trigger it. Cyclone DDS is the next thing to try.
- **Depth on: the button failed.** The PC's height map logged "0 frames (no camera pose); camera silent", and the PC
  lost the robot 26 s after its Nav2 ran. Not separated yet from the deadlock above.
