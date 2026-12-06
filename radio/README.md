# TX15 model for the omni robot

Everything that goes on the RadioMaster TX15's card for the omni robot (the SO-101 arm robot): an EdgeTX model, a full-screen HUD widget, voice callouts, a theme and the robot's pictures. Built from the Air75 package (`Drone/Air75 ii/tx15 model`), with its look and palette, its tooling and its lessons (LED button names, the heartbeat that keeps callouts alive outside app mode, callouts that adopt switch positions silently at boot).

**Installed on the radio Nov 29, 2026** (33 new files, nothing overwritten). The firmware reads the receiver since Nov 30 (`firmware/lib/omni_fw/crsf.h`: channels and link, shown on the console's RC page); it doesn't send telemetry yet, so the HUD's robot side stays empty. See "Telemetry contract".

## The model

`MODELS/model4.yml`, name **OMNI**, label Robot, **receiver number 2** (ELRS model match: the robot's receiver, bound with this model selected and model match on, answers only this model; the Air75 has none, the wheeled-leg robot 1). Internal ELRS module, CRSF, 16 channels, failsafe "not set" (the receiver stops sending, which the firmware reads as `rc_ok = 0`).

| CH | Control | Robot | Firmware / ROS |
| --- | --- | --- | --- |
| 1 | right stick X (Ail) | strafe right | `rc[0]`: `vy = -rc[0]` |
| 2 | right stick Y (Ele) | forward | `rc[1]` |
| 3 | left stick Y (Thr) | not used | |
| 4 | left stick X (Rud) | turn right | `rc[3]` |
| 5 | **SD** | **drive** when fully down (SD is 3-position on this radio; the robot needs > 0.5) | `rc[4]`: always through the robot computer with the lidar guard; with no computer it drives nothing |
| 6 | **SF** (momentary) | **hold the lidar guard off** while pressed | `mode_manager` `rc_bypass_channel: 6` |
| 7 | **SC** | **speed mode** (Dec 1): up **slow**, middle **medium**, down **fast** | `rc[6]`: `mode_manager` `rc_speed_channel: 7`; it rules while the radio is linked, else the console's Speed buttons (Dec 5, the one global limit: slow 0.8 m/s with the kid profile, medium 1.4, fast 2.0; nothing faster for now) |
| 8 | **SA** | **3-position (Dec 2, Fernando): up off, middle DIRECT, down RAW** | `rc[7]`: middle (> −0.5) the firmware's MANUAL, the sticks to the base at the speed switch's top (SC: 0.8 / 1.4 / 2.0 m/s, turns 2 / 2.5 / 3 rad/s, Dec 5; firmware.h MANUAL_SPEEDS, once the Dec 5 firmware is flashed) through its ramp (acceleration and braking limits, no traction control); down (> 0.5) RAW, the sticks' speeds straight to the wheels with no ramp (grip tests); both with **no lidar guard**, whatever the computer is doing. Middle ↔ down is no new flip. HUD chip DIRECT / RAW. The only way into MANUAL, and only on a flip (SA seen up on a live link first: a radio switched on with SA down, or a link that returns, never starts it); SA up or a lost link ramps to rest. HUD: DIRECT in red, GUARD NONE, "direct drive, no guard" / "direct drive off" |
| 9 | SB | spare | beyond the firmware's 8 channels |

Power-on check: every switch up (SD up = not driving, SC up = slow, SA up = not direct). The throttle warning is off (the robot ignores the throttle stick).

Screen 1 is the **OMNI HUD**; screen 2 keeps the stock BattAnalog + Micro Values pair as a fallback.

## The HUD

`WIDGETS/OMNIHUD/main.lua` (EdgeTX 2.11+ LVGL). Grey/blue like the Air75's, with the robot drawn top-down in its filament colours.

- **Header:** DIRECT / DRIVE / SAFE chip (SA, then SD, live; DIRECT red), **TIMER** (S1 or tap), **BATT ALM** on/mute (S6 or tap), the radio's own battery, link quality.
- **Robot battery** (left): arc and percentage, pack volts, volts a cell and mAh drawn. 6S LiPo: amber at 3.65 V a cell, red at 3.50 (21.0 V, the robot's ramped stop). The robot's own `Bat%` when sent, else a resting LiPo curve with 0 % at the stop. `NO PACK` when the Teensy answers under 5 V (USB on the bench); `NO ROBOT` when only the receiver answers.
- **Tiles:** current (A), power (W = V x A), sticks (translation demand %, turn bar beneath; amber while driving).
- **Link strip:** RSSI, SNR, TX power, RF mode (the receiver's own stats, there from binding).
- **State chips** beside the robot's picture: **ROBOT** (SAFE, ACTIVE, DIRECT, E-STOP, FAULT, BOOT; unknown words shown as sent), **GUARD** (BYPASS while SF is held, NONE in firmware MANUAL, ON otherwise, `--` without the robot; the console's guard switch is not visible to the radio), **SPEED SC** (SLOW green, MED blue, FAST amber: the switch, live with or without a link), **FAULT** (the first flag, `+` if more). HEADING gave its place to SPEED on Dec 1 (no heading telemetry yet; `headingText` is kept for when the firmware sends it).
- **DRIVE TIME** (bottom): counts while SD is on, holds when off, restarts on the next drive.
- **NO TELEMETRY** covers the right side without a link; switches and sticks stay live.

Widget settings (long-press -> Settings): `Sounds` (all callouts), `BattAlarm` (on by default), `TimerSw` (any source toggles TIMER). The TIMER / BATT ALM buttons only take touches in full-screen app mode (double-tap the HUD); S1 / S6 and the settings always work.

### Callouts

On changes only (positions at boot are adopted silently), from the widget's 10 Hz tick, whichever screen is showing: **drive on / off** (SD), **guard off / on** (SF), **direct drive, no guard / raw drive, no limits / direct drive off** (SA middle / down / up), **speed slow / medium / fast** (SC), the robot's state changes (**robot safe**, **robot active**, **direct drive, no guard**, **emergency stop**, **fault stop**; never off a dropped link), and the battery: **robot battery 25 percent** once, **robot battery critical, park now** at 10 % then every 10 s. The battery percentage is smoothed (EMA ~2 s) and must hold 0.8 s past a threshold, so an acceleration's sag doesn't call it. SAPI voice, `tools/sounds.json`; 6-character copies (`omn*.wav`) for Special Functions.

## Telemetry contract (to implement in the firmware)

The HUD reads standard CRSF sensors, which EdgeTX decodes itself, so the robot needs no Lua-side protocol. The Teensy owns the receiver (Serial2, 420 kbaud; TX on pin 8 already reserved for telemetry, `board_teensy41.h`) and should send, a few times a second each:

| CRSF frame | EdgeTX sensors | From |
| --- | --- | --- |
| 0x08 battery | `RxBt` pack V, `Curr` A, `Capa` mAh drawn, `Bat%` | INA226 (pack voltage and total current) |
| 0x21 flight mode (text) | `FM` | `"<STATE>[ <FLAG> ...]"`, at most 15 characters |
| 0x1E attitude | `Ptch`, `Roll`, `Yaw` | BNO085 game rotation vector (for a HEADING display; its chip gave way to SPEED Dec 1) |

`STATE` is the MCU mode: `BOOT`, `SAFE` (DISARMED), `AUTO`, `MANUAL`, `ESTOP`, or `FAULT` when the fault stop is latched. Flags are short names of the fault bits (`NOLINK` no host CMDs, `LOWBAT`, `MOTOR`, `SILENT`, `IMU`, `BUMPER`), worst first, e.g. `FAULT LOWBAT`, `AUTO NOLINK`. The text is the one guaranteed to relay over ELRS (the wheeled-leg robot's private 0x24 frame was never confirmed to), so it carries the state. Until this exists the HUD shows the receiver's link and the radio's own switches only.

## Tools

Venv `C:\Users\ferna\.venvs\omni-radio` (`radio/requirements.txt`: pillow, numpy, lupa).

| Script | Does |
| --- | --- |
| `make_model.py` | writes `MODELS/model4.yml` (channel map, receiver number, sensors, screens) |
| `make_theme.py` | the OmniGrey theme images, `IMAGES/omni.png` (model select) and `omnibot.png` (HUD) |
| `make_sounds.py` | the callouts from `sounds.json` (Windows SAPI, 32 kHz mono) |
| `check_lua.py` | behaviour: 30 scenarios against a mock EdgeTX API (states, guard, faults, battery thresholds, sag, adopt-at-boot, the speed switch's callouts, a dropped link, buttons, the no-refresh heartbeat) |
| `check_layout.py` | geometry: no text overflows, spills or collides, at 4 zone sizes x 6 data sets (font widths estimated ~10 % wide) |
| `preview_hud.py` | draws the full-screen HUD per data set into `radio/preview/` (Consolas, an approximation) |
| `install_to_radio.py` | copies `sdcard/` to the card; dry run by default; never touches `radio.yml` or `labels.yml`; refuses if `model4.yml` holds another model or another model uses receiver 2; backs up anything it overwrites to `/BACKUP/omni-*` |

```
python tools/check_lua.py
python tools/check_layout.py
python tools/make_sounds.py --check
python tools/install_to_radio.py            # plan
python tools/install_to_radio.py --apply    # write
```

## Bench checklist

- [ ] Model select shows **OMNI** with the robot picture; selecting it plays nothing.
- [ ] Power on with SD down: the switch warning asks for it up.
- [ ] SD down / up: "drive on" / "drive off", header chip DRIVE / SAFE, DRIVE TIME runs / holds.
- [ ] SF held: "guard off", GUARD chip BYPASS; released: "guard on".
- [ ] Sticks: STICKS tile follows the right stick, the turn bar the left stick X.
- [ ] S1 starts / stops TIMER; S6 mutes / unmutes BATT ALM.
- [ ] Bind the robot's receiver with OMNI selected; turn ELRS model match on (ELRS Lua): the link strip fills and NO TELEMETRY clears.
- [ ] Once the firmware sends telemetry: pack volts match the INA226, ROBOT follows the console's mode, HEADING follows the robot turning.
