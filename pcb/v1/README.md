# pcb/v1: Teensy 4.1 carrier (schematic draft, for review)

A two-layer breakout for the robot's Teensy 4.1: every header pin to a JST XH connector (2–7 pins), the CAN
transceivers as plug-in modules, and only the few parts a bare breakout can't do without. **Status (Nov 29): rev D
placed and silkscreened (`omni_carrier.kicad_pcb`, 92 × 60 mm), for Fernando's check before routing.** The edge
connectors turned (notches inboard) after the first route, so `omni_carrier_routed.kicad_pcb` is stale: reroute
(`tools/route.py`) once the placement is approved, then export the Gerbers.
Every part is through-hole (Fernando solders by hand). Target fab: OSH Park 2-layer (6 mil trace/space, 13 mil drill,
7 mil annular ring, 1.6 mm, ENIG, $5 per square inch for three).

**Rev D (Nov 29, Fernando, after the pre-order review):** Q1 a PN2222A with a 1k base resistor (the 2N7000's 0.8–3 V
threshold was marginal at 3.3 V); the spares grouped by peripheral, each with GND and 3V3 (SPI1, two UART pairs, PWM,
analog); the bias resistors and solder jumpers dropped (the Teensy's internal pull-ups / pull-downs); J5 an XH4 with
the ELRS receiver on a lead (its pad pitch is under 2.54 mm, so the plug-in socket is gone); silkscreen pin names on
every connector; the board 92 × 60 mm (was 102 × 62); every edge connector's notched wall facing into the board, its
bulk toward the edge (so each row's pin order runs the other way along the edge). Kept as they were (his call): USB-only power, the RGB
LED driven straight from the pins, the separate IMU power plug, CAN without a ground wire (the motors share the
robot's ground, and the INA modules' GND ties the carrier to it through the I2C cables).
How the board sits in the robot: [robot_block_diagram.html](robot_block_diagram.html) (published as an artifact).

| File | What |
| --- | --- |
| `tools/gen_sch.py` | **The source.** Generates the schematic, the project's symbol/footprint libraries and `nets.json` (the intended connectivity). Edit this, not the sheet, until the schematic is approved; after that KiCad is the source |
| `tools/check.py` | KiCad ERC; KiCad's netlist against `nets.json`; every Teensy pin against `firmware/lib/omni_fw/board_teensy41.h` (and the firmware changes this board needs); the review PDF |
| `omni_carrier.kicad_sch` / `.kicad_pro` | Open in KiCad 10 |
| `omni_carrier.kicad_sym`, `omni_carrier.pretty/` | Teensy 4.1 (outer 48 pins) and the SN65HVD230 module; the Teensy's 2 × 1x24 socket footprint and the Ø12 buzzer's (slotted pin 2). (J5's plug-in receiver footprint and `tools/elrs_model.py` went with rev D: git history) |
| `tools/buzzer_model.py` → `models/buzzer_12085.step` | BZ1's 12085 buzzer (Ø12 × 8.5) in its footprint's 3D frame |
| `models/teensy_4_1.step`, `models/can.step`; `tools/paint_models.py` → `*_colour.step` | Fernando's Teensy 4.1 and SN65HVD230 module models (copied from `cad/v16/reference/electronics`, his SolidWorks parts; no colours), and the painted copies the footprints use |
| `tools/colour_step.py` → `out/omni_carrier_colour.step` | **The board for the CAD:** KiCad's STEP export, every face coloured (see Board, STEP) |
| `out/omni_carrier_schematic.pdf` | The sheet for review (A2) |
| `tools/gen_pcb.py` | Places the footprints and writes the silkscreen on `omni_carrier.kicad_pcb` (runs in KiCad's Python) |
| `tools/route.py` → `omni_carrier_routed.kicad_pcb` | The routed board (Freerouting, GND poured both sides): **the board to order** |
| `robot_block_diagram.html` | The whole robot's power and signal block diagram |

```powershell
cd pcb/v1
& $env:USERPROFILE\.venvs\omni-robot-sim\Scripts\python.exe tools/gen_sch.py
& $env:USERPROFILE\.venvs\omni-robot-sim\Scripts\python.exe tools/check.py    # ERC 0, netlist = intent, firmware pins
```

## The robot around it (Fernando, Nov 17)

- **One main switch, which is also the e-stop**, right before the 30 A fuse: it cuts the whole robot, the computer
  and the Teensy included. There is no separate e-stop circuit, no contactor and no power board: the converters
  (19 V, 12 V, 5 V) are discrete DC/DC modules, and the four AK40-10s take the pack directly with no fuses of their
  own (they limit their own current).
- **One common ground** in the robot; CAN carries no ground wire.
- **USB:** the BMAX B8A Pro's four A and one C ports are all taken without a hub (D435, Teensy, servo adapter, lidar
  adapter, mic), and the GMKtec M5 Ultra has fewer. Proposed: a powered USB 2 hub on the 5 V rail for the lidar adapter,
  the mic and the servo adapter (plus spares); the D435 (USB 3) and the Teensy keep direct ports.

## Design (rev D)

- **Power: the Teensy runs from USB only.** +5V on the connectors is the Teensy's VIN (= VUSB, trace intact); +3V3 is
  its regulator (~250 mA for the BNO085, the CAN modules ≤ 20 mA each, the 3V3 LED and the spares).
- **Through-hole only:** standing 1/4 W resistors (2.54 mm pitch), radial capacitors, a PN2222A (TO-92), a
  1N4148 (DO-35), a 3 mm LED; the Teensy (2 × 1x24) and the CAN modules (1x6) in 0.1 in sockets.
- **CAN1 (J6: H, L):** the AK40-10s are daisy-chained in the harness. The SN65HVD230 module (U2, `components/can`;
  pins 3V3, GND, CTX, CRX, CANH, CANL) carries its own 120 Ω, terminating this end; **the far end of the chain needs
  the second 120 Ω** (harness or last motor). **CAN3 (J10: H, L):** reserved payload bus, U3 fitted when used.
- **IMU, the BNO085 board in `components/imu`:** J4 = VCC, GND; J3 = SCL, SDA, AD0, CS, INT, RST in the board's own
  order, so the cable runs straight. In SPI mode SCL is SCK (13), SDA is MISO (12), AD0 is MOSI (11) (BNO08x pin
  functions; VERIFY on the board). PS0/PS1 are tied high on the board; BOOTN is not wired.
- **Pack voltage: the INA226 (Nov 19, Fernando).** No divider on the board any more (it was J1 + 100k/10k on A17): the
  INA226 already sits on the pack's high side after the fuse, and its bus-voltage register reads the pack (0-36 V,
  1.25 mV steps, better than the divider through the Teensy's ADC). Pin 41 (A17) is a spare on J19. The 21 V stop now
  depends on I2C, so the firmware must treat a missing or stale INA226 reading as a low pack (fail safe). VERIFY on
  the module bought that its VBUS pin sees the pack (on some INA226 boards VBUS is tied to IN−, on others it is a
  separate pin to wire to it).
- **Buzzer (BZ1, on the board, Nov 18):** a 12085 passive magnetic buzzer (Ø12 × 8.5 mm, 42 Ω, 5 V;
  `components/buzzer`) soldered straight to the carrier, no lead. Q1, a PN2222A NPN (TO-92, legs E B C; rev D, was a
  2N7000), switches its low side through a 1k base resistor (R13, ~2.5 mA from the pin, forced beta ~50 at 120 mA) with
  a 100k base pull-down (R12, off while the pin floats at reset); a 1N4148 flyback to +5V; firmware `tone()` drives
  it (a passive buzzer needs the square wave). About 120 mA peak from USB 5 V, ~60 mA average while sounding.
  Footprint `omni_carrier:Buzzer_D12_P6.5-7.6_Slot`: pin 1 = + (square pad, marked +), pin 2 in a plated slot that
  takes either common pin pitch (6.5 or 7.6 mm). **VERIFY the pitch and + mark on the delivered buzzers.**
- **RGB status LED (J15: R, GND, G, B, Nov 18):** common cathode, driven straight from pins 28 (R), 29 (G), 5 (B)
  through the board's 330 / 100 / 100 Ω (~4 mA each at 3.3 V; VERIFY brightness on the LED chosen). J15 is in the
  LED's own leg order (R, cathode = the longest leg, G, B), so the LED can solder straight into J15's holes instead of
  the XH (2.50 vs 2.54 mm: 0.12 mm over the four legs) or sit on a lead. VERIFY the leg order on the LED bought.
- **NeoPixel strip (J20: +5V, DIN, GND):** driven straight from pin 35 (Serial8 TX, so WS2812Serial can update it
  without blocking the 1 kHz loop) through 330 Ω; Fernando has run strips on 3.3 V data. +5V here is USB, so short
  strips only (~10 pixels at modest brightness); a longer strip takes 5 V from the 5 V converter at the strip and only
  DIN + GND from here.
- **ELRS receiver (J5, XH4, on a lead; rev D, Nov 29, Fernando):** the HPXGRC ELRS 2.4 GHz receiver
  (`components/radio receiver`: 20 × 11 mm, 0.8 g, four pads T R V G on one short edge, a U.FL and a 40 mm T
  antenna). Its pad pitch is under 2.54 mm, so it no longer plugs into the board (Nov 18-28 it sat on a 1x4 socket):
  a short lead from its pads to J5, in their order read from the G end, G, V, R, T = J5's 1-4 (GND, 5 V, its RX ←
  Teensy TX2 (8), its TX → Teensy RX2 (7)); the silk names them G V R T. Mount it where its antenna stands clear of
  the computer and the converters.
- **Power monitors on I2C (pins 18/19):** J12 to the INA3221, J21 to the INA226, same bus; the modules' own pull-ups
  serve it. Both sit with the converters, on cables, so no rail current crosses the carrier.
- **Spares (J11, J16–J19), grouped by peripheral (rev D):** every remaining header pin, each connector with GND and
  3V3: J11 SPI1 (27 SCK1, 26 MOSI1, 39 MISO1, 38 CS1), J16 Serial3 + Serial4 (16/17 also Wire1), J17 Serial1 (also
  CAN2: the escape route if CAN1 fills) + Serial5, J18 PWM (2, 3, 33, 36, 37), J19 analog + GPIO (40 A16, 41 A17, 32,
  34). Pin 26 is on both J11 (MOSI1) and J13 (CAM_STROBE, the parked catch robot's): use one. No bias parts: the
  Teensy's pins have internal pull-ups / pull-downs (`pinMode(INPUT_PULLUP / INPUT_PULLDOWN)`); an open-drain line
  that needs a strong pull-up gets it at the far end.

## Power monitoring

| Monitor | Measures | Shunt | Full scale |
| --- | --- | --- | --- |
| **INA226** (rated to 36 V), J21, set to 0x41 | **Robot total current** and **the pack voltage** (bus voltage), high side after the fuse | external 50 A / 75 mV (1.5 mΩ) | ~55 A; 36 V |
| INA3221 CH1, J12 | **Arm 12 V** (1 A typical, 6.7 A peak est) | 10 mΩ 2512 (replace R100) | 16.4 A |
| INA3221 CH2 | **Computer 19 V** (1.6 A typical, 3.4 A peak) | 20 mΩ 2512 | 8.2 A |
| INA3221 CH3 | 5 V rail (display, audio, USB hub) | 50 mΩ 2512 | 3.3 A |

**Why the total isn't on the INA3221:** its inputs are rated 0–26 V absolute maximum and a full 6S pack is 25.2 V,
so regen or a charger spike can exceed it, and its module's traces aren't for 20 A bursts. The INA226 (GY-INA226
class modules, 36 V) on an external shunt takes the pack current, and its bus voltage is the pack voltage.

## Connectors

Pin 1 first; the silkscreen names every pin beside it (the far end's own names where it has them: the BNO085 board's
pads, the receiver's G V R T; spares by Teensy pin number) and each connector's name and function.

| Ref | Pins | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| J3 BNO085 data | XH6 | SCL = SCK (13) | SDA = MISO (12) | AD0 = MOSI (11) | CS (10) | INT (9) | RST (6) | |
| J4 BNO085 power | XH2 | VCC (3V3) | GND | | | | | |
| J5 ELRS (on a lead) | XH4 | GND (rx G) | 5 V (rx V) | TX2 (8) → rx R | RX2 (7) ← rx T | | | |
| J6 CAN1 | XH2 | CAN H | CAN L | | | | | |
| J10 CAN3 | XH2 | CAN H | CAN L | | | | | |
| J11 SPI1 | XH6 | GND | 3V3 | 27 SCK1 | 26 MOSI1 (= J13's STROBE) | 39 MISO1 (A15) | 38 CS1 (A14) | |
| J12 INA3221 | XH4 | 3V3 (VS) | GND | SDA (18) | SCL (19) | | | |
| J13 camera / sync | XH4 | GND | CAM_TRIG (24) | SYNC_OUT (25) | CAM_STROBE (26) | | | |
| J15 RGB LED | XH4 | R (28) | GND | G (29) | B (5) | | | |
| J16 UART | XH6 | GND | 3V3 | 14 TX3 | 15 RX3 | 17 TX4 / SDA1 | 16 RX4 / SCL1 | |
| J17 UART | XH6 | GND | 3V3 | 1 TX1 / CTX2 | 0 RX1 / CRX2 | 20 TX5 | 21 RX5 | |
| J18 PWM | XH7 | GND | 3V3 | 2 | 3 | 33 | 36 | 37 |
| J19 analog / GPIO | XH6 | GND | 3V3 | 40 (A16) | 41 (A17) | 32 | 34 (RX8) | |
| J20 NeoPixel | XH3 | 5 V | DIN (35) | GND | | | | |
| J21 INA226 | XH4 | 3V3 (VS) | GND | SDA (18) | SCL (19) | | | |

[Catch-robot functions on the spares, kept in the firmware's pin map: RoboClaw 14/15, servo bus 17, DShot 2/3,
IR 36, beams 32/33, bumpers 37/38.]

## Board (rev D, Nov 29)

`tools/gen_pcb.py` (KiCad's own Python: `"C:\Program Files\KiCad\10.0\bin\python.exe" tools/gen_pcb.py`, after
`tools/check.py`) builds `omni_carrier.kicad_pcb` from the netlist, with each footprint linked to its symbol (so
KiCad's Update PCB from Schematic still works), OSH Park's 2-layer rules and the silkscreen; `tools/route.py` routes
it into **`omni_carrier_routed.kicad_pcb`, the board to order**. Renders: `out/placement_top.png` (placement),
`out/placement_iso.png`, `out/route/routed_top.png`, `routed_bottom.png`; copper `out/route/routed_F.svg`,
`routed_B.svg`.

- **Size: 92 × 60 mm** (8.6 sq in, about $43 for three at OSH Park; was 102 × 62, $49). Both sides under 100 mm.
- **Bands from the top (board x = robot +x, board y down = robot −y):**
  - the top row of plugs (J4, J3 IMU; J20 NeoPixel; J15 RGB; J5 ELRS) and their silk names;
  - the Teensy, USB end at the left edge (robot −x, toward the computer);
  - a middle band: the CAN modules U2 / U3 standing at the left over J6 / J10, J19, the LED / NeoPixel resistors,
    the buzzer switch (Q1, R13, R12, D1), the bulk caps and the 3V3 LED;
  - the bottom row (robot −y, toward the motor leads' slot and the converters): J6 CAN1, J10 CAN3, J12 INA3221,
    J21 INA226, J13 sync, J17 UART.
  - Right of the Teensy's far end: BZ1, J18 standing along y, and the right-edge column J11 (SPI1), J16 (UART)
    between the corner holes.
- **Connector orientation (Fernando, Nov 29):** every edge XH header's notched wall (the thin side, 2.35 mm from its
  pins) faces into the board and its bulk (3.4 mm) the edge: the top row turned 180° (pin 1 at the right: J5 reads
  T R V G left to right), the bottom row 0° (pin 1 at the left), the right column 90° (notches toward the board's
  middle). J18 and J19 inside the board keep their notches toward the Teensy.
- **Mounting: four M3 holes at the corners**, 3.5 mm in from both edges: board (3.5, 3.5), (88.5, 3.5), (3.5, 56.5),
  (88.5, 56.5), **85 × 53 mm apart** (rev C: 95 × 55); each corner kept clear 7 mm for an M3 pan head (Ø6.5).
- **Silkscreen:** pin names (0.8 mm) beside every connector's pins, the connector's name and function (1.0 mm) past
  them, each small part's value beside it (330, 100, 1k, 100k, PN2222A, 4148, the caps' rail); the footprints'
  reference designators hidden. On the back, between the Teensy's socket rows: the board's name, revision and date.
- **Height over the board's top (from the models, Nov 19; VERIFY against the CAD's 25 mm envelope):** the Teensy on
  its 8.5 mm sockets 15.9 mm; each CAN module standing in its 1x6 socket 25.7 mm (on a right-angle header; a straight
  one lays it flat); an XH plug with its wires about 20 mm; the buzzer 8.5 mm.
- **3D models:** U1 = KiCad's two 1x24 sockets + Fernando's Teensy 4.1 seated on them; U2 / U3 = the SN65HVD230 module
  standing in its socket (added by `gen_pcb.py`, `gen_sch.CAN_MODEL`); BZ1 = the 12085. `tools/paint_models.py`
  paints copies of his uncoloured SolidWorks models so KiCad's 3D view shows them.
- **STEP for the CAD: `out/omni_carrier_colour.step`** (`tools/colour_step.py`, omni-robot-sim interpreter, after
  `gen_pcb.py`): KiCad's export rewritten as one part with a colour on every face (SolidWorks ignores KiCad's solid
  colours). KiCad's frame: x 0..92, y −60..0, the board's underside at z 0. `cad/v16` still places rev C (102 × 62,
  `tools/electrical.py` CARRIER_CONN, holes 95 × 55) until it adapts to rev D.
- **Fab rules in the project file:** `gen_pcb.py` writes OSH Park's limits (0.152 mm track / space, 0.33 mm drill,
  0.178 mm ring, 0.381 mm copper to edge) and the net classes (signals 0.2 mm, power +5V / +3V3 0.3 mm, 0.2 mm
  clearance, vias 0.8 / 0.4 mm) into `omni_carrier.kicad_pro`; KiCad keeps a board's rules there. Q1 is on
  `TO-92_Inline_Wide` (2.54 mm pitch; spread the PN2222A's legs): the 1.27 mm footprint's copper ring is 0.15 mm.

## Routing (rev D, Nov 29; stale since the connectors turned, reroute after the placement check)

`tools/route.py` (KiCad's Python, after `gen_pcb.py`; KiCad closed) exports the placement to Specctra, runs
Freerouting, imports the result, pours GND and stitches it, and writes `omni_carrier_routed.kicad_pcb`.
`route.py --finish` redoes only the pours and stitching on the routed board.

- **Result:** every connection routed on two layers: 533 track segments (2.8 m), 13 signal vias, 79 GND vias (77
  stitching, 2 joining cut-off pads; all tented); KiCad DRC against the OSH Park rules (all severities, zones refilled): **0 violations, 0 unconnected**
  (`out/route/drc_routed.json`).
- **GND is the two pours, not tracks:** `drop_nets` takes the GND net out of the router's job (routing it as tracks
  stalled at 33 unrouted). Every GND pad is through-hole, so both pours reach it. A 3 mm grid of vias (clear of
  tracks, pads, courtyards and silk text) joins the two pours wherever both reach. A GND pad that tracks still cut
  off gets the nearest via that connects it (rev D: J15 pin 2 and J5 pin 1, under the top row's labels).
  `omni_carrier*.kicad_dru` lets a GND thermal have one spoke per side (KiCad's default asks for two).
- **Power tracks 0.3 mm** (+5V, +3V3): at 0.4 and 0.5 mm, 10-12 power connections stayed unrouted. 0.3 mm on 1 oz
  outer copper carries about 0.8 A at a 10 °C rise; +3V3 draws under 250 mA, and +5V is USB's 0.5-0.9 A at most.
- It is an autorouted board: correct and DRC-clean, but not hand-tidy (some long parallel runs round the Teensy).
  Freerouting is not deterministic: a rerun may give a different layout, which the same checks then cover.
- **Fab files** (after the reroute): `kicad-cli pcb export gerbers --layers F.Cu,B.Cu,F.Mask,B.Mask,F.SilkS,B.SilkS,Edge.Cuts
  --subtract-soldermask -o out/fab/ omni_carrier_routed.kicad_pcb` and `kicad-cli pcb export drill --format excellon
  --excellon-units mm -o out/fab/ omni_carrier_routed.kicad_pcb`, zipped for OSH Park. (The first route's zip was
  deleted with the turn of the connectors.)
- Tools (not in the repo; download and verify the checksums): `freerouting-2.5.0.jar` (github.com/freerouting/freerouting
  releases; the v2.5.0 native `freerouting-cli.exe` crashes on Windows) on a Java 25 runtime (Temurin 25 JRE zip;
  the jar is class version 69). On Fernando's PC: `C:\Users\ferna\tools\freerouting` (Nov 29).
  `FREEROUTING_JAR=<jar> JAVA=<jre>\bin\java.exe "C:\Program Files\KiCad\10.0\bin\python.exe" tools/route.py 80`.
  Do not run it with the project open in KiCad: it clears KiCad's project lock file.

## Firmware to change for this board (`tools/check.py` lists them)

`board_teensy41.h`: the e-stop input (pin 35) goes, as the main switch now removes all power (left as it is, pin 35
would read 1 = stop), and 35 becomes the NeoPixel data; pin 5 (was BNO_WAKE) → LED_B, 29 (was BNO_PS1) → LED_G,
28 LED → LED_R; 27 (BNO_BOOTN), 34, 39 (I_BUS), 40 (V_12) and 41 (V_BUS) become spares. `main.cpp`: an INA3221 +
INA226 reader on Wire, the INA226's bus voltage replacing the A17 divider (`V_BUS_DIVIDER`) as `v_bus`, a missing or
stale reading counting as low; RGB and NeoPixel status; stop driving the BNO085's WAKE/PS1/BOOTN.

## Open

- The main switch: it must carry the whole robot (20 A bursts, 30 A fuse) and the converters' inrush. Few latching
  e-stop buttons are rated for that much DC, so pick a rated battery-disconnect switch or let the button drive a
  high-current anti-spark switch. It also drops the computer without a shutdown.
- The INA226's address: set it to 0x41 (A0 to VS); both modules default to 0x40.
- `cad/v16` adapting to rev D: 92 × 60, holes 85 × 53, the connectors' new places (`tools/electrical.py`
  CARRIER_CONN), the new STEP.
- The height of the CAN modules standing in their sockets (see Board).
- On delivery: VERIFY the buzzer's pin pitch and + mark (BZ1's slot takes 6.5-7.6 mm).
