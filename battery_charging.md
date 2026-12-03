# Automatic charging: proposal (Dec 2, 2026)

**Status: proposed, nothing built or simulated.** The goal: the robot drives to its charging dock, docks on contacts under the deck, and its 6S pack charges safely without anyone watching. Numbers marked **(est)** are estimates; **VERIFY** items need a part, a CAD check or a bench measurement. The baseline this builds on is in [design.md](design.md) (section 2: battery, power, cameras; section 4.11: the riser D435) and [components/battery](components/battery/README.md).

## 1. Starting point

- **Pack:** HRB 6S 3300 mAh LiPo, 73.3 Wh, 558 g, no BMS: an RC pack with a balance lead, charged by hand.
- **Power:** a latching main switch (also the e-stop) before a 30 A fuse; INA226 on the pack (current and voltage; the 21 V stop); converters 19 V (computer), 12 V (arm), 5 V; the AK40-10s straight off the pack.
- **Loads (est):** ~123 W typical (5.5 A), ~420 W bursts (20 A), 884 W ceiling (42 A). Docked and idle the computer still runs: assume 30–60 W.
- **Sensors for docking:** RPLIDAR A2M8 (scan plane z 163 mm), the D435 on the arm riser (z 193 mm, 30° down, the arm robot's only camera), the BNO085, wheel odometry. SLAM puts the robot within ~5 cm (est, sim).

## 2. Is a power supply with a limiting resistor enough?

**No.** A supply set to exactly 25.2 V behind a resistor gives the right final voltage for the pack as a whole (a crude constant-voltage charge with a soft current limit), but leaves out what makes unattended charging safe:

1. **The pack voltage isn't the cells' voltage.** 25.2 V across six cells in series doesn't keep each at or below 4.20 V. Cells drift apart; one gets overcharged, and an overcharged LiPo can catch fire. Nothing balances them.
2. **The resistor doesn't set where charging ends.** The supply's voltage does; the resistor only shapes the current, which then depends on the pack's voltage and the contacts' resistance, and wastes heat. A supply set a little high overcharges anyway.
3. **Nothing ends the charge.** The pack floats at full voltage indefinitely, which ages a LiPo. While docked the robot's own load (computer, converters) also hides the drop in charge current that signals "full", so a charger watching its own output can't tell when the pack is done.
4. **No temperature or fault cutoff.**
5. **Live contacts.** Without a one-way block, the pack powers the robot's own pads while it drives: 25 V on the underside, enough to short across a floor vent or a dropped coin at up to the 30 A fuse.

## 3. Do we need a BMS?

**For automatic, unattended charging in a house: yes.** The cells need independent hardware protection (per-cell over- and under-voltage, overcurrent, short circuit, temperature, balancing) that doesn't depend on our firmware.

**Recommended: replace the HRB with a 6S Li-ion pack with a smart BMS built in**, and keep the HRB for attended bench work charged by hand.

| | HRB 6S LiPo (today) | 6S1P Molicel P45B 21700 + BMS (proposed, est) |
| --- | --- | --- |
| Energy | 73.3 Wh | ~97 Wh (6 × 3.6 V × 4.5 Ah) |
| Mass | 558 g | ~480 g (6 × ~70 g cells + BMS, nickel, wrap) |
| Current | C rating unknown | 45 A per cell continuous (datasheet value, VERIFY) |
| Protection | none on the pack | per-cell limits, balancing, temperature, UART telemetry |
| Shape | 43 × 46 × 136 mm | ~42 × 63 × 70 mm, cells lying in 2 × 3 (VERIFY in CAD) |
| Unattended charging | not advisable | what robot vacuums and power tools do |

- Robot vacuums and power tools charge unattended on this kind of pack; nobody does it with a bare RC LiPo. A ready-made pack also matches the preference for integrated parts.
- **Buy it ready-made** (spot-welded, wrapped, with a ~40 A common-port BMS reporting cell voltages over UART, e.g. a JBD-type smart BMS). Its discharge overcurrent trip must sit above the motors' bursts; the 30 A main fuse stays. Availability, BMS ratings and protocol VERIFY.
- The bus voltage range stays 6S (25.2 V full, the 21 V stop), so the converters, the motors and the firmware's limits are unchanged. The sim's pack (still the OVONIC 5200) and the CAD's battery envelope would change.
- **Fallback:** keep the HRB with an add-on 6S BMS board on its main and balance leads. Workable, but a pouch LiPo is still not something to leave charging unattended.
- **Not recommended now:** 8S LiFePO4 (29.2 V full, safest chemistry, heavier, changes the bus voltage and the AK40-10 operating point).

## 4. Architecture

```
DOCK (wall outlet)                          ROBOT
──────────────────────                      ──────────────────────────────────────────
Charger brick that holds current,           pads ─ fuse 7.5 A ─ TVS ─ one-way switch ─┐
then voltage (current/voltage                (under deck)  (blocks the pack from       │
charging): ~24.9 V, ~5 A limit               reaching the pads)                        │
   │                                                                                   │
Dock controller:                            pad-voltage divider → Teensy ADC           │
 contacts dead until a robot's                                                         │
 signature is sensed; off within            charge switch (MOSFET, off by default,     │
 ms of losing it; fused output               opened/closed by the Teensy) ◄────────────┘
   │                                                 │
Leaf-spring contacts on a thin tongue;      main bus, after the main switch
AprilTag on a low tilted face               (the e-stop still cuts charging)
                                                     │
                                            INA226 shunt ─ BMS pack (per-cell limits,
                                            balancing, temperature, UART to the Teensy)
```

### 4.1 Design choices

- **The dock regulates the charge, the robot switches it on and off.** Heat stays in the dock, and the robot carries only a switch, not a charger. Drops across the contacts and the one-way switch can only put the pack *below* the dock's set voltage: every error undercharges, the safe side.
- **Charge voltage ~24.9 V (4.15 V/cell)** rather than 25.2: less than ~5% capacity lost, much longer cycle life, and room for regen when full (4.3). The choice is open (section 9).
- **Ending the charge uses the existing INA226.** It measures the pack itself, not the bus, so the robot's load doesn't hide the falling charge current. The Teensy opens the charge switch when charge current falls below ~C/20, after a time limit (e.g. 3 h), or on any fault.
- **The charge input joins after the main switch.** The robot charges only when it's on (its normal docked state), and the e-stop cuts charging along with everything else.
- **Charge current:** the dock's current limit covers load plus charge. ~5 A total gives ~3–4 A into the pack, under 1C for either pack (est). Dock supply ~125–150 W.

### 4.2 Electronics needed

**Robot side** (a small through-hole board on the first floor beside the battery, or added to the Teensy carrier's next revision):

- two contact pads and their printed holder;
- input fuse (~7.5 A) and a TVS diode across the input;
- one-way block so the pack never reaches the pads: a Schottky (e.g. a TO-220 part, ~0.5 V × 4 A ≈ 2 W, needs a small heatsink) or a ready-made ideal-diode module;
- charge switch: a P-MOSFET or high-side switch with a gate driver, off by default (pulled off without the Teensy);
- pad-voltage divider to a Teensy ADC pin ("docked" and supply-voltage window);
- a UART from the BMS to the Teensy (cell voltages, temperature, BMS state); a pack NTC if the BMS doesn't report one;
- Teensy pins: 1 output, 1 ADC, 1 UART (check `firmware/PINS.md`).

**Dock side:**

- a mains charger brick that holds current, then voltage: a 6S Li-ion charger or an adjustable current/voltage supply (part VERIFY);
- a small controller (e.g. an ESP32): the contacts stay dead until it senses a robot's signature across them (a low-current probe and a known resistor/diode on the robot), switch on through a MOSFET, switch off within milliseconds of losing it; optionally report dock state to the console over Wi-Fi;
- an output fuse;
- leaf-spring contacts, the printed tongue and base, the AprilTag.

### 4.3 Regen when the pack is full

When a BMS is full or has tripped on over-voltage, it blocks current going back into the pack. Braking the AK40-10s then has nowhere to send its energy and pushes the bus voltage up toward the converters' and motors' limits. Mitigations:

- charge to 4.15 V/cell (4.1);
- open the charge switch and drive gently off the dock;
- measure once on the bench: brake hard from speed with a full pack and watch the bus.

## 5. Contacts under the deck

**Yes: under the deck, between the front wheels, ahead of the battery.**

- **Robot:** a printed holder under the deck carries two brass or copper strips running front to back. Where the robot stops front to back then doesn't matter, and the strips' width allows ~±15 mm of sideways error. Polarity is fixed by geometry; the one-way block also stops a reversed supply.
- **Dock:** a thin tongue, ~15 mm high and ≤120 mm wide, that passes between the front wheels so no wheel climbs it, with leaf-spring contacts like a robot vacuum's.
  - **Travel ~10 mm**, to absorb the deck's height changes from the suspension (−3/+15 mm), the arm's pose and the load.
  - The leaves wipe the pads clean as the robot rolls on.
- **When to stop:** on pad voltage, then creep ~1 cm further. No hard stop is needed.
- **Why it works:**
  - nobody, child or pet can touch the contacts;
  - the omni base can strafe and rotate for the final alignment, which a car-like robot can't.
- **CAD checks needed:**
  - clearance under the front of the deck (the pods, the battery at z ~37–80 in the v15 model, the deck at z 80);
  - the space between the front wheels (r 146 mm at 45°);
  - the new pack's envelope.

## 6. Finding the dock

1. **Navigation to staging.** The dock is a place in the map's places file. Go To (the racing line) drives to a staging pose ~0.8 m in front of it, facing it.
2. **Tag lock-on.** The riser D435 sees roughly 9° to 51° below horizontal (its 30° tilt ± ~21° of vertical view; est, VERIFY with the real camera):

   | Tag placement | In view (est) |
   | --- | --- |
   | Upright, centre z 120 mm | ~0.06–0.46 m only: above the view from farther away |
   | Flat on the floor | ~0.16–1.2 m; the baseline notes the floor is seen only from 0.31 m |
   | **Low (≤ 50 mm), on a face tilted back toward the camera** | **~0.3–1.5 m: recommended** |

   The tag sits at the dock's wall end. Seen from staging, the robot lines up on it in x, y and yaw.
3. **Blind final ~0.3 m.** The tag leaves the view; the robot dead-reckons straight in. Odometry error over 30 cm is a few mm (est), which the pads absorb. It stops on pad voltage.
4. **Keep the dock below the lidar plane** (under ~140 mm, the plane at z 163):
   - SLAM's map, `loc_monitor` and the lidar drive guard never see it, so it neither changes localization nor stops the guard.
   - The height layer still sees it; a no-go zone around it, exempt during docking, keeps other navigation off it.
5. **Alternative:** the proposed forward IMX662 (design.md 4.12) would see a tag on the wall and could replace the tilted tag.

## 7. Software

**Firmware (`omni_fw`, board-free so the SIL can run it): a charge state machine.**

- Closes the charge switch only when all of these hold:
  - the pad voltage is in its window;
  - the BMS reports OK;
  - the cells are within a set spread;
  - the temperature is in range;
  - the motors are disarmed.
- Opens it:
  - on charge done (INA226 current below the threshold);
  - on the time limit or any fault;
  - **always before motion**, so contacts never break while current flows.

**Protocol 12:** dock contact, charging state, pad voltage, the BMS's cell voltages and temperature, state of charge. Bump both `PROTOCOL_VERSION`s (`protocol.h`, `protocol.py`).

**ROS:**

- `mcu_link` publishes `sensor_msgs/BatteryState` with state of charge from coulomb counting (INA226) corrected by voltage at rest.
- Docking framework, open (section 9):
  - **Nav2 Jazzy's `opennav_docking`**: staging pose, refined pose from tag detections, contact and charging checks, undocking;
  - **or** a small omni-specific skill: Go To staging, then a holonomic controller on the tag's pose, then dead-reckoning to contact.

  Either drives through the mode manager's priorities and the lidar guard.

**Console and behaviour:**

- a Dock button on Home;
- a "charging" health state that greys out driving with its reason;
- automatic return at ~30% or when a task ends (threshold est; must leave reserve above the 21 V stop);
- Explore's "drive home" goes to the dock;
- the face's existing battery feelings react to docking and charging;
- an `omni_mcp` dock primitive in `toolkit.py`.

**Sim (`simulation/v11 sil`):**

- the dock, tilted tag and tongue in `world:=home`;
- contact detection as a distance check between the pad and contact sites;
- a simple pack and charge model in the SIL;
- docking success and pad error scored over seeds before the real dock is built.

## 8. Safety layers

Any one of these stops an overcharge or a live-contact fault:

1. **BMS hardware:** per-cell over- and under-voltage, overcurrent, short circuit, temperature, balancing.
2. **Dock charger:** fixed voltage cap and current limit, low voltage, fused output.
3. **Teensy firmware rules (section 7):** the conditions to close the switch; opening on done, timeout, fault and before motion.
4. **Dead contacts on both sides when undocked:** the robot's one-way block and the dock's presence check.
5. **Physical placement:**
   - the dock on hard floor, away from soft furnishings;
   - a smoke alarm nearby;
   - not in the den (off limits).

## 9. Open decisions (Fernando)

1. **Pack:** a Li-ion pack with a built-in BMS (recommended), or the HRB with an add-on 6S BMS.
2. **Charge voltage:** 24.9 V (life, room for regen; recommended) or 25.2 V (full capacity).
3. **Docking software:** Nav2 `opennav_docking` (leaning) or a custom omni docking skill.
4. **Where the dock goes in the house**, and whether "home" for Explore becomes the dock.
5. **The robot-side board:** a separate small board on the first floor, or the Teensy carrier's next revision.

## 10. Phases

1. **Bench (attended):**
   - pack and BMS, the dock charger, the robot-side switch board, the INA226;
   - check each cutoff, the end-of-charge current, and regen with a full pack (4.3).
2. **Sim:** dock and tag in the home world, the docking skill, the success rate and pad error.
3. **Robot-side board and CAD:** the board, the pad holder in `cad/v17`, the new pack's envelope; clearance checks (5).
4. **Dock:** printed in pieces within 252 mm, plus contacts, tag, charger and controller.
5. **On the robot (attended):** manual docking first, then automatic; unattended charging only after many clean cycles.
