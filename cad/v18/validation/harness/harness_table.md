| Lead | From | To | Through | mm | Carries | Cable |
| --- | --- | --- | --- | --- | --- | --- |
| BAT | battery | bat_deck (battery) | not routed: battery removal (v18): unplug the XT90 on the deck, open the two straps, slide the pack out sideways under floor 2 |  | 6S pack (18-25.2 V) in: the pack on the deck, its pigtail, the XT90 pair on the deck by its inner side, the board lead on from it (v18) | the pack's own XT90 pigtail, 2 x 10 AWG (HRB 6S 3300: VERIFY connector, gauge and length) |
| BAT_SW | bat_deck (battery) | sw_in (switch_main) | floor 1 | 347 | 6S in: the pack's board lead from its XT90 pair on the deck to the power rocker (+ on its in tab; the - wire goes on with the chain to the block) | 2 x 12 AWG silicone, twisted |
| SW_CS | sw_out (switch_main) | cs_in (current_sensor) | floor 1 | 95 | 6S switched, through the 30 A inline blade fuse (its holder in this lead), to the INA226's IN+ pad (soldered); the - wire alongside | 2 x 12 AWG silicone, twisted |
| CS_BLK | cs_out (current_sensor) | blk_in (xt30_block) | floor 1 | 78 | 6S metered: the INA226's IN- pad (soldered) to the block's bus in (XT60); the - wire alongside | 2 x 12 AWG silicone, twisted |
| BAL | battery |  | not routed: stays with the pack; its XH7 tucked against the pack's front end |  | 6S balance lead (charging only) |  |
| M_FR | motor_FR (pod FR) | blk_m2 (xt30_block) | floor 1 | 235 | drive bus 6S + CAN1 in / out (the chain runs through every drive lead) | 2 x 18 AWG silicone (bus +/-) + 2 twisted pairs 26 AWG (CAN in, CAN out) in braided sleeve |
| M_FL | motor_FL (pod FL) | blk_m1 (xt30_block) | floor 1 | 313 | drive bus 6S + CAN1 in / out (the chain runs through every drive lead) | 2 x 18 AWG silicone (bus +/-) + 2 twisted pairs 26 AWG (CAN in, CAN out) in braided sleeve |
| M_RR | motor_RR (pod RR) | blk_m4 (xt30_block) | floor 1 | 103 | drive bus 6S + CAN1 in / out (the chain runs through every drive lead) | 2 x 18 AWG silicone (bus +/-) + 2 twisted pairs 26 AWG (CAN in, CAN out) in braided sleeve |
| M_RL | motor_RL (pod RL) | blk_m3 (xt30_block) | floor 1 | 247 | drive bus 6S + CAN1 in / out (the chain runs through every drive lead) | 2 x 18 AWG silicone (bus +/-) + 2 twisted pairs 26 AWG (CAN in, CAN out) in braided sleeve |
| BLK_12 | c12v_in (conv_12v) | blk_12 (xt30_block) | floor 1 | 250 | 6S to the 12 V converter: its own input pigtail, trimmed, an XT30 crimped on, plugged into the block (Dec 4) | 2 x 18 AWG silicone, twisted |
| BLK_19 | c19v_in (conv_19v) | blk_19 (xt30_block) | floor 1 | 235 | 6S to the 19 V converter (on the deck, right lens): its input pigtail, trimmed, an XT30 crimped on (Dec 4) | 2 x 18 AWG silicone, twisted |
| SIG_DOWN | blk_can (xt30_block) | carrier_J6 (carrier) | floor 1 -> slot R (in the side fin's shadow) -> floor 2 | 332 | CAN1 H / L: the carrier (U2's 120 ohm is this end of the chain) to the drives' chain at the block (Dec 4: its own lead; the INA226 has its own) | 2 twisted pairs 26 AWG (CAN in / out; the motor bundle's signal branch to the carrier) |
| I2C_226 | cs_sig (current_sensor) | carrier_J21 (carrier) | floor 1 -> slot R (in the side fin's shadow) -> floor 2 | 399 | I2C to the INA226 (robot total current, the pack's voltage): its 6-pin header (Dupont 1 x 6) to J21 | 4 x 26 AWG in a jacket (3V3, GND, SDA, SCL; or 5 V, GND, TX, RX) |
| ESTOP | estop (estop) | carrier_J19 (carrier) | floor 2 | 256 | the e-stop's NC contact (Dec 4: a signal only; the Teensy reads it and stops the drives over CAN; no contactor) | 2 x 24 AWG, jacketed (the e-stop's NC contact to the carrier) |
| C12_OUT | c12v_out (conv_12v) | ina3221_1_in (ina3221) | floor 1 -> slot L (in the side fin's shadow) -> floor 2 | 585 | 12 V out: the converter's output pigtail, an inline XT30 pair on floor 1 (floor 2 lifts off), up the left slot to the INA3221 CH1 pads (soldered, Dec 4) | 2 x 18 AWG silicone, twisted |
| C19_OUT | c19v_out (conv_19v) | ina3221_2_in (ina3221) | floor 1 -> slot R (in the side fin's shadow) -> floor 2 | 473 | 19 V out: the output pigtail, an inline XT30 pair on floor 1, up the right slot to the INA3221 CH2 pads (soldered) | 2 x 18 AWG silicone, twisted |
| R12 | ina3221_1_out (ina3221) | sa_dc (servo_adapter) | floor 2 | 371 | 12 V to the servo bus adapter (the SO-101) | 2 x 18 AWG silicone, twisted |
| R19 | ina3221_2_out (ina3221) | pc_dc (computer) | floor 2 | 100 | 19 V to the computer | 2 x 18 AWG silicone, twisted |
| R5_DISP | ina3221_1_out (ina3221) | disp_pwr (display) | floor 2 | 218 | 12 V, an inline 5 V buck in the lead (Dec 3; the 12 V rail ASSUMED), to the face display and the speaker amp (branch at the crown) | 2 x 20 AWG silicone, twisted |
| R5_HUB | ina3221_1_out (ina3221) | hub_pwr (usb_hub) | floor 2 | 285 | 12 V, an inline 5 V buck in the lead (Dec 3; the 12 V rail ASSUMED), to the powered USB hub | 2 x 20 AWG silicone, twisted |
| SBUS | servo_adapter | SO-101 base servo | not routed: arm kit: inside the SO-101, routed by its own clips |  | Feetech TTL half-duplex bus + 12 V |  |
| I2C_3221 | carrier_J12 (carrier) | ina3221_i2c (ina3221) | floor 2 | 246 | I2C to the INA3221 (12 V, 19 V): XH4 at the carrier, soldered to its I2C row (Dec 4) | 4 x 26 AWG in a jacket (3V3, GND, SDA, SCL; or 5 V, GND, TX, RX) |
| IMU | carrier_J3 (carrier) | imu (imu) | floor 2 | 62 | BNO085: J3 data (SCL/SCK, SDA/MISO, AD0/MOSI, CS, INT, RST) + J4 power, in one jacket | 8 x 26 AWG in a jacket (the BNO085: J4 power + J3 data) |
| TEENSY | teensy_usb (carrier) | pc_usb3_2 (computer) | floor 2 | 93 | USB 2 (Teensy native CDC; also the Teensy's power) | USB 2 lead |
| D435 | d435 (d435) | pc_usb3_1 (computer) | floor 2 | 60 | USB 3 (5 Gb/s) | USB 3 lead (the D435 lead is drawn Ø4.5, VERIFY) |
| SO101 | sa_usb (servo_adapter) | hub_d1 (usb_hub) | floor 2 | 385 | USB (servo bus adapter), through the hub | USB-C lead |
| HUB | hub_up (usb_hub) | pc_usbc (computer) | floor 2 | 160 | USB 2 uplink of the hub | USB-C lead |
| LIDAR | lidar (lidar) | lidar_ad_in (lidar_adapter) | floor 1 -> slot R (in the side fin's shadow) -> floor 2 | 370 | A2M8 UART + 5 V (its own lead, ~300 mm: the route must stay shorter) | the A2M8's own lead to its USB adapter (VERIFY) |
| LIDARUSB | lidar_ad_usb (lidar_adapter) | pc_usb2_2 (computer) | floor 2 | 376 | USB 2 (A2M8 adapter) | USB 2 lead |
| HDMI | pc_hdmi (computer) | disp_hdmi (display) | floor 2 | 112 | HDMI video to the 5 in face | flat FPC HDMI cable (a round HDMI lead is Ø7, R 35: too stiff here), ASSUMED |
| MIC | mic_usb (mic_array) | pc_usb2_1 (computer) | floor 2 | 292 | USB audio: 4-mic array in, playback out to the amp (AEC reference) | USB 2 lead |
| SPK | mic array audio out | speaker | not routed: on the crown (amp beside the speaker, not drawn) |  | 3.5 mm line out -> class-D amp (PAM8302 class, ASSUMED) -> 4 ohm 3 W speaker |  |
| STATUS | carrier_J15 / J20 | RGB LED, NeoPixel strip | not routed: not placed yet: where the face shows them (open) |  | RGB status LED, NeoPixel strip (Nov 18: the buzzer and the ELRS receiver are on the carrier itself, no leads) |  |

Lidar-plane crossings: 5, all in the side fins' shadows: slot R SIG_DOWN, I2C_226, C19_OUT, LIDAR; slot L C12_OUT.
