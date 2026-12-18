# Hardware, fasteners, and wiring

[Contents](README.md) · [Software support](support.md) · [Coordinates](geometry.md)

**USB port assignments, pins, channels, polarity, and wire colors are approximate.** Verify both ends of each harness against the physical boards. Trace the five steering wires individually. Cable lengths in the tables are measured along the route in millimeters.

## Module placement

| Position | Module | Installation and purpose |
|---|---|---|
| Upper deck, front | YDLIDAR T-Mini | Rotating scanner, footprint 38.6 × 38.6 mm. The head partly obstructs the rear sector |
| Upper deck, center | Pan–tilt head | Lower bracket 05 holds the DS3225MG with its rear output pointing up. A round DS-R003B horn carries a second bracket 05. The MG995 variant B output points right and carries camera U-bracket 04 through a second horn |
| Camera bracket | Waveshare OV5640 | Faces forward. Route the flex cable behind the head with slack for both axes. Verify the sensor marking |
| Upper deck, left | PCA9685 | 16 PWM outputs, servo headers, and an external power terminal |
| Upper deck, right | Steering servo adapter | 80.2 × 20.4 × 1.6 perfboard, 6 mm for wiring underneath, 14 mm for modules above. The blue ADS1115 reads position and the red TB6612 is intended to drive the steering motor |
| Upper deck, rear | Raspberry Pi 5 | USB ports face right. Controller wires run underneath. Leave access to CSI, power, and cooling |
| Under the cover | YDLIDAR USB adapter | Shelf above the battery. Housing 38 × 31 × 10.75 on a 55 × 38 × 2 base. The harness enters at the middle of the long side |
| Right side | EDUP 802.11ac | USB extension held in cradles. Adapter body 35.2 × 21.05 × 12.2 excluding plug. Base length to pivot 31.7, radiator length from pivot 164 |
| Lower deck, front left | Yahboom YB-MRA02 V1.0 | 31.1 × 24.6 × 1.6 PCB in the front battery stop housing. USB-C faces outward. Ø1.9 mounting holes on a 24.9 × 17 pattern |
| Lower deck, center shaft | Optical encoder | Ø22 × 0.3 disk with Ø5 bore and 100 lines passes through the sensor fork. Ø3.5 mounting holes, 12.95 spacing. Check rotation through the brace slot |
| Lower deck, front right | Five-wire steering servo | Under retainer 1265. Length along output axis 26.95 + 2.85 + 3.8 ≈ 33.6. Output spline Ø5.87. Horn connects to the right servo saver |
| Lower deck, right | 550 brushed motor | Ø35.75 × 57 can, 2.3 terminal PCB, 5.9 brass mount. The pinion drives the spur gear, center shaft, front and rear differentials, and half-shafts |
| Lower deck, left | HJ 903462 and Hobbywing QuicRun 1060 | 2S, 7.4 V, 2000 mAh, 70.5 × 34.7 × 15.9 battery. Rear stop 1261 holds the ESC. Switch mounted in the sidewall |
| Below the aluminum plate | Xiaomi 10000 mAh 45 W power bank | 102 × 70.5 × 13.9 per the revised thickness measurement. Center clamp with M2.5 hardware. Check ground clearance |
| Rear wing | Geekworm Dual PD for Pi 5 | 55 × 44 PCB flush with the 5.4 frame. Four Ø3 holes on a 48 × 32.2 pattern. Fan about Ø28, 7.5 high on 4.9 standoffs |

## Raspberry Pi connections

| From → to | Cable and route |
|---|---|
| Lidar → lidar USB adapter | Four 140 mm wires, black / yellow / green / red. The white plug protrudes about 1 mm at the lidar |
| Lidar adapter → Pi | 140, two right-angle USB-C ends, C-to-A adapter, nominally the upper rear USB port. Use a data cable |
| IMU → Pi | 300, right-angle USB-C and USB-A, routed inside to the lower front USB port |
| Pi → EDUP | Lower rear USB port, right-angle plug, 180 flexible cable Ø4.6 plus a 30 straight receptacle. Keep strain off the hinge |
| Camera → Pi | HBV-Raspberry-300FPC, 300 including the wide end. 15 contacts at the camera and 22 at the Pi, widths 16.1 and 11.5. Check contact orientation at both latches |
| Pi → PCA9685 | Approximate physical pins 1 → logic VCC, 6 → GND, 3 → SDA, 5 → SCL. Runs beneath the board and up the side. CAD lengths 137 / 143 / 161 / 175 respectively |
| Pi → steering adapter | Six 100 mm leads to physical pins 17, 25, 15, 16, 29, and 31. The builder repurposed 15/16 for SDA/SCL. Confirm the order and bus configuration. Pins 17/25 are presumed logic power and ground. Verify 29/31 and the TB6612 control wiring |
| PCA9685 → steering adapter | V+ lead, 200 behind the neck from the servo supply rail. Verify supply voltage and common return |

## Power and control wiring

```mermaid
flowchart LR
  BAT["HJ 2S"] --> ESC["QuicRun 1060"]
  SW["Switch"] --- ESC
  ESC --> M["550 → shaft → differentials"]
  PI["Raspberry Pi 5"] -->|I2C| PWM["PCA9685"]
  PWM -->|PWM| ESC
  PWM --> PAN["DS3225MG"]
  PWM --> TILT["MG995 B"]
  EXT["Panel USB-C"] -->|V+ and GND| PWM
  PWM -->|V+| A["Steering adapter"]
  PI <-->|I2C and GPIO| A
  A <-->|5 wires| R["Steering motor and position sensor"]
  PB["Xiaomi"] -.-> PD["Geekworm PD"]
  PD -.-> PI
```

Dotted lines show the proposed computer power path. The power sources, conversion, and USB PD negotiation still need verification on the physical build. Verify the supported voltage and current profiles at each connection. Check isolation before combining the ESC BEC output with the external V+ supply. Logic VCC, servo V+, and the battery input are separate. Verify the common signal ground before applying power.

| Connection | Length and details |
|---|---|
| ESC → motor | 170 per branch. 50 from the motor solder joint, then a 40 × Ø6.5 connector sleeve and 80 to the ESC. Lower red → yellow, upper black → blue. Ø3 wires routed inside above the motor |
| Battery → ESC | T-connector power pair, about 90 from the ESC plus the connector. Ends are unplugged in CAD. The white battery balance connector routes outside |
| ESC → PCA9685 | 200 including connector, with 188 flexible cable and 12 for the end in CAD. Verify signal, ground, and voltage on the center wire |
| ESC → switch | Two 60 mm wires. Switch mounting pitch 14.5 measured, 14.4 in CAD |
| Panel USB-C → PCA9685 terminal block | 55, red and black. Tabs 1.9 thick with Ø2 holes on 14.5 centers |
| Steering adapter → steering servo | Five 270 mm leads, black, red, white, yellow, and brown. Identify the motor pair and the three potentiometer leads |
| PCA9685 → head | Neutral routes 62–64 for pan and 95–97 for tilt. Provide slack for the physical range |
| Optical fork → processing | Wires exit through the IMU housing. Receiver, pinout, voltage, and edge counting remain unverified |

The [40-route CAD harness schedule](assets/harness.csv) lists lengths, diameters, centerline bend radii, and Blender endpoints. A blank nominal length indicates a CAD-derived route length. The modeled lidar / IMU / EDUP USB bend radii are approximately 7.9 / 9.5 / 12.6 mm. Check the actual cables for allowable bend radius. The smallest modeled gap between wires is 0.03 mm. Inspect for rubbing at edges, the rotor, the tie rods, and bolt heads.

## v121B assembly

The lower shell incorporates brace 1259 and fits over the sidewalls with U-shaped guides. The 182 × 118 upper deck has five 3 mm recesses. Fit the battery first, then the lower shell with its adapter, switch, and panel connector installed. Battery removal requires taking off the lower shell. Assemble the upper deck separately, thread the harnesses through, then join the shells.

| Fastener | Count | Mounting dimensions, mm |
|---|---:|---|
| M2×8 with nut | 24 | Four each for the head bracket (20 × 14), Pi (49 × 58.09), PCA (56.1 × 19), steering adapter (76 × 15.5), and lidar adapter (23.75 × 45.8). Two each for panel USB-C and switch |
| M2×20 with nut underneath | 2 | Lidar pitch 39.88 diagonally in CAD, around 40.2 measured. Head passage about Ø3.58 |
| M3×10 with nut | 7 | Joins the shells through straight holes. The narrowest full head seat is Ø6.2. Move the I²C wiring aside at X=119, Y=−54 |

Insert the nuts before fitting the electronics. All 33 paths were checked on the bare CAD shell. Print shrinkage and tool access still require a physical check. The panel USB-C leaves 10.5 mm between the flats of the 4 mm nuts. The 11.6 mm connector placeholder in CAD interferes with them. Measure the physical housing at the mounting tabs. Verify M2 fit in the nominal Ø2.0 holes on the adapter board and tabs.
