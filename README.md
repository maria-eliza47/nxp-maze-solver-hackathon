# NXP Cup Maze Solver & Line Follower

Autonomous **Maze Solver & Line Follower** robot built for the **UR Challenges · NXP Maze Solver Hackathon (Unibuc Robotics)** using the **NXP `FRDM-MCXN947`** development board, **`NXPCUP-Shield-FRDM-MCXN947`**, and an upgraded **`Pololu QTR-8A` (`IRS02A` / `0J3761`)** 8-channel IR reflectance array.

This repository contains the complete **MCUXpresso IDE firmware project**, **hardware assembly documentation**, **build photos**, **step-by-step testing & calibration guide**, and **curated hackathon resources**.

---

## Table of Contents

1. [Overview](#1-overview)
2. [Repository Structure](#2-repository-structure)
3. [Software Architecture & Maze-Solving Algorithm](#3-software-architecture--maze-solving-algorithm)
4. [Firmware Checkpoints & Quick Start](#4-firmware-checkpoints--quick-start)
5. [Hardware Specifications & Bill of Materials (BOM)](#5-hardware-specifications--bill-of-materials-bom)
6. [Power & Signal Architecture](#6-power--signal-architecture)
7. [PCB Shield Assembly](#7-pcb-shield-assembly)
8. [Mechanical Assembly](#8-mechanical-assembly)
9. [Pololu QTR-8A Sensor Integration (`J8`)](#9-pololu-qtr-8a-sensor-integration-j8)
10. [Hardware Verification & Calibration](#10-hardware-verification--calibration)
11. [Documentation & Resources](#11-documentation--resources)

---

## 1. Overview

- **Platform:** NXP `FRDM-MCXN947` (ARM Cortex-M33 @ 150 MHz, 2 MB Flash, 512 KB RAM)
- **Expansion Board:** `NXPCUP-Shield-FRDM-MCXN947` (through-hole PCB shield)
- **Sensing:** 8-channel analog IR reflectance array (`Pololu QTR-8A`), converted to digital `3.3V` GPIO signals (`S10..S17`) via onboard `LM339` comparators with shared threshold trimmer `RV1`
- **Actuation:** Differential-drive rear wheels powered by two `25GA-370` DC geared motors (no encoders) controlled through dual `DRV8833` H-bridge drivers
- **Power:** 2S `7.4V` `2200mAh` LiPo battery with regulated `5.0V` logic rail (`MP1584EN`)
- **Algorithm:** Deterministic `follow_segment → cross_junction → choose → turn` state pipeline with Left-Hand / Right-Hand exploration, online angle-based shortest-path minimization (`x B y`), and faster Run 2 replay
- **Telemetry:** Built-in `.noinit` SRAM Black-Box flight recorder (`128` events, zero-latency) dumped via `CHECKPOINT 6`
- **Demo Video:** [▶ Watch the Final Hackathon Run (video-hackaton-finala.mp4)](videos/video-hackaton-finala.mp4)

---

## 2. Repository Structure

```text
nxp-maze-solver-hackathon/
├── README.md                          # Project overview, algorithm & hardware docs
├── .gitignore                         # Excludes MCUXpresso Debug/ & workspace metadata
├── docs/
│   ├── TESTING_GUIDE.md               # Step-by-step setup, calibration & checkpoint testing
│   └── RESOURCES.md                   # Datasheets, algorithm refs & hackathon lessons learned
├── photos/
│   ├── pcb-closseup.jpeg              # Assembled NXPCUP shield close-up
│   ├── montaj1.jpeg                   # Fully assembled robot view
│   └── montajdesus.jpeg               # Top-down view of the assembled robot
├── videos/
│   └── video-hackaton-finala.mp4      # Final hackathon run demo video
└── nxpcup-linefollower/               # Importable MCUXpresso IDE project (FRDM-MCXN947)
    ├── source/
    │   ├── maze_solver.c              # Complete maze solver, PD controller, replay & black-box
    │   ├── maze_solver.h              # Public header (maze_main() entry point)
    │   ├── main.c                     # Hardware init & HAL glue (sensors, motors, brake)
    │   ├── hbridge.c                  # Dual DRV8833 PWM/direction driver
    │   ├── mcux_config.h
    │   └── semihost_hardfault.c
    ├── include/
    │   ├── Config.h
    │   └── hbridge.h
    ├── board/                         # Pin mux, clocks, peripherals & board init
    ├── drivers/                       # NXP MCUXpresso SDK drivers
    ├── CMSIS/ & CMSIS_driver/
    ├── component/, device/, startup/, utilities/, doc/
    ├── .project, .cproject, .settings/
    ├── nxpcup-linefollower.mex        # MCUXpresso Config Tools file
    └── nxpcup-linefollower LinkServer Debug.launch
```

---

## 3. Software Architecture & Maze-Solving Algorithm

All maze-solving and line-following logic lives inside [`nxpcup-linefollower/source/maze_solver.c`](nxpcup-linefollower/source/maze_solver.c), while [`nxpcup-linefollower/source/main.c`](nxpcup-linefollower/source/main.c) initializes clocks, pins, peripherals, and exposes three hardware abstraction hooks: `maze_hw_sensors()`, `maze_hw_motors()`, and `maze_hw_brake()`.

### State Pipeline

Inspired by the classic Pololu 3pi maze-solver architecture and Unibuc Robotics Lab 9 / Lab 10:

```text
follow_segment() ──► cross_junction() ──► choose() ──► turn()
       │                                                  │
       └────────────── loop until JX_FINISH ◄─────────────┘
```

### Key Features

1. **Noise-Resistant Digital Sensing (`read_mask()`):**
   - Reads the 8 comparator channels `S10..S17` three times spaced by `40 µs` and computes a **2-of-3 majority vote** per bit, rejecting `LM339` switching glitches on tape edges.
2. **PD Line Follower (`follow_segment()`):**
   - Computes weighted line error from `-3.5` (far left) to `+3.5` (far right).
   - Runs at a fixed `LOOP_MS = 5 ms` tick with `KP = 8.5`, `KD = 18.0`, `BASE_SPEED = 40`, and proportional speed reduction down to `CORNER_MIN_SPEED = 33` on sharp curves.
   - Re-arms junction detection after `REARM_SAMPLES = 4` clean single-line readings so one crossing is never counted twice.
3. **Robust Junction & Finish Detection (`cross_junction()`):**
   - Confirms wide bars with `JUNCTION_SAMPLES = 3` consecutive readings and `JUNCTION_MIN_BITS = 5` (preventing tilted straight lines from triggering false junctions).
   - Counts left/right edge hits (`EDGE_CONFIRM_HITS = 6`) while crossing, advances `INCH_MS = 145 ms` to align the rear axle with the intersection, and votes over 5 samples to confirm a straight exit or the wide finish band (`FINISH_MIN_BITS = 6` for `FINISH_MS = 190 ms`).
4. **Wall-Following Exploration & Online Path Minimization:**
   - Supports both **Left-Hand Rule** (`L > S > R > B`, `USE_LEFT_HAND = 1`) and **Right-Hand Rule** (`R > S > L > B`, `USE_LEFT_HAND = 0`).
   - Reduces dead-end detours on the fly using modular angle arithmetic (`L = 270°`, `S = 0°`, `R = 90°`, `B = 180°`): any sequence `x B y` is replaced with the equivalent single turn `(angle(x) + 180° + angle(y)) mod 360°`.
     - `L B L → S`, `L B S → R`, `S B L → R`, `R B R → S`, `S B S → B`, `L B R → B`, `R B L → B`, `R B S → L`, `S B R → L`
5. **Faster Run 2 Replay (`CHECKPOINT 3`):**
   - Keeps `s_path[]` in RAM after Run 1 reaches the finish (keep power **ON** while lifting the robot back to the start line).
   - Replays the minimized route at `REPLAY_SPEED = 47` and glides straight through known `'S'` intersections via `cross_straight_fast()` (no blind `INCH_MS` or full `brake_stop()`).
   - Falls back to the hand rule if an unexpected dead end is encountered so the robot still finishes reliably.
6. **Hardware-Level Engineering Fixes:**
   - **`DRV8833` Slow-Decay vs. Fast-Decay Compensation:** `HbridgeSpeed()` in `hbridge.c` produces Slow Decay (`DIR = 1`, stronger torque) for negative commands and Fast Decay (`DIR = 0`) for positive commands. `drive()` applies `TRIM_LEFT = 52%` to Slow Decay and `TRIM_RIGHT = 100%` to Fast Decay on **both** motors, keeping straight segments and symmetric turns balanced without rewriting `hbridge.c`.
   - **14 cm Front Sensor Overhang Recovery:** After a dead end (`DEAD_END_ADVANCE_MS = 70 ms`) and 180° `'B'` turn (`TURN_B_MIN_MS = 380 ms`), the robot executes a sensor-guided reverse (`DEAD_END_BACKUP_MS = 320 ms`, max `410 ms` at `DEAD_END_BACKUP_SPEED = 45`) that stops cleanly before any nearby junction so Run 1 never skips a branch on the way back out.
   - **Semihosting Stall Guard (`BKPT 0xAB`):** Because `.cproject` builds with `SDK_DEBUGCONSOLE=0` (semihosting), `MAZE_USE_PRINTF` automatically evaluates to `0` in floor-run checkpoints (`1, 2, 3, 5`) and `1` only in USB desk checkpoints (`0, 4, 6`).
   - **`.noinit` SRAM Black-Box (`g_blackbox`):** Records up to `128` events (`t`, `wideMask`, `postMask`, `L/S/R/D`, edge hits, straight votes, `s_lastErr`, action, turn duration in ms, and status code) for post-run inspection via `CHECKPOINT 6`.

---

## 4. Firmware Checkpoints & Quick Start

Select the active mode via `#define CHECKPOINT` in [`nxpcup-linefollower/source/maze_solver.c`](nxpcup-linefollower/source/maze_solver.c) (currently set to `3`):

| `CHECKPOINT` | Mode | Console (`PRINTF`) | Purpose |
| :---: | :--- | :---: | :--- |
| **`0`** | Desk sensor test | ON (USB) | Print 8-bit mask, line position, junction flag, and decision preview (motors off) |
| **`1`** | Line follower | OFF | Follow lines, take forced corners, cross straight over intersections, stop at finish |
| **`2`** | Maze solver (explore) | OFF | Hand-rule exploration with dead-end U-turns; no replay |
| **`3`** | Maze solver + replay | OFF | Run 1 explores & minimizes path; keep power ON, return to start → Run 2 faster replay |
| **`4`** | Motor test | ON (USB) | Wheels in the air: left, right, both forward, backward, spin left, spin right |
| **`5`** | Straight-line test | OFF | Drives straight open-loop for `4 s` to verify `TRIM_LEFT` / `TRIM_RIGHT` |
| **`6`** | Black-Box dump | ON (USB) | Prints recorded `.noinit` SRAM events from the last run over USB |

### Quick Start

1. Install **MCUXpresso IDE** and the **`FRDM-MCXN947` SDK** (see [`docs/TESTING_GUIDE.md`](docs/TESTING_GUIDE.md)).
2. Import **`nxpcup-linefollower/`** via *File → Import → General → Existing Projects into Workspace*.
3. Edit `#define CHECKPOINT` in `source/maze_solver.c` (`0 → 4 → 5 → 1 → 2 → 3`).
4. Build (`Ctrl+B`) and flash via USB-C connected to **`J17 MCU-LINK`**.
5. For floor runs (`CHECKPOINT 1, 2, 3, 5`): click **Stop/Terminate** in the IDE, **unplug USB-C**, turn power switch **OFF for 2 s**, place the robot on the track, and switch **ON**.

Full setup, calibration, and CLI build/flash instructions are in [`docs/TESTING_GUIDE.md`](docs/TESTING_GUIDE.md).

---

## 5. Hardware Specifications & Bill of Materials (BOM)

| Component | Qty | Role / Technical Details |
| :--- | :---: | :--- |
| **NXP FRDM-MCXN947** | 1 | Main microcontroller board (ARM Cortex-M33 @ 150 MHz, onboard `MCU-LINK` USB-C debug probe on `J17`) |
| **NXPCUP-Shield-FRDM-MCXN947** | 1 | Custom THT shield hosting motor drivers, comparators, power regulation, and sensor headers |
| **Pololu QTR-8A (`IRS02A` / `0J3761`)** | 1 | 8-channel analog IR reflectance sensor array (9.525 mm pitch; replaces the default `HY-S301` module) |
| **`LM339` Quad Comparators** (+ 14-pin sockets) | 4 | Convert analog sensor outputs into digital `0`/`1` signals for the MCU (`U4–U7`) |
| **`10 kΩ` Trimmer Potentiometers (`RV1`, `RV2`)** | 1–2 | Set the comparator reference voltage for black/white thresholding (`RV1` serves connector `J8`) |
| **`DRV8833` Motor Driver Modules (`U2`, `U3`)** | 2 | Dual H-bridge drivers providing PWM speed and direction control for the DC motors |
| **`25GA-370` DC Geared Motors** (6–12V) | 2 | Rear-wheel differential-drive actuators (no encoders) |
| **HEX Adapters + 65 mm Wheels** | 2 | Mechanical coupling onto D-shaft motor axles |
| **Ball Caster** (1/2" metal ball) | 1 | Front omnidirectional third support point |
| **`MP1584EN` DC-DC Converter (`U1`)** | 1 | Buck regulator stepping battery voltage down from `7.4V` to `5.0V` |
| **`1N5822` Schottky Diode (`D1`)** | 1 | Protection diode on the `+5V` rail feeding the FRDM board |
| **2S LiPo Battery `7.4V` `2200mAh`** | 1 | Main power source connected via `XT60` (`J10`) |
| **`10 kΩ` Resistors (`R1–R20`)** | 20 | Pull-up resistors for comparator outputs and DIP switch configuration |
| **`100 nF` Ceramic Capacitors (`C1–C6`)** | 6 | Power-rail decoupling and filtering |
| **Power Switch (`S1`) & 4-Pos. DIP Switch (`SW1`)** | 1 + 1 | Main power toggle and hardware configuration |
| **3D-Printed Chassis & M3 Hardware** | 1 set | `M3 × 20 mm` standoffs (FRDM board) and `M3 × 10 mm` standoffs (sensor bar) |
| **Female-to-Female Dupont Jumper Wires** | 10 | Custom wire harness connecting the `Pololu QTR-8A` array to shield connector `J8` |

---

## 6. Power & Signal Architecture

```text
  2S LiPo Battery (7.4V, XT60 / J10)
                │
           [ Switch S1 ]
                │
                ├──► +BATT (7.4V) ──► DRV8833 (U2, U3) ──► DC Motors (J11, J12)
                │
                └──► MP1584EN (U1, regulated to 5.0V)
                           │
                           ├──► 1N5822 Diode (D1) ──► FRDM-MCXN947 (5V_Board)
                           ├──► LM339 Comparators (U4–U7)
                           └──► Pololu QTR-8A Supply (J8 Pin 10)

  Pololu QTR-8A (analog 0..5V) ──► J8 (Pins 2..9) ──► LM339 (RV1 threshold) ──► S10..S17 (3.3V GPIO, MCU)
```

The firmware reads channels **`S10–S17`**, which are routed through connector **`J8`** and use **`RV1`** as their shared comparator threshold reference.

---

## 7. PCB Shield Assembly

All components on the `NXPCUP-Shield-FRDM-MCXN947` are through-hole (THT) or pre-assembled modules. Assembly sequence:

1. **Passives & protection:** `10 kΩ` resistors (`R1–R20`), `100 nF` ceramic capacitors (`C1–C6`), and the `1N5822` Schottky diode (`D1`) soldered flush to the PCB.
2. **IC sockets:** Four 14-pin DIP sockets (`U4–U7`) soldered with their notches aligned to the silkscreen.
3. **Board & peripheral headers:** FRDM stacking headers (`J1`, `J2`, `J4` on Rev B, `J5`, `J6`), 2×5 headers (`J7`, `J8`, `J9`, plus `J3` on Rev B), and auxiliary pin headers.
4. **Power & motor connectors:** `XT60` battery connector (`J10`) and outward-facing 2-pin screw terminals (`J11`, `J12`).
5. **Controls & trimmers:** Threshold potentiometers (`RV1`, `RV2`), main power switch (`S1`), and 4-position DIP switch (`SW1`, with **position 3 set to ON** as required by the shield schematic).
6. **Modules & ICs:** `MP1584EN` buck converter (`U1`) installed and trimmed to `5.0V` output prior to populating the four `LM339` comparator ICs into sockets `U4–U7`; dual `DRV8833` motor driver modules (`U2`, `U3`) soldered in place.

Electrical checks passed prior to stacking the shield onto the `FRDM-MCXN947`: visual inspection of all joints, continuity/resistance checks confirming no shorts on `XT60` or `5V–GND` (`> 1 kΩ`), forward/reverse verification of `D1`, and `5.0V` regulation check on `U1`.

![PCB Shield Close-Up](photos/pcb-closseup.jpeg)

---

## 8. Mechanical Assembly

- **Drive train:** Two `25GA-370` DC motors mounted symmetrically and parallel on the 3D-printed chassis using M3 screws.
- **Wheels & adapters:** 65 mm wheels mounted via HEX adapters tightened onto the flat face of each D-shaft motor axle, spinning freely with no chassis clearance issues.
- **Front support:** 1/2" metal ball caster mounted centrally at the front to keep the chassis level.
- **Battery placement:** 2S LiPo battery centered on the chassis for balanced weight distribution and secured with zip ties; the 3-pin balance lead remains unconnected and stowed.
- **Electronics stack:** `FRDM-MCXN947` mounted on four `M3 × 20 mm` standoffs with the assembled `NXPCUP-Shield` seated firmly on its headers.
- **Sensor bar:** `Pololu QTR-8A` mounted at the front (~14 cm ahead of the rear axle), parallel to the track surface at the optimal **3–5 mm** sensing height.
- **Motor wiring:** Left and right motor leads terminated into screw blocks `J11` and `J12`, routed clear of the wheels. Motor polarity and left/right mapping are configured in firmware (`SWAP_MOTORS = 0`, `INVERT_LEFT = 1`, `INVERT_RIGHT = 0`).

| Assembled Robot | Top View |
| :---: | :---: |
| ![Assembled Robot](photos/montaj1.jpeg) | ![Top View](photos/montajdesus.jpeg) |

---

## 9. Pololu QTR-8A Sensor Integration (`J8`)

The robot uses the analog **Pololu QTR-8A (`IRS02A` / `0J3761`)** array (identifiable by the eight black `473` voltage-divider resistors on the sensor face) rather than the default `HY-S301` module. Because the two boards use different pinouts, the array is wired to shield connector **`J8`** using 10 individual female-to-female Dupont wires instead of a straight ribbon cable:

- **Default `HY-S301` order:** `[GND] [IR] [D1..D8] [VCC]` (power rails at opposite ends).
- **Pololu `QTR-8A` order:** `[8..1] [LEDON] [VCC] [GND]` (control and power rails grouped at one end).
- **`LEDON` (IR emitter control):** Left unconnected; an onboard pull-up keeps all IR LEDs continuously enabled.
- **`3.3V BYPASS` pads:** Left open because the array is supplied with `5.0V` from the shield.

### Pololu QTR-8A Pinout (11×1 header, viewed from the back)

```text
  [8]   [7]   [6]    [5]     [4]    [3]   [2]  [1]  [LEDON] [VCC] [GND■]
 Brown  Red  Orange Yellow  Green  Blue  Violet Grey  (NC)  White  Black
```
*(The six square pads on the secondary row are internally tied to `GND`.)*

### Shield Connector `J8` (`Conn_02x05`, top view)

Board oriented with components facing up, yellow `XT60` on the left, blue trimmer `RV1` immediately to the left of `J8`, and the `J8` keying notch facing down toward the bottom edge of the PCB:

```text
                 (toward U6 / U7 comparators — TOP row)
        ┌──────────────────────────────────────────────────────┐
        │   GREY      BLUE     YELLOW     RED      WHITE (+5V) │
(RV1) ← │  (S10)     (S12)     (S14)     (S16)      (Pin 10)   │ → (J7)
        │                                                      │
        │  BLACK     VIOLET    GREEN    ORANGE       BROWN     │
        │  (GND)     (S11)     (S13)     (S15)       (S17)     │
        └────────────────────  [notch]  ───────────────────────┘
                      (bottom edge of the PCB)
```

### Wiring Harness Table (QTR-8A → Shield `J8`)

| Pololu QTR-8A Pin | Wire Color | Shield `J8` Pin | Shield Net / Firmware Channel |
| :---: | :---: | :---: | :--- |
| **`GND`** (far-right square pad) | Black | **Pin 1** (bottom-left) | `GND` |
| **`VCC`** (second from right) | White | **Pin 10** (top-right) | `5V_Board` (`+5V`) |
| **`LEDON`** (next to sensor `1`) | — | Unconnected | IR emitters ON (internal pull-up) |
| **`1`** | Grey | **Pin 2** | `I10` → `raw_S10()` |
| **`2`** | Violet | **Pin 3** | `I11` → `raw_S11()` |
| **`3`** | Blue | **Pin 4** | `I12` → `raw_S12()` |
| **`4`** | Green | **Pin 5** | `I13` → `raw_S13()` |
| **`5`** | Yellow | **Pin 6** | `I14` → `raw_S14()` |
| **`6`** | Orange | **Pin 7** | `I15` → `raw_S15()` |
| **`7`** | Red | **Pin 8** | `I16` → `raw_S16()` |
| **`8`** | Brown | **Pin 9** | `I17` → `raw_S17()` |

*(Physical left/right mapping is handled in software via `REVERSE_SENSOR_ORDER 1` in `maze_solver.c`, mapping physical left → `S17..S14` and physical right → `S13..S10` without rewiring.)*

---

## 10. Hardware Verification & Calibration

- **Power rails:** Battery connected via `J10` (`S1` ON) supplies `~7.4–8.4V` to `+BATT`, `5.0V ± 0.25V` on the regulated rail, and `3.3V ± 0.15V` on the `FRDM-MCXN947` logic rail.
- **Driver status:** Red power indicator LEDs on both `DRV8833` modules (`U2`, `U3`) illuminate on power-up with no abnormal heating.
- **IR array check:** All eight IR emitter pairs on the `Pololu QTR-8A` are confirmed active (visible via phone camera).
- **Threshold calibration:** With the sensor bar positioned at 3–5 mm over the track surface and USB-C connected to `J17` (`MCU-LINK`, `115200` baud), potentiometer **`RV1`** is tuned so `CHECKPOINT 0` prints `00000000` over white background and `1` only for sensors directly over the black line.

---

## 11. Documentation & Resources

- **[Testing & Calibration Guide](docs/TESTING_GUIDE.md)** — Toolchain setup, MCUXpresso & CLI build/flash, checkpoint sequence (`0 → 6`), and tuning table.
- **[Hackathon Resources & Engineering Notes](docs/RESOURCES.md)** — Datasheets, algorithm references, and lessons learned from floor testing.
- [NXP Cup Line Follower Documentation (GitFront)](https://gitfront.io/r/cristiannxp/xHvo63TFm7h4/NXP-Linefollower/)
- [NXP FRDM-MCXN947 Product Page](https://www.nxp.com/design/design-center/development-boards-and-designs/FRDM-MCXN947)
- [Pololu QTR-8A and QTR-8RC User's Guide](https://www.pololu.com/docs/0J12/all)
- [Pololu 3pi Maze Solver Reference (`pololu/libpololu-avr`)](https://github.com/pololu/libpololu-avr)
- [Texas Instruments DRV8833 Datasheet](https://www.ti.com/product/DRV8833)
- [Texas Instruments LM339 Datasheet](https://www.ti.com/product/LM339)
