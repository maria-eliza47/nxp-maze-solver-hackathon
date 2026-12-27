# Hackathon Resources & Engineering Notes

Curated references and practical engineering lessons from building and tuning the **NXP Cup Maze Solver & Line Follower** for the **UR Challenges · NXP Maze Solver Hackathon (Unibuc Robotics)**.

---

## 1. Official Hardware & SDK Documentation

- **[NXP Cup Line Follower Documentation (GitFront)](https://gitfront.io/r/cristiannxp/xHvo63TFm7h4/NXP-Linefollower/)** — Starter kit documentation, shield assembly instructions, and baseline code.
- **[NXP FRDM-MCXN947 Product Page](https://www.nxp.com/design/design-center/development-boards-and-designs/FRDM-MCXN947)** — Board overview, pinout diagrams, schematics, and MCU-LINK debugger details.
- **[MCUXpresso IDE](https://www.nxp.com/mcuxpresso/ide)** — Official Eclipse-based IDE bundling `arm-none-eabi-gcc`, `LinkServer`, and `MCU-LINK` drivers.
- **[MCUXpresso SDK Builder](https://mcuxpresso.nxp.com/)** — SDK packages and peripheral driver documentation for `MCXN947`.

---

## 2. Component Datasheets & Sensor Guides

- **[Pololu QTR-8A and QTR-8RC User's Guide](https://www.pololu.com/docs/0J12/all)** — Pinout, `LEDON` pull-up behavior, `3.3V BYPASS` jumpers, and optimal 3–5 mm sensing height.
- **[Texas Instruments DRV8833 Datasheet](https://www.ti.com/product/DRV8833)** — Dual H-bridge pinout, PWM control truth table, and **Fast Decay vs. Slow Decay** current regulation behavior.
- **[Texas Instruments LM339 Datasheet](https://www.ti.com/product/LM339)** — Quad open-collector comparator electrical characteristics and pull-up resistor sizing.

---

## 3. Maze-Solving Algorithms & Code References

- **[Pololu 3pi Maze Solver (`pololu/libpololu-avr`)](https://github.com/pololu/libpololu-avr)** — Classic reference implementation (`examples_templates/3pi-mazesolver/`: `maze-solve.c`, `follow-segment.c`, `turn.c`) demonstrating the clean `follow_segment → cross_junction → choose → turn` architecture.
- **Wall-Following & Dead-End Simplification (Tree Mazes / No Loops):**
  - Left-Hand Rule (`L > S > R > B`) or Right-Hand Rule (`R > S > L > B`) guarantees finding the exit in any simply connected (loop-free) maze.
  - Representing moves as angles (`S = 0°`, `R = 90°`, `B = 180°`, `L = 270°`) collapses every `x B y` detour cleanly into `(angle(x) + 180° + angle(y)) mod 360°`:

    | Sequence | Combined Angle | Simplified Move |
    | :---: | :---: | :---: |
    | `L B L` | `720° mod 360° = 0°` | **`S`** |
    | `L B S` | `450° mod 360° = 90°` | **`R`** |
    | `S B L` | `450° mod 360° = 90°` | **`R`** |
    | `R B R` | `360° mod 360° = 0°` | **`S`** |
    | `R B S` | `270° mod 360° = 270°` | **`L`** |
    | `S B R` | `270° mod 360° = 270°` | **`L`** |
    | `L B R` | `540° mod 360° = 180°` | **`B`** |
    | `R B L` | `540° mod 360° = 180°` | **`B`** |
    | `S B S` | `180° mod 360° = 180°` | **`B`** |

  - Note: for mazes **with loops**, a wall-follower is no longer guaranteed to visit the exit — Flood Fill / BFS with wheel encoders would be required instead.

---

## 4. Practical Lessons Learned During the Hackathon

1. **QTR-8A vs. `HY-S301` Wiring Harness:**
   The Pololu `QTR-8A` groups `[LEDON][VCC][GND]` at one end, unlike the default `HY-S301` ribbon layout. Using 10 individual female-to-female Dupont wires to `J8` (leaving `LEDON` floating for always-on IR LEDs) completely avoids soldering errors, and `REVERSE_SENSOR_ORDER 1` aligns software orientation without rewiring.
2. **Preventing `DRV8833` Left/Right Torque Asymmetry:**
   The course `hbridge.c` computes `duty = (speed >= 0) ? speed : 100 + speed` with `DIR = 0/1`, which drives negative commands in **Slow Decay** (~2× effective torque at low PWM) and positive commands in **Fast Decay**. Scaling by hardware command sign (`TRIM_LEFT = 52%` for Slow Decay, `TRIM_RIGHT = 100%` for Fast Decay) in `drive()` fixed curved drift and uneven pivots across both directions.
3. **Handling a ~14 cm Front Sensor Bar Overhang:**
   With the QTR-8A mounted far ahead of the rear axle, a 180° `'B'` turn in a short dead end can swing the sensor bar past the junction behind the robot, causing the robot to skip that junction on exit. Combining a short `DEAD_END_ADVANCE_MS` creep with a **sensor-guided reverse** after `'B'` stops the bar cleanly before the junction.
4. **Semihosting (`BKPT 0xAB`) Freezes Untethered Robots:**
   When `SDK_DEBUGCONSOLE=0` is configured for MCUXpresso semihosting, leaving `PRINTF` enabled on battery power can stall the Cortex-M33 CPU. Disabling `MAZE_USE_PRINTF` automatically for floor-run modes (`CHECKPOINT 1, 2, 3, 5`) eliminates random hangs.
5. **`.noinit` SRAM Telemetry Over Raw Flash Writes:**
   Raw `FMU0` erase commands without ROMAPI stalled with `FSTAT = 0x900` on `MCXN947`. Logging 128 compact 16-byte events into `.noinit` SRAM (`g_blackbox`) takes zero noticeable loop time and survives warm resets and `SW1` power-off as long as USB-C is plugged in first.
6. **Mechanical & Power Hygiene Matters:**
   Wiping dust off the rubber tires and swapping to a freshly charged 2S LiPo battery immediately eliminated erratic turns and inconsistent dead-end recovery during floor testing.
7. **Change One or Two Parameters at a Time:**
   Stacking too many heuristic changes simultaneously (lower corner speed minimums, shorter `TURN_B_MIN_MS`, aggressive straight-line scaling, and asymmetric backup speeds) degraded tracking immediately. Keeping a known-good baseline and validating against Black-Box event logs led to far faster convergence.
