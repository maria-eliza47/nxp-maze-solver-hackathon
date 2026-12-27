# Setup, Calibration & Testing Guide — NXP Maze Solver

Step-by-step guide for building, flashing, calibrating, and testing the **`nxpcup-linefollower`** firmware on the **NXP `FRDM-MCXN947`**.

---

## 1. Prerequisites & Toolchain Setup

### Recommended: MCUXpresso IDE (GUI)

1. Download and install **MCUXpresso IDE** from [nxp.com/mcuxpresso/ide](https://www.nxp.com/mcuxpresso/ide) (bundles `arm-none-eabi-gcc`, `LinkServer`, and `MCU-LINK` USB drivers).
2. Open MCUXpresso IDE → **Welcome** → **Download and Install SDKs** → search for **`MCXN947`** → **Install**.
3. Import the project from this repository:
   - *File → Import → General → Existing Projects into Workspace*
   - Select root directory: **`nxpcup-linefollower/`** inside this repo → **Finish**.
4. Connect the robot to your PC via **USB-C on port `J17 MCU-LINK`** (on the `FRDM-MCXN947`, not the shield).
5. Build (`Ctrl+B` or the hammer icon) → click **Debug** → select **MCU-LINK CMSIS-DAP** → press **Resume (`F8`)**.

### Alternative: Command-Line Build & Flash

With the MCUXpresso toolchain binaries (`tools/bin`, `binaries`, `buildtools/bin`) on your `PATH`:

```powershell
# 1. Build
Set-Location "nxpcup-linefollower\Debug"
make -r -j8 all

# 2. Flash with LinkServer
LinkServer.exe flash MCXN947:FRDM-MCXN947 load "nxpcup-linefollower\Debug\nxpcup-linefollower.axf"
```

*(If debugging serial output separately, open a terminal at **`115200` baud** on the `MCU-Link VCom Port`.)*

---

## 2. Mandatory Untethered Floor-Run Procedure

> **Why this matters:** The project `.cproject` builds with `SDK_DEBUGCONSOLE=0` (ARM Semihosting). Calling `PRINTF` without an attached debugger executes `BKPT 0xAB` and stalls the microcontroller!

`maze_solver.c` automatically protects against this:
- `MAZE_USE_PRINTF` is **`1`** only in USB desk modes (`CHECKPOINT 0, 4, 6`).
- `MAZE_USE_PRINTF` is **`0`** in floor-run modes (`CHECKPOINT 1, 2, 3, 5`).

After flashing any floor-run checkpoint:
1. Click **Stop / Terminate** in MCUXpresso IDE (if running a debug session).
2. **Unplug the USB-C cable** from `J17`.
3. Switch battery power **OFF** for ~2 seconds.
4. Place the robot centered near the start line (wheels straight, sensors over the track).
5. Switch battery power **ON** and take your hands clear (`START_DELAY_MS = 2000 ms` grace delay before moving).

---

## 3. Step-by-Step Calibration & Testing Sequence

All modes are selected by editing a single line at the top of [`../nxpcup-linefollower/source/maze_solver.c`](../nxpcup-linefollower/source/maze_solver.c):

```c
#define CHECKPOINT 3
```

Always test in the following order when bringing up a new robot or track surface:

### Step 1 — `CHECKPOINT 0`: Desk Sensor Test (Motors OFF, USB Connected)

- Keeps motors disabled and prints every `100 ms`:
  ```text
  mask=00011000 found=1 pos=+0.00
  ```
- Also prints a decision preview (`L/S/R -> action`) and a simplification sanity check (`LBL -> S`).
- Adjust trimmer **`RV1`** while holding the sensor bar at its mounted height (**3–5 mm**):
  - Over **white** background: `00000000`.
  - Over **black** tape: `1` only under sensors directly above the line.
- If white reads `11111111` and black reads `0` → flip `#define LINE_ACTIVE_HIGH 0`.
- If sweeping tape physically left-to-right moves the `1` bit right-to-left → toggle `#define REVERSE_SENSOR_ORDER` (`1` on our wired QTR-8A harness).

### Step 2 — `CHECKPOINT 4`: Motor Direction Test (Wheels in the Air!)

- Lift the robot so both wheels spin freely. The test cycles through:
  1. Left wheel only, forward (`2 s`)
  2. Right wheel only, forward (`2 s`)
  3. Both wheels forward (`2 s`)
  4. Both wheels backward (`2 s`)
  5. Spin left (`2 s`)
  6. Spin right (`2 s`)
- Fix mismatches in `maze_solver.c` (never rewire or edit `main.c` if avoidable):
  - Left/right swapped → toggle `#define SWAP_MOTORS`.
  - Left wheel reversed → toggle `#define INVERT_LEFT`.
  - Right wheel reversed → toggle `#define INVERT_RIGHT`.

### Step 3 — `CHECKPOINT 5`: Straight-Line Trim Test

- Ignores sensors and drives straight open-loop for `4000 ms` at `BASE_SPEED`.
- Place the robot along a straight reference strip of tape and watch for drift:
  - Note: in `hbridge.c`, negative hardware PWM uses **Slow Decay** (`DIR = 1`, higher torque) and positive hardware PWM uses **Fast Decay** (`DIR = 0`).
  - Our `drive()` function applies **`TRIM_LEFT` (`52%`)** to Slow Decay and **`TRIM_RIGHT` (`100%`)** to Fast Decay on both wheels so forward, reverse, and pivot commands stay symmetrical.
- If the robot curves persistently to one side, adjust `TRIM_LEFT` / `TRIM_RIGHT` in small steps (`±2%`).

### Step 4 — `CHECKPOINT 1`: Line Follower Test

- Follows lines with a PD controller (`KP = 8.5`, `KD = 18.0`), takes forced corners, goes straight over crossings, and stops on the wide finish band.
- If it wobbles on straights → raise `KD` slightly (e.g., `18 → 22`).
- If it lags on tight curves → raise `KP` slightly (e.g., `8.5 → 10.0`).
- If it stops prematurely on a thick `+` intersection → raise `FINISH_MS` (default `190 ms`) or `FINISH_MIN_BITS` (default `6`).

### Step 5 — `CHECKPOINT 2`: Maze Solver Exploration (No Replay)

- Solves any unseen loop-free maze using the wall-following rule (`USE_LEFT_HAND = 1` for Left-Hand `L > S > R > B`, or `0` for Right-Hand `R > S > L > B`), executes U-turns (`B`) in dead ends, and stops permanently on the finish band.
- If the robot turns slightly too early or too late at T-junctions → tune `INCH_MS` in `±15 ms` steps (currently `145 ms` for the ~14 cm sensor bar overhang).
- If crooked straight lines falsely trigger junctions → confirm `JUNCTION_SAMPLES = 3` and `JUNCTION_MIN_BITS = 5`.

### Step 6 — `CHECKPOINT 3`: Exploration + Minimization + Faster Run 2 Replay *(Default)*

Designed for competitions with two consecutive runs on the same unseen maze:

1. **Run 1 (Exploration):** Switch battery power **ON** at the start line. The robot explores using the hand rule, simplifies dead-end detours online (`x B y` angle reduction) into `s_path[]`, and stops on the finish band.
2. **Between runs — KEEP POWER `ON`!** Do **not** switch off the battery (or `s_path[]` in RAM will be cleared). Lift the robot off the finish band and place it back near the start line.
3. **Run 2 (Replay):** `wait_for_put_back()` automatically detects a clean single line for `1 s`, waits `START_DELAY_MS` (`2 s`), and replays the shortest path at **`REPLAY_SPEED = 47`**, gliding straight through known `'S'` intersections via `cross_straight_fast()` without stopping. If an unexpected dead end occurs, it automatically falls back to the hand rule so it still reaches the finish.

### Step 7 — `CHECKPOINT 6`: Reading `.noinit` SRAM Black-Box Telemetry

`ENABLE_FLASH_LOG` is intentionally set to `0` (raw `FMU0` erase without ROMAPI stalled `CCIF=0` on `MCXN947`). Instead, the robot logs up to **`128` events** into `.noinit` SRAM (`g_blackbox`).

**How to preserve the log after a floor run:**
1. **Plug USB-C into `J17` FIRST** while the battery switch is still **ON**.
2. Switch battery power **OFF** (USB power keeps SRAM alive).
3. Change `#define CHECKPOINT 6`, rebuild, flash (or inspect `g_blackbox` directly via LinkServer GDB), and open the debug console to view lines like:
   ```text
   #04 t= 6450ms wide=11111000 post=00011000 L/S/R/D=1/1/0/0 hits=12/0 sv=5 err=+0.0 -> L (turn=240ms OK)
   ```

*(Fields: step index, timestamp, junction OR mask, mask after `INCH_MS`, detected exits `L/S/R/D`, edge-hit counts, straight votes out of 5, line error, chosen action, measured turn duration, and status code.)*

---

## 4. Quick Reference — Key Tuning Parameters (`maze_solver.c`)

| Macro | Current Value | Purpose |
| :--- | :---: | :--- |
| `CHECKPOINT` | `3` | Active firmware mode (`0..6`) |
| `USE_LEFT_HAND` | `1` | `1` = Left-Hand (`L > S > R > B`), `0` = Right-Hand (`R > S > L > B`) |
| `LINE_ACTIVE_HIGH` | `1` | `1` when black tape produces bit `1` |
| `REVERSE_SENSOR_ORDER` | `1` | Reverses bit order to match physical QTR-8A orientation |
| `SWAP_MOTORS` | `0` | `0` = `speed1` right, `speed2` left |
| `INVERT_LEFT` / `INVERT_RIGHT` | `1` / `0` | Motor direction polarity |
| `TRIM_LEFT` / `TRIM_RIGHT` | `52` / `100` | Slow-Decay (`52%`) vs. Fast-Decay (`100%`) compensation in `drive()` |
| `BASE_SPEED` | `40` | Segment cruise speed during exploration (Run 1) |
| `REPLAY_SPEED` | `47` | Faster segment cruise speed during replay (Run 2) |
| `SLOW_SPEED` | `40` | Junction-bar crossing speed |
| `TURN_FWD_SPEED` / `TURN_REV_SPEED` | `50` / `50` | Counter-rotating 90° pivot speeds |
| `TURN_SPEED` | `50` | Symmetric 180° `'B'` dead-end pivot speed |
| `KP` / `KD` | `8.5f` / `18.0f` | PD line-following gains (`SMOOTH_FOLLOW = 0`) |
| `CORNER_MIN_SPEED` | `33` | Minimum inner target base speed on tight curves |
| `JUNCTION_SAMPLES` / `JUNCTION_MIN_BITS` | `3` / `5` | Consecutive wide ticks & minimum active sensors to latch a junction |
| `EDGE_CONFIRM_HITS` | `6` | Minimum edge hits (`30 ms`) to confirm a left/right exit |
| `INCH_MS` | `145` | Extra forward travel to place the rear axle over the junction |
| `FINISH_MS` / `FINISH_MIN_BITS` | `190` / `6` | Continuous wide-band duration & bit threshold for finish detection |
| `DEAD_END_ADVANCE_MS` | `70` | Gentle forward creep past dead-end tip before spinning |
| `DEAD_END_BACKUP_MS` / `MAX_MS` | `320` / `410` | Sensor-guided reverse distance after 180° `'B'` turn |
| `DEAD_END_BACKUP_SPEED` | `45` | Reverse speed after `'B'` turn |
| `TURN_MIN_MS` / `TURN_B_MIN_MS` | `95` / `380` | Phase 1 minimum turn time before searching for the new line |
