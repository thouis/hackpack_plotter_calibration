# Penplot Firmware And Tooling

This repository contains multiple Arduino sketches and Python tools for a two-string wall plotter.
This project is based on CrunchLabs LLC String Plotter Code.

The project has evolved through several control approaches:

- menu-driven drawing from SD card (`drawing/`)
- dedicated calibration workflows (`calibration/`)
- serial IK control (`serial_control/`)
- stateless encoder-target control (`serial_stepper_control/`)

If you are new to this codebase, start with:

1. `calibration/calibration.ino` to set motor/encoder direction flags.
2. `drawing/drawing.ino` to run SD-based plotting.
3. `serial_stepper_control/serial_stepper_control.ino` + `serial_control/vision_closed_loop.py` for live camera-closed-loop experiments.

## Repository Layout

- `drawing/`
  - `drawing.ino`: main SD-card drawing firmware
  - `ui.ino`: menu/LED/button UI routines
  - `config.h`: tunable constants
- `calibration/`
  - `calibration.ino`: standalone calibration sketch (no drawing mode)
- `serial_control/`
  - `serial_control.ino`: serial IK control sketch
  - `runner.py`: queue-driven command runner
  - `vision_closed_loop.py`: direct camera+encoder closed-loop controller
  - `instructions.example.jsonl`: example command queue
- `serial_stepper_control/`
  - `serial_stepper_control.ino`: stateless encoder-target serial control sketch
- `penplot_preprocess.py`
  - image-to-plot command generator (`u/d x y` format)
- `CALIBRATION.md`
  - calibration behavior and EEPROM layout reference

## Sketches

### 1) `calibration/calibration.ino` (Standalone Calibration Sketch)

Purpose:

- Calibrate motor direction and encoder direction assumptions.
- Save flip flags to EEPROM so other sketches can load known-good wiring/mount orientation.

When to use:

- first setup on a new robot
- after re-threading strings
- after swapping motors/encoders or changing wiring
- any time one side appears to run opposite expected direction

How it works (high level):

- Uses buttons and LEDs to guide a step-by-step routine.
- Plays out one motor at a known PWM/time window and asks for user confirmation that string length increased.
- Repeats for the other motor.
- Runs a short verify move and checks encoder delta sanity.
- Writes flip flags to EEPROM if checks pass.

Why this sketch matters:

- It gives a stable orientation baseline that both drawing and serial-control sketches rely on.
- It reduces risk of runaway motion from incorrect sign assumptions.

Operational notes:

- Keep strings tensioned during calibration.
- Confirm each prompt deliberately; accidental button presses create bad flip data.
- If verify fails, calibration should be repeated rather than forcing operation.

### 2) `drawing/drawing.ino` (Primary SD Drawing Firmware)

Purpose:

- Production drawing mode from `.plt` files on SD card.
- UI-driven file/preset selection with onboard LEDs and buttons.

This is the main "robot mode" for repeatable autonomous plots.

Core behavior:

- Boots into a menu state.
- User selects file and options (size preset, pen mode options, etc. per firmware version).
- Loads and executes plot commands from SD.
- Uses encoder feedback and motion control routines to track target path segments.

Command format expected by drawing firmware:

- `u X Y` = pen up, move/travel to normalized coordinate
- `d X Y` = pen down, draw to normalized coordinate
- Coordinates are normalized integer space (typically `[0,10000]` domain, mapped by firmware).

Where plot files come from:

- `penplot_preprocess.py` converts images to `.plt` command streams.
- The preprocessor can compact redundant travel operations.

Calibration integration:

- Drawing firmware consumes EEPROM calibration flags.
- Drawing firmware no longer runs an in-sketch calibration flow.
- If EEPROM calibration is missing/invalid, drawing falls back to compiled defaults in `drawing/config.h`.
- Use the standalone `calibration/calibration.ino` sketch to write/update EEPROM calibration.
- If calibration is wrong, drawing will still run but geometry/path direction can be incorrect.
- In drawing mode, `LED_BUILTIN` indicates EEPROM validity at boot:
  - `ON` = EEPROM calibration is valid and loaded
  - `OFF` = EEPROM missing/invalid; defaults from `drawing/config.h` are in use

Use workflow (recommended):

1. Run calibration sketch and verify EEPROM values are sane.
2. Generate `.plt` files with preprocessor.
3. Copy `.plt` files to SD card.
4. Upload `drawing/drawing.ino`.
5. Select file in UI and run.

Troubleshooting drawing issues:

- "Mirrored" or inverted motion: re-run calibration.
- Good shape but wrong placement/scale: review preset dimensions and preprocessing range.
- Timeouts/stalls near edges: reduce working envelope in preprocessing.

### 3) `serial_control/serial_control.ino` (Serial IK Controller)

Purpose:

- Interactive serial command interface for IK-style motion commands (`GOTO`, `HOME`, etc.).

Best for:

- bring-up testing
- scripted command sequences
- diagnostics with direct serial control

Characteristics:

- supports pen control, calibration load/save, motor jog commands, and IK-style target commands
- useful for integration with queue-based Python tools (`runner.py`)

### 4) `serial_stepper_control/serial_stepper_control.ino` (Stateless Encoder-Target Controller)

Purpose:

- Low-level, more robust serial control based on encoder targets instead of XY IK.

Key commands:

- `GOTOENC <left_abs> <right_abs> <pwm> [timeout_ms]`
- `STEP <L|R|B> <IN|OUT> <pwm> <counts> [timeout_ms]`
- `GETENC`, `STATUS`, `STOP`, `SETFLIP`, `SAVECAL`

Design intent:

- Keep firmware simple and deterministic.
- Let Python/camera logic decide where to move in image-space.
- Use absolute encoder error and timeout checks in firmware for safety.

This sketch is preferable for camera-closed-loop experiments where geometric IK is unreliable or setup-dependent.

## Python Tools

### `penplot_preprocess.py`

Converts source images into plot commands.

Typical usage:

```bash
python penplot_preprocess.py input.png -o output.plt
```

Notable behavior:

- outputs normalized integer coordinates
- emits `u` (travel) and `d` (draw)
- compacts redundant commands to reduce move count

### `serial_control/runner.py`

Queue-based command runner.

- Reads JSONL instruction file.
- Sends serial commands.
- Captures camera frames with ffmpeg.
- Writes result/state JSONL snapshots.

Useful for reproducible scripted test sequences.

### `serial_control/vision_closed_loop.py`

Direct closed-loop controller.

- Opens serial and camera directly.
- Learns motor-to-image direction vectors through probe moves.
- Sends incremental encoder-target moves toward a camera target.
- Logs each move and adaptation decision.

Useful when you want rapid interactive convergence without queue latency.

## Compile And Upload

Example (Nano ATmega328 new bootloader variants may differ in your setup):

```bash
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328 /Users/thouis/penplot/drawing
arduino-cli upload -p /dev/cu.usbserial-10 --fqbn arduino:avr:nano:cpu=atmega328 /Users/thouis/penplot/drawing
```

Swap sketch path (`drawing`, `calibration`, `serial_control`, `serial_stepper_control`) as needed.

## Recommended Operating Modes

- Stable art output:
  - `calibration` -> `drawing` firmware + preprocessed `.plt` files.
- Experimental camera-guided control:
  - `serial_stepper_control` + `vision_closed_loop.py`.
- Protocol/diagnostic scripting:
  - `serial_control` + `runner.py`.

## Safety Notes

- Keep conservative timeouts on all long moves.
- Prefer small incremental moves when camera is the primary feedback source.
- If motion appears wrong, issue `STOP`, recheck flips/calibration, and restart from known anchor.
- Recalibrate after any mechanical change to string routing, motor mounting, or encoder coupling.
