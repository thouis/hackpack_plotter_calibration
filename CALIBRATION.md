# Motor Calibration

## Overview
Motor and encoder direction flags are calibrated interactively and persisted in EEPROM.

- Upload and run the standalone `calibration/calibration.ino` sketch to start calibration.
- Calibration asks whether each motor move made its string longer.
- A post-calibration verify step then drives both motors in logical "spool out"
  for 0.5s and confirms computed string lengths increased.
- Results are stored in EEPROM and loaded on boot.
- If EEPROM data is invalid or missing, firmware uses `config.h` defaults.

## EEPROM Layout

- Address `0`: magic byte A `0xCA`
- Address `1`: `flipRightMotor` (`0` or `1`)
- Address `2`: `flipLeftMotor` (`0` or `1`)
- Address `3`: magic byte B `0x53`
- Address `4`: `flipRightEncoder` (`0` or `1`)
- Address `5`: `flipLeftEncoder` (`0` or `1`)

Writes use `EEPROM.update()` so unchanged values are not re-written.

## Calibration Flow (Standalone Sketch)

1. Upload and run `calibration/calibration.ino`.
2. All LEDs flash amber until green is pressed/held (start confirmation).
3. Right motor plays out for 1.0s.
4. LEDs flash blue while waiting for input:
   - Green press/hold = yes, string got longer
   - Red press/hold = no, string did not get longer
5. Right motor rewinds for 1.0s.
6. Repeat steps 3-5 for left motor.
7. Seed motor/encoder flips from responses and measured deltas.
8. Verify: both motors spool out for 0.5s, then check computed lengths:
   - All green flash = verify pass
   - All red flash = verify fail
9. On verify pass, save all four flip flags to EEPROM.
10. LEDs blink green 5 times.
11. Calibration sketch returns to idle state.

If encoder movement is too small to trust (`calibrationMinEncoderDeltaCounts`) or
verify fails, calibration does not save and returns to idle.

## Boot Behavior

At boot, firmware reads EEPROM:

- If magic bytes and all four flip values are valid, load them.
- If invalid or missing, keep `config.h` defaults.
- In drawing mode, `LED_BUILTIN` mirrors this check:
  - `ON` means EEPROM calibration is valid and loaded.
  - `OFF` means EEPROM is invalid/missing and defaults are being used.
