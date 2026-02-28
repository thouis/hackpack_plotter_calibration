# Motor Calibration

## Overview
Motor and encoder direction flags are calibrated interactively and persisted in EEPROM.

- Hold the red button for 3 seconds during a session to start calibration.
- Calibration asks whether each motor move made its string longer, then infers
  encoder polarity from measured encoder count deltas during that move.
- Results are stored in EEPROM and loaded on boot.
- If EEPROM has valid calibration data, automatic startup motor-direction calibration is skipped.

## EEPROM Layout

- Address `0`: magic byte A `0xCA`
- Address `1`: `flipRightMotor` (`0` or `1`)
- Address `2`: `flipLeftMotor` (`0` or `1`)
- Address `3`: magic byte B `0x53`
- Address `4`: `flipRightEncoder` (`0` or `1`)
- Address `5`: `flipLeftEncoder` (`0` or `1`)

Writes use `EEPROM.update()` so unchanged values are not re-written.

## Calibration Flow (Red Button Hold)

1. Hold red button for 3 seconds.
2. All LEDs flash amber until green is released (start confirmation).
3. Right motor plays out for 1.5s.
4. LEDs flash blue while waiting for input:
   - Green release = yes, string got longer
   - Red release = no, string did not get longer
5. Right motor rewinds for 1.5s.
6. Repeat steps 3-5 for left motor.
7. Derive encoder flip flags from encoder sign vs. "got longer" answers.
8. Save all four flip flags to EEPROM.
8. LEDs blink green 5 times.
9. Robot restarts and homes.

If encoder movement is too small to trust (`calibrationMinEncoderDeltaCounts`),
calibration aborts with a red blink sequence and does not save.

## Boot Behavior

At boot, firmware reads EEPROM:

- If magic bytes and all four flip values are valid, load them and mark calibration complete.
- If invalid or missing, keep `config.h` defaults.
