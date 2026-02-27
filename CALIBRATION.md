# Motor Calibration

## Overview
Motor winding direction (`flipLeftMotor`, `flipRightMotor`) is now calibrated interactively and persisted in EEPROM.

- Hold the red button for 3 seconds during a session to start calibration.
- Calibration asks whether each motor move made its string longer.
- Results are stored in EEPROM and loaded on boot.
- If EEPROM has valid calibration data, automatic startup motor-direction calibration is skipped.

## EEPROM Layout

- Address `0`: magic byte A `0xCA`
- Address `1`: `flipRightMotor` (`0` or `1`)
- Address `2`: `flipLeftMotor` (`0` or `1`)
- Address `3`: magic byte B `0x53`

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
7. Save motor flip flags to EEPROM.
8. LEDs blink green 5 times.
9. Robot restarts and homes.

## Boot Behavior

At boot, firmware reads EEPROM:

- If magic byte and values are valid, load motor flip flags and mark calibration complete.
- If invalid or missing, keep `config.h` defaults and run the automatic startup calibration path.

## Encoder Flip Flags

Encoder direction flags are still configured in `config.h`:

- `flipLeftEncoder`
- `flipRightEncoder`

They are independent from motor flip flags and are not part of this interactive EEPROM flow.
