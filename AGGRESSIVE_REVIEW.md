# Aggressive Code Review Notes

## Compile Status

Attempted compile command:

`arduino-cli compile --build-path /tmp/arduino-build --fqbn arduino:avr:uno /Users/thouis/penplot`

Result:

- Failed due to missing library header: `AS5600.h`
- `arduino-cli lib list` reports no libraries installed

USER: I've added this to the directory.  

## Priority Findings

### 1. [P1 reliability] Calibration confirmation loops can deadlock forever on button fault

Locations:

- `penplot.ino:558` (`waitForYesNo()`)
- `penplot.ino:590` (`runMotorCalibration()`)

Issue:

- Both loops are unbounded with no timeout or cancel path.
- If button hardware is stuck/disconnected, system never exits those loops.

USER: Assume buttons are working


Suggested improvement:

- Add timeout and explicit failure handling (red error blink + return/restart).
- Add user cancel gesture (for example long-hold red).

### 2. [P1 safety] Permanent `while(true)` error loops prevent in-field recovery

Locations:

- `penplot.ino:429` (SD init fail)
- `penplot.ino:441` (file open fail)
- `penplot.ino:794` (auto-calibration timeout)

Issue:

- Device is hard-locked until power cycle.

Suggested improvement:

- Add retry/recover controls (green = retry, red = restart/select file).

USER: sounds good, do it.  calibration timeout is bad, so only path == red restart



### 3. [P1 operational risk] Blocking homing/calibration loops ignore emergency input

Locations:

- `penplot.ino:727` (`restart(true)` homing loop)
- `penplot.ino:828` (auto-calibration homing loop)

Issue:

- During blocking motor motion, buttons are not polled.
- No immediate stop/cancel path if behavior is wrong.

Suggested improvement:

- Poll buttons inside blocking loops and support abort/stop behavior.

USER:  Sounds good.  Red = reset, green = pause/unpause

### 4. [P2 maintainability] Calibration constants are hardcoded in source

Locations:

- `penplot.ino:610-628` (motor calibration motion profile)
- `penplot.ino:660` (3s hold threshold)
- `penplot.ino:566`, `penplot.ino:596` (blink cadences)

Issue:

- Tuning requires source edits and reflashing.

Suggested improvement:

- Move calibration constants into `config.h`.


USER: this still requires edits and reflashing, but agree, move them

### 5. [P2 maintainability] Single-file firmware is too tightly coupled

Location:

- `penplot.ino` (~1175 lines)

Issue:

- UI, motion control, EEPROM, parser, and calibration logic are interleaved.
- Change risk and review cost are high.

Suggested improvement:

- Split into modules: `ui`, `motion`, `calibration`, `storage`, `plot_parser`.


USER: move calibration to its own file, but leave the rest for now

### 6. [P2 data integrity] EEPROM schema is minimal and not versioned

Location:

- `penplot.ino:523-540` (`loadCalibrationFromEEPROM()`)

Issue:

- Validity check uses only magic byte + two bool fields.
- No schema versioning or checksum.

Suggested improvement:

- Store a compact struct with `version`, flags, and checksum/CRC.

USER: no, but add another magic byte after the flags

### 7. [P2 performance] AVR hot paths use heavy floating-point math

Locations (examples):

- `penplot.ino:871` (`lengthsToXY` call each move cycle)
- `penplot.ino:955-956` (`sqrt(pow(...)+pow(...))`)
- `penplot.ino:1039` (`pow` in pen style)

Issue:

- On AVR, `pow/sqrt/sin/cos` are expensive and can reduce control responsiveness.

Suggested improvement:

- Replace `pow(x, 2)` with `x*x`, precompute constants, and consider fixed-point in hot paths.


USER: use clearest code.  the robot is slow, code doesn't need optimization

### 8. [P3 UX consistency] LED behavior is scattered and ad hoc

Locations:

- Multiple regions in `runUI`, `runPlotter`, `pause`, and calibration helpers.

Issue:

- Pattern behavior is not centralized; difficult to keep semantics consistent.

Suggested improvement:

- Introduce small LED state machine (`enum` + update function).


USER: how would this be better?  More maintainable?  If there are some more useful state indicators (waiting for input, busy homing/calibrating, happy running, error state) then it's fine to make those stateful and separate, but keep code clear.


### 9. [P3 tooling] Build/dependency setup is not reproducible from repo

Issue:

- Required libraries are not documented/pinned in a build setup guide.

Suggested improvement:

- Add firmware build setup section with exact `arduino-cli core` and `lib` install commands.

USER: defer for now

### 10. [P3 preprocess scalability] Preprocessor materializes all commands in RAM

Location:

- `penplot_preprocess.py:203` (`commands = list(...)`)

Issue:

- Large images can consume excessive memory.

Suggested improvement:

- Stream commands directly to file and optionally do a separate lightweight stats pass.

USER: not necessary - this program runs on a desktop/laptop, so no need for memory worries.



## Proposed Implementation Order

1. Add timeout and abort paths to interactive calibration loops.
2. Add emergency polling during blocking motor loops.
3. Move calibration tuning constants to `config.h`.
4. Add build/dependency setup docs for reproducible `arduino-cli` builds.




USER: use named constants for speeds in the calibration loop
