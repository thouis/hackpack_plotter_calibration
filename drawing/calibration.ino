#pragma region CALIBRATION

enum CalibrationState {
  CAL_IDLE = 0,
  CAL_MANUAL_WAIT_START,
  CAL_MANUAL_PREMOVE_DELAY,
  CAL_MANUAL_RIGHT_PLAYOUT,
  CAL_MANUAL_RIGHT_PROMPT,
  CAL_MANUAL_RIGHT_REWIND,
  CAL_MANUAL_LEFT_PLAYOUT,
  CAL_MANUAL_LEFT_PROMPT,
  CAL_MANUAL_LEFT_REWIND,
  CAL_MANUAL_SAVE,
  CAL_MANUAL_SUCCESS_BLINK
};

CalibrationState calibrationState = CAL_IDLE;
uint32_t calibrationStateStartedMs = 0;
uint32_t calibrationNextBlinkMs = 0;
uint32_t calibrationPromptReadyMs = 0;
bool calibrationLightsOn = false;
bool calibrationRightGotLonger = false;
bool calibrationLeftGotLonger = false;
uint8_t calibrationSuccessBlinkToggles = 0;
int32_t calibrationRightStartCounts = 0;
int32_t calibrationLeftStartCounts = 0;
int32_t calibrationRightDeltaCounts = 0;
int32_t calibrationLeftDeltaCounts = 0;

bool runPostCalibrationVerify() {
  // Command both motors to logical "string lengthen" using calibrated motor flips.
  int leftCmd = flipLeftMotor ? -calibrationMotorPwm : calibrationMotorPwm;
  int rightCmd = flipRightMotor ? -calibrationMotorPwm : calibrationMotorPwm;

  tcaselect(0);
  int32_t leftStart = encL.getCumulativePosition();
  tcaselect(1);
  int32_t rightStart = encR.getCumulativePosition();

  driveMotors(leftCmd, true);
  driveMotors(rightCmd, false);
  uint32_t stopAt = millis() + calibrationVerifyRunMs;
  while ((int32_t)(millis() - stopAt) < 0) {
    redButton.loop();
    greenButton.loop();
  }
  stopAllMotors();

  tcaselect(0);
  int32_t leftEnd = encL.getCumulativePosition();
  tcaselect(1);
  int32_t rightEnd = encR.getCumulativePosition();

  int32_t leftDelta = leftEnd - leftStart;
  int32_t rightDelta = rightEnd - rightStart;
  int32_t absLeft = (leftDelta < 0) ? -leftDelta : leftDelta;
  int32_t absRight = (rightDelta < 0) ? -rightDelta : rightDelta;
  if (absLeft < calibrationMinEncoderDeltaCounts || absRight < calibrationMinEncoderDeltaCounts) {
    showAllPixels(255, 0, 0);
    delay(600);
    clearPixels();
    return false;
  }

  // Auto-set encoder flips from observed verify direction.
  flipLeftEncoder = (leftDelta < 0);
  flipRightEncoder = (rightDelta < 0);

  float leftStartLen = lengthFromCounts(leftStart, flipLeftEncoder, Plotter.initStringLengths[0]);
  float leftEndLen = lengthFromCounts(leftEnd, flipLeftEncoder, Plotter.initStringLengths[0]);
  float rightStartLen = lengthFromCounts(rightStart, flipRightEncoder, Plotter.initStringLengths[1]);
  float rightEndLen = lengthFromCounts(rightEnd, flipRightEncoder, Plotter.initStringLengths[1]);
  bool ok = (leftEndLen > leftStartLen) && (rightEndLen > rightStartLen);

  showAllPixels(ok ? 0 : 255, ok ? 255 : 0, 0);
  delay(600);
  clearPixels();
  return ok;
}

bool tickCalibrationBlink(uint8_t r, uint8_t g, uint8_t b, uint16_t intervalMs) {
  if (millis() < calibrationNextBlinkMs) return false;
  calibrationNextBlinkMs = millis() + intervalMs;
  calibrationLightsOn = !calibrationLightsOn;
  if (calibrationLightsOn) showAllPixels(r, g, b);
  else clearPixels();
  return true;
}

void calibrationEnterState(uint8_t nextState) {
  calibrationState = (CalibrationState)nextState;
  calibrationStateStartedMs = millis();

  switch (calibrationState) {
  case CAL_MANUAL_WAIT_START:
    stopAllMotors();
    UI.paused = false;
    UI.pWasPressed = false;
    myPen.write(Pen.penUp);
    calibrationLightsOn = false;
    calibrationNextBlinkMs = 0;
    break;

  case CAL_MANUAL_PREMOVE_DELAY:
    break;

  case CAL_MANUAL_RIGHT_PLAYOUT:
    tcaselect(1);
    calibrationRightStartCounts = encR.getCumulativePosition();
    driveMotors(calibrationMotorPwm, false);
    break;

  case CAL_MANUAL_RIGHT_PROMPT:
    driveMotors(0, false);
    redButton.loop();
    greenButton.loop();
    calibrationPromptReadyMs = millis() + 50;
    calibrationLightsOn = false;
    calibrationNextBlinkMs = 0;
    break;

  case CAL_MANUAL_RIGHT_REWIND:
    driveMotors(-calibrationMotorPwm, false);
    break;

  case CAL_MANUAL_LEFT_PLAYOUT:
    tcaselect(0);
    calibrationLeftStartCounts = encL.getCumulativePosition();
    driveMotors(calibrationMotorPwm, true);
    break;

  case CAL_MANUAL_LEFT_PROMPT:
    driveMotors(0, true);
    redButton.loop();
    greenButton.loop();
    calibrationPromptReadyMs = millis() + 50;
    calibrationLightsOn = false;
    calibrationNextBlinkMs = 0;
    break;

  case CAL_MANUAL_LEFT_REWIND:
    driveMotors(-calibrationMotorPwm, true);
    break;

  case CAL_MANUAL_SAVE:
    // Defensive: left motor was already stopped before this state was entered.
    // stopAllMotors() ensures both are off regardless of any future state reordering.
    stopAllMotors();
    flipRightMotor = !calibrationRightGotLonger;
    flipLeftMotor = !calibrationLeftGotLonger;
    int32_t absRight = (calibrationRightDeltaCounts < 0) ? -calibrationRightDeltaCounts
                                                          : calibrationRightDeltaCounts;
    int32_t absLeft = (calibrationLeftDeltaCounts < 0) ? -calibrationLeftDeltaCounts
                                                        : calibrationLeftDeltaCounts;
    if (absRight < calibrationMinEncoderDeltaCounts || absLeft < calibrationMinEncoderDeltaCounts) {
      calibrationState = CAL_IDLE;
      restart(false);
      break;
    }
    // Seed from per-motor prompt responses, then verify with a dual-motor playout.
    flipRightEncoder = (calibrationRightGotLonger != (calibrationRightDeltaCounts > 0));
    flipLeftEncoder = (calibrationLeftGotLonger != (calibrationLeftDeltaCounts > 0));
    if (!runPostCalibrationVerify()) {
      calibrationState = CAL_IDLE;
      restart(false);
      break;
    }

    saveCalibrationToEEPROM();
    calibrationSuccessBlinkToggles = 0;
    calibrationLightsOn = false;
    calibrationNextBlinkMs = 0;
    calibrationEnterState(CAL_MANUAL_SUCCESS_BLINK);
    break;

  case CAL_MANUAL_SUCCESS_BLINK:
  case CAL_IDLE:
  default:
    break;
  }
}

void loadCalibrationFromEEPROM() {
  if (EEPROM.read(EEPROM_ADDR_MAGIC) != EEPROM_MAGIC_BYTE_A ||
      EEPROM.read(EEPROM_ADDR_MAGIC2) != EEPROM_MAGIC_BYTE_B) {
    return;
  }

  uint8_t rawFlipR = EEPROM.read(EEPROM_ADDR_FLIP_R);
  uint8_t rawFlipL = EEPROM.read(EEPROM_ADDR_FLIP_L);
  uint8_t rawFlipEncR = EEPROM.read(EEPROM_ADDR_FLIP_ENC_R);
  uint8_t rawFlipEncL = EEPROM.read(EEPROM_ADDR_FLIP_ENC_L);
  if ((rawFlipR > 1) || (rawFlipL > 1) || (rawFlipEncR > 1) || (rawFlipEncL > 1)) {
    return;
  }

  flipRightMotor = (rawFlipR == 1);
  flipLeftMotor = (rawFlipL == 1);
  flipRightEncoder = (rawFlipEncR == 1);
  flipLeftEncoder = (rawFlipEncL == 1);
  calibrationState = CAL_IDLE;
}

void saveCalibrationToEEPROM() {
  EEPROM.update(EEPROM_ADDR_MAGIC, EEPROM_MAGIC_BYTE_A);
  EEPROM.update(EEPROM_ADDR_FLIP_R, flipRightMotor ? 1 : 0);
  EEPROM.update(EEPROM_ADDR_FLIP_L, flipLeftMotor ? 1 : 0);
  EEPROM.update(EEPROM_ADDR_FLIP_ENC_R, flipRightEncoder ? 1 : 0);
  EEPROM.update(EEPROM_ADDR_FLIP_ENC_L, flipLeftEncoder ? 1 : 0);
  EEPROM.update(EEPROM_ADDR_MAGIC2, EEPROM_MAGIC_BYTE_B);
}

void beginManualCalibration() {
  if (calibrationState != CAL_IDLE) return;
  calibrationEnterState(CAL_MANUAL_WAIT_START);
}

bool calibrationIsBusy() {
  return calibrationState != CAL_IDLE;
}

bool calibrationTick() {
  switch (calibrationState) {
  case CAL_IDLE:
    return false;

  case CAL_MANUAL_WAIT_START:
    redButton.loop();
    greenButton.loop();
    if (greenButton.getState() == LOW || greenButton.isReleased()) {
      calibrationEnterState(CAL_MANUAL_PREMOVE_DELAY);
      return true;
    }

    tickCalibrationBlink(255, 100, 0, calibrationStartBlinkMs);
    return true;

  case CAL_MANUAL_PREMOVE_DELAY:
    if (millis() - calibrationStateStartedMs >= calibrationPreMoveDelayMs) {
      calibrationEnterState(CAL_MANUAL_RIGHT_PLAYOUT);
    }
    return true;

  case CAL_MANUAL_RIGHT_PLAYOUT:
    if (millis() - calibrationStateStartedMs >= calibrationMotorRunMs) {
      tcaselect(1);
      calibrationRightDeltaCounts = encR.getCumulativePosition() - calibrationRightStartCounts;
      calibrationEnterState(CAL_MANUAL_RIGHT_PROMPT);
    }
    return true;

  case CAL_MANUAL_RIGHT_PROMPT:
    redButton.loop();
    greenButton.loop();
    if (millis() >= calibrationPromptReadyMs) {
      if (greenButton.getState() == LOW || greenButton.isReleased()) {
        calibrationRightGotLonger = true;
        calibrationEnterState(CAL_MANUAL_RIGHT_REWIND);
        return true;
      }
      if (redButton.getState() == LOW || redButton.isReleased()) {
        calibrationRightGotLonger = false;
        calibrationEnterState(CAL_MANUAL_RIGHT_REWIND);
        return true;
      }
    }

    tickCalibrationBlink(0, 0, 255, calibrationPromptBlinkMs);
    return true;

  case CAL_MANUAL_RIGHT_REWIND:
    if (millis() - calibrationStateStartedMs >= calibrationMotorRunMs) {
      driveMotors(0, false);
      calibrationEnterState(CAL_MANUAL_LEFT_PLAYOUT);
    }
    return true;

  case CAL_MANUAL_LEFT_PLAYOUT:
    if (millis() - calibrationStateStartedMs >= calibrationMotorRunMs) {
      tcaselect(0);
      calibrationLeftDeltaCounts = encL.getCumulativePosition() - calibrationLeftStartCounts;
      calibrationEnterState(CAL_MANUAL_LEFT_PROMPT);
    }
    return true;

  case CAL_MANUAL_LEFT_PROMPT:
    redButton.loop();
    greenButton.loop();
    if (millis() >= calibrationPromptReadyMs) {
      if (greenButton.getState() == LOW || greenButton.isReleased()) {
        calibrationLeftGotLonger = true;
        calibrationEnterState(CAL_MANUAL_LEFT_REWIND);
        return true;
      }
      if (redButton.getState() == LOW || redButton.isReleased()) {
        calibrationLeftGotLonger = false;
        calibrationEnterState(CAL_MANUAL_LEFT_REWIND);
        return true;
      }
    }

    tickCalibrationBlink(0, 0, 255, calibrationPromptBlinkMs);
    return true;

  case CAL_MANUAL_LEFT_REWIND:
    if (millis() - calibrationStateStartedMs >= calibrationMotorRunMs) {
      driveMotors(0, true);
      calibrationEnterState(CAL_MANUAL_SAVE);
    }
    return true;

  case CAL_MANUAL_SUCCESS_BLINK:
    if (tickCalibrationBlink(0, 255, 0, calibrationSuccessBlinkMs)) {
      calibrationSuccessBlinkToggles++;
    }
    if (calibrationSuccessBlinkToggles >= calibrationSuccessBlinkCount * 2) {
      calibrationState = CAL_IDLE;
      restart(false);
    }
    return true;

  default:
    calibrationState = CAL_IDLE;
    return false;
  }
}

#pragma endregion CALIBRATION
