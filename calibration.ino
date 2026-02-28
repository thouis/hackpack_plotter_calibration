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
int32_t calibrationRightDeltaCounts = 0;
int32_t calibrationLeftDeltaCounts = 0;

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
    encR.resetCumulativePosition();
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
    encL.resetCumulativePosition();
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
      restart(true);
      break;
    }
    flipRightEncoder = (calibrationRightGotLonger != (calibrationRightDeltaCounts > 0));
    flipLeftEncoder = (calibrationLeftGotLonger != (calibrationLeftDeltaCounts > 0));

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
    if (greenButton.isReleased()) {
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
      calibrationRightDeltaCounts = encR.getCumulativePosition();
      calibrationEnterState(CAL_MANUAL_RIGHT_PROMPT);
    }
    return true;

  case CAL_MANUAL_RIGHT_PROMPT:
    redButton.loop();
    greenButton.loop();
    if (millis() >= calibrationPromptReadyMs) {
      if (greenButton.isReleased()) {
        calibrationRightGotLonger = true;
        calibrationEnterState(CAL_MANUAL_RIGHT_REWIND);
        return true;
      }
      if (redButton.isReleased()) {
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
      calibrationLeftDeltaCounts = encL.getCumulativePosition();
      calibrationEnterState(CAL_MANUAL_LEFT_PROMPT);
    }
    return true;

  case CAL_MANUAL_LEFT_PROMPT:
    redButton.loop();
    greenButton.loop();
    if (millis() >= calibrationPromptReadyMs) {
      if (greenButton.isReleased()) {
        calibrationLeftGotLonger = true;
        calibrationEnterState(CAL_MANUAL_LEFT_REWIND);
        return true;
      }
      if (redButton.isReleased()) {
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
      restart(true);
    }
    return true;

  default:
    calibrationState = CAL_IDLE;
    return false;
  }
}

#pragma endregion CALIBRATION
