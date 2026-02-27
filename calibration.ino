#pragma region CALIBRATION

enum CalibrationState {
  CAL_IDLE = 0,
  CAL_AUTO_INIT,
  CAL_AUTO_RUNNING,
  CAL_AUTO_HOMING,
  CAL_AUTO_TIMEOUT_ERROR,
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
float autoCalibrationStartLeft = 0.0;
float autoCalibrationStartRight = 0.0;

void calibrationSetAllPixels(uint8_t r, uint8_t g, uint8_t b) {
  pixels.clear();
  for (uint8_t i = 0; i < pixels.numPixels(); i++) {
    pixels.setPixelColor(i, pixels.Color(r, g, b));
  }
  pixels.show();
}

void calibrationEnterState(uint8_t nextState) {
  calibrationState = (CalibrationState)nextState;
  calibrationStateStartedMs = millis();

  switch (calibrationState) {
  case CAL_AUTO_INIT:
    updateStringLength();
    autoCalibrationStartLeft = Plotter.currentLengths[0];
    autoCalibrationStartRight = Plotter.currentLengths[1];
    myPen.write(Pen.penUp);
    driveMotors(drawSpeed, true);
    driveMotors(drawSpeed, false);
    calibrationNextBlinkMs = 0;
    calibrationEnterState(CAL_AUTO_RUNNING);
    break;

  case CAL_AUTO_HOMING:
    Plotter.nextLengths[0] = Plotter.initStringLengths[0];
    Plotter.nextLengths[1] = Plotter.initStringLengths[1];
    break;

  case CAL_MANUAL_WAIT_START:
    driveMotors(0, true);
    driveMotors(0, false);
    UI.paused = false;
    UI.pWasPressed = false;
    if (!myPen.attached()) myPen.attach(SERVOPIN);
    myPen.write(Pen.penUp);
    calibrationLightsOn = false;
    calibrationNextBlinkMs = 0;
    break;

  case CAL_MANUAL_PREMOVE_DELAY:
    break;

  case CAL_MANUAL_RIGHT_PLAYOUT:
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
    driveMotors(0, true);
    driveMotors(0, false);
    flipRightMotor = !calibrationRightGotLonger;
    flipLeftMotor = !calibrationLeftGotLonger;
    saveCalibrationToEEPROM();
    calibrated = true;
    calibrationSuccessBlinkToggles = 0;
    calibrationLightsOn = false;
    calibrationNextBlinkMs = 0;
    calibrationEnterState(CAL_MANUAL_SUCCESS_BLINK);
    break;

  case CAL_AUTO_TIMEOUT_ERROR:
  case CAL_MANUAL_SUCCESS_BLINK:
  case CAL_IDLE:
  default:
    break;
  }
}

void loadCalibrationFromEEPROM() {
  if (EEPROM.read(EEPROM_ADDR_MAGIC) != EEPROM_MAGIC_BYTE_A ||
      EEPROM.read(EEPROM_ADDR_MAGIC2) != EEPROM_MAGIC_BYTE_B) {
    calibrated = false;
    return;
  }

  uint8_t rawFlipR = EEPROM.read(EEPROM_ADDR_FLIP_R);
  uint8_t rawFlipL = EEPROM.read(EEPROM_ADDR_FLIP_L);
  if ((rawFlipR > 1) || (rawFlipL > 1)) {
    calibrated = false;
    return;
  }

  flipRightMotor = (rawFlipR == 1);
  flipLeftMotor = (rawFlipL == 1);
  calibrated = true;
  calibrationState = CAL_IDLE;
}

void saveCalibrationToEEPROM() {
  EEPROM.update(EEPROM_ADDR_MAGIC, EEPROM_MAGIC_BYTE_A);
  EEPROM.update(EEPROM_ADDR_FLIP_R, flipRightMotor ? 1 : 0);
  EEPROM.update(EEPROM_ADDR_FLIP_L, flipLeftMotor ? 1 : 0);
  EEPROM.update(EEPROM_ADDR_MAGIC2, EEPROM_MAGIC_BYTE_B);
}

void beginManualCalibration() {
  if (calibrationState != CAL_IDLE) return;
  calibrated = false;
  calibrationEnterState(CAL_MANUAL_WAIT_START);
}

bool calibrationIsBusy() {
  return calibrationState != CAL_IDLE;
}

bool calibrationTick() {
  if ((calibrationState == CAL_IDLE) && !calibrated) {
    calibrationEnterState(CAL_AUTO_INIT);
    return true;
  }

  switch (calibrationState) {
  case CAL_IDLE:
    return false;

  case CAL_AUTO_RUNNING: {
    if (millis() - calibrationStateStartedMs > (uint32_t)calibrationTimeoutMs) {
      driveMotors(0, true);
      driveMotors(0, false);
      calibrationEnterState(CAL_AUTO_TIMEOUT_ERROR);
      return true;
    }

    if (millis() > calibrationNextBlinkMs) {
      calibrationNextBlinkMs = millis() + 80;
      uint8_t ledPos = (millis() / 80) % pixels.numPixels();
      pixels.clear();
      pixels.setPixelColor(ledPos, pixels.Color(255, 100, 0));
      pixels.show();
    }

    updateStringLength();
    if ((abs(Plotter.currentLengths[0] - autoCalibrationStartLeft)  < calibrationLengthMm) ||
        (abs(Plotter.currentLengths[1] - autoCalibrationStartRight) < calibrationLengthMm)) {
      return true;
    }

    driveMotors(0, true);
    driveMotors(0, false);
    flipLeftMotor = (Plotter.currentLengths[0] - autoCalibrationStartLeft < 0);
    flipRightMotor = (Plotter.currentLengths[1] - autoCalibrationStartRight < 0);
    calibrated = true;
    calibrationEnterState(CAL_AUTO_HOMING);
    return true;
  }

  case CAL_AUTO_HOMING:
    if (pollBlockingControls()) {
      driveMotors(0, true);
      driveMotors(0, false);
      calibrationState = CAL_IDLE;
      restart(true);
      return true;
    }
    if (moveBot()) return true;

    driveMotors(0, true);
    driveMotors(0, false);
    pixels.clear();
    pixels.show();
    calibrationState = CAL_IDLE;
    return true;

  case CAL_AUTO_TIMEOUT_ERROR: {
    redButton.loop();
    if (redButton.isPressed()) UI.sWasPressed = true;
    if (redButton.isReleased() && UI.sWasPressed) {
      UI.sWasPressed = false;
      calibrationState = CAL_IDLE;
      restart(true);
      return true;
    }

    uint8_t brightness = 128 + 127 * sin(millis() / 300.0);
    pixels.clear();
    for (uint8_t i = 0; i < pixels.numPixels(); i++) {
      pixels.setPixelColor(i, pixels.Color(brightness, brightness / 3, 0));
    }
    pixels.show();
    return true;
  }

  case CAL_MANUAL_WAIT_START:
    redButton.loop();
    greenButton.loop();
    if (greenButton.isReleased()) {
      calibrationEnterState(CAL_MANUAL_PREMOVE_DELAY);
      return true;
    }

    if (millis() >= calibrationNextBlinkMs) {
      calibrationNextBlinkMs = millis() + calibrationStartBlinkMs;
      calibrationLightsOn = !calibrationLightsOn;
      if (calibrationLightsOn) calibrationSetAllPixels(255, 100, 0);
      else {
        pixels.clear();
        pixels.show();
      }
    }
    return true;

  case CAL_MANUAL_PREMOVE_DELAY:
    if (millis() - calibrationStateStartedMs >= calibrationPreMoveDelayMs) {
      calibrationEnterState(CAL_MANUAL_RIGHT_PLAYOUT);
    }
    return true;

  case CAL_MANUAL_RIGHT_PLAYOUT:
    if (millis() - calibrationStateStartedMs >= calibrationMotorRunMs) {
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

    if (millis() >= calibrationNextBlinkMs) {
      calibrationNextBlinkMs = millis() + calibrationPromptBlinkMs;
      calibrationLightsOn = !calibrationLightsOn;
      if (calibrationLightsOn) calibrationSetAllPixels(0, 0, 255);
      else {
        pixels.clear();
        pixels.show();
      }
    }
    return true;

  case CAL_MANUAL_RIGHT_REWIND:
    if (millis() - calibrationStateStartedMs >= calibrationMotorRunMs) {
      driveMotors(0, false);
      calibrationEnterState(CAL_MANUAL_LEFT_PLAYOUT);
    }
    return true;

  case CAL_MANUAL_LEFT_PLAYOUT:
    if (millis() - calibrationStateStartedMs >= calibrationMotorRunMs) {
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

    if (millis() >= calibrationNextBlinkMs) {
      calibrationNextBlinkMs = millis() + calibrationPromptBlinkMs;
      calibrationLightsOn = !calibrationLightsOn;
      if (calibrationLightsOn) calibrationSetAllPixels(0, 0, 255);
      else {
        pixels.clear();
        pixels.show();
      }
    }
    return true;

  case CAL_MANUAL_LEFT_REWIND:
    if (millis() - calibrationStateStartedMs >= calibrationMotorRunMs) {
      driveMotors(0, true);
      calibrationEnterState(CAL_MANUAL_SAVE);
    }
    return true;

  case CAL_MANUAL_SAVE:
    return true;

  case CAL_MANUAL_SUCCESS_BLINK:
    if (millis() >= calibrationNextBlinkMs) {
      calibrationNextBlinkMs = millis() + calibrationSuccessBlinkMs;
      calibrationLightsOn = !calibrationLightsOn;
      calibrationSuccessBlinkToggles++;
      if (calibrationLightsOn) calibrationSetAllPixels(0, 255, 0);
      else {
        pixels.clear();
        pixels.show();
      }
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
