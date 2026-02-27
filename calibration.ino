#pragma region CALIBRATION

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
  calibrating = false;
}

void saveCalibrationToEEPROM() {
  EEPROM.update(EEPROM_ADDR_MAGIC, EEPROM_MAGIC_BYTE_A);
  EEPROM.update(EEPROM_ADDR_FLIP_R, flipRightMotor ? 1 : 0);
  EEPROM.update(EEPROM_ADDR_FLIP_L, flipLeftMotor ? 1 : 0);
  EEPROM.update(EEPROM_ADDR_MAGIC2, EEPROM_MAGIC_BYTE_B);
}

bool waitForYesNo() {
  // Flush stale events (especially the red-button release from long hold).
  redButton.loop();
  greenButton.loop();
  delay(50);
  redButton.loop();
  greenButton.loop();

  bool lightsOn = false;
  uint32_t nextBlink = 0;
  while (true) {
    redButton.loop();
    greenButton.loop();

    if (greenButton.isReleased()) return true;
    if (redButton.isReleased()) return false;

    if (millis() >= nextBlink) {
      nextBlink = millis() + calibrationPromptBlinkMs;
      lightsOn = !lightsOn;
      pixels.clear();
      if (lightsOn) {
        for (uint8_t i = 0; i < pixels.numPixels(); i++) {
          pixels.setPixelColor(i, pixels.Color(0, 0, 255));
        }
      }
      pixels.show();
    }
  }
}

void runMotorCalibration() {
  driveMotors(0, true);
  driveMotors(0, false);
  calibrating = false;
  UI.paused = false;
  UI.pWasPressed = false;
  if (!myPen.attached()) myPen.attach(SERVOPIN);
  myPen.write(Pen.penUp);

  bool lightsOn = false;
  uint32_t nextBlink = 0;
  while (true) {
    redButton.loop();
    greenButton.loop();
    if (greenButton.isReleased()) break;

    if (millis() >= nextBlink) {
      nextBlink = millis() + calibrationStartBlinkMs;
      lightsOn = !lightsOn;
      pixels.clear();
      if (lightsOn) {
        for (uint8_t i = 0; i < pixels.numPixels(); i++) {
          pixels.setPixelColor(i, pixels.Color(255, 100, 0));
        }
      }
      pixels.show();
    }
  }

  delay(calibrationPreMoveDelayMs);

  // Right motor: play out, ask, rewind.
  driveMotors(calibrationMotorPwm, false);
  delay(calibrationMotorRunMs);
  driveMotors(0, false);
  bool rightGotLonger = waitForYesNo();
  flipRightMotor = !rightGotLonger;
  driveMotors(-calibrationMotorPwm, false);
  delay(calibrationMotorRunMs);
  driveMotors(0, false);

  // Left motor: play out, ask, rewind.
  driveMotors(calibrationMotorPwm, true);
  delay(calibrationMotorRunMs);
  driveMotors(0, true);
  bool leftGotLonger = waitForYesNo();
  flipLeftMotor = !leftGotLonger;
  driveMotors(-calibrationMotorPwm, true);
  delay(calibrationMotorRunMs);
  driveMotors(0, true);

  saveCalibrationToEEPROM();
  calibrated = true;

  for (uint8_t n = 0; n < calibrationSuccessBlinkCount; n++) {
    pixels.clear();
    for (uint8_t i = 0; i < pixels.numPixels(); i++) {
      pixels.setPixelColor(i, pixels.Color(0, 255, 0));
    }
    pixels.show();
    delay(calibrationSuccessBlinkMs);
    pixels.clear();
    pixels.show();
    delay(calibrationSuccessBlinkMs);
  }

  restart(true);
}

#pragma endregion CALIBRATION
