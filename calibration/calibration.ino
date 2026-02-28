#include <Wire.h>
#include <AS5600.h>
#include <Adafruit_NeoPixel.h>
#include <ezButton.h>
#include <EEPROM.h>

#define TCAADDR 0x70
#define LEDPIN 10
#define L_M_DIR 2
#define L_M_PWM 3
#define R_M_DIR 4
#define R_M_PWM 5
#define PAUSEPIN 15
#define CURSORPIN 16

#define EEPROM_MAGIC_BYTE_A 0xCA
#define EEPROM_MAGIC_BYTE_B 0x53
#define EEPROM_ADDR_MAGIC 0
#define EEPROM_ADDR_FLIP_R 1
#define EEPROM_ADDR_FLIP_L 2
#define EEPROM_ADDR_MAGIC2 3
#define EEPROM_ADDR_FLIP_ENC_R 4
#define EEPROM_ADDR_FLIP_ENC_L 5

static const uint8_t calibrationMotorPwm = 180;
static const uint16_t calibrationMotorRunMs = 1000;
static const uint16_t calibrationPreMoveDelayMs = 500;
static const uint16_t calibrationPromptBlinkMs = 700;
static const uint16_t calibrationStartBlinkMs = 250;
static const uint16_t calibrationVerifyRunMs = 500;
static const uint16_t calibrationMinEncoderDeltaCounts = 20;
static const uint8_t calibrationSuccessBlinkCount = 5;
static const float rollerDiamMm = 12.5;

enum CalibrationState {
  CAL_WAIT_START = 0,
  CAL_PREMOVE_DELAY,
  CAL_RIGHT_PLAYOUT,
  CAL_RIGHT_PROMPT,
  CAL_RIGHT_REWIND,
  CAL_LEFT_PLAYOUT,
  CAL_LEFT_PROMPT,
  CAL_LEFT_REWIND,
  CAL_SAVE,
  CAL_SUCCESS,
  CAL_FAIL
};

CalibrationState state = CAL_WAIT_START;
uint32_t stateStartedMs = 0;
uint32_t nextBlinkMs = 0;
bool lightsOn = false;

bool rightGotLonger = false;
bool leftGotLonger = false;
int32_t rightStartCounts = 0;
int32_t leftStartCounts = 0;
int32_t rightDeltaCounts = 0;
int32_t leftDeltaCounts = 0;

bool flipRightMotor = false;
bool flipLeftMotor = false;
bool flipRightEncoder = false;
bool flipLeftEncoder = false;

ezButton redButton(CURSORPIN, 20);
ezButton greenButton(PAUSEPIN, 20);
Adafruit_NeoPixel pixels(10, LEDPIN, NEO_GRB + NEO_KHZ800);
AS5600 encL;
AS5600 encR;

void tcaselect(uint8_t i) {
  if (i > 7) return;
  Wire.beginTransmission(TCAADDR);
  Wire.write(1 << i);
  Wire.endTransmission();
}

void driveMotor(int speed, bool left) {
  if (left) {
    digitalWrite(L_M_DIR, speed < 0 ? HIGH : LOW);
    analogWrite(L_M_PWM, abs(speed));
  } else {
    digitalWrite(R_M_DIR, speed < 0 ? HIGH : LOW);
    analogWrite(R_M_PWM, abs(speed));
  }
}

void stopAllMotors() {
  driveMotor(0, true);
  driveMotor(0, false);
}

void clearPixels() {
  pixels.clear();
  pixels.show();
}

void showAllPixels(uint8_t r, uint8_t g, uint8_t b) {
  pixels.clear();
  for (uint8_t i = 0; i < pixels.numPixels(); i++) {
    pixels.setPixelColor(i, pixels.Color(r, g, b));
  }
  pixels.show();
}

bool tickBlink(uint8_t r, uint8_t g, uint8_t b, uint16_t intervalMs) {
  if (millis() < nextBlinkMs) return false;
  nextBlinkMs = millis() + intervalMs;
  lightsOn = !lightsOn;
  if (lightsOn) showAllPixels(r, g, b);
  else clearPixels();
  return true;
}

float lengthFromCounts(int32_t counts, bool flip) {
  float delta = counts / 4096.0 * rollerDiamMm * PI;
  return flip ? -delta : delta;
}

void saveCalibration() {
  EEPROM.update(EEPROM_ADDR_MAGIC, EEPROM_MAGIC_BYTE_A);
  EEPROM.update(EEPROM_ADDR_FLIP_R, flipRightMotor ? 1 : 0);
  EEPROM.update(EEPROM_ADDR_FLIP_L, flipLeftMotor ? 1 : 0);
  EEPROM.update(EEPROM_ADDR_FLIP_ENC_R, flipRightEncoder ? 1 : 0);
  EEPROM.update(EEPROM_ADDR_FLIP_ENC_L, flipLeftEncoder ? 1 : 0);
  EEPROM.update(EEPROM_ADDR_MAGIC2, EEPROM_MAGIC_BYTE_B);
}

void enterState(CalibrationState next) {
  state = next;
  stateStartedMs = millis();

  switch (state) {
    case CAL_WAIT_START:
      stopAllMotors();
      clearPixels();
      break;

    case CAL_RIGHT_PLAYOUT:
      tcaselect(1);
      rightStartCounts = encR.getCumulativePosition();
      driveMotor(calibrationMotorPwm, false);
      break;

    case CAL_RIGHT_PROMPT:
      driveMotor(0, false);
      nextBlinkMs = 0;
      lightsOn = false;
      break;

    case CAL_RIGHT_REWIND:
      driveMotor(-calibrationMotorPwm, false);
      break;

    case CAL_LEFT_PLAYOUT:
      tcaselect(0);
      leftStartCounts = encL.getCumulativePosition();
      driveMotor(calibrationMotorPwm, true);
      break;

    case CAL_LEFT_PROMPT:
      driveMotor(0, true);
      nextBlinkMs = 0;
      lightsOn = false;
      break;

    case CAL_LEFT_REWIND:
      driveMotor(-calibrationMotorPwm, true);
      break;

    case CAL_SAVE:
      stopAllMotors();
      flipRightMotor = !rightGotLonger;
      flipLeftMotor = !leftGotLonger;
      break;

    case CAL_SUCCESS:
    case CAL_FAIL:
      stopAllMotors();
      nextBlinkMs = 0;
      lightsOn = false;
      break;

    default:
      break;
  }
}

bool runPostVerify() {
  int leftCmd = flipLeftMotor ? -calibrationMotorPwm : calibrationMotorPwm;
  int rightCmd = flipRightMotor ? -calibrationMotorPwm : calibrationMotorPwm;

  tcaselect(0);
  int32_t leftStart = encL.getCumulativePosition();
  tcaselect(1);
  int32_t rightStart = encR.getCumulativePosition();

  driveMotor(leftCmd, true);
  driveMotor(rightCmd, false);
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
  int32_t absLeft = leftDelta < 0 ? -leftDelta : leftDelta;
  int32_t absRight = rightDelta < 0 ? -rightDelta : rightDelta;
  if (absLeft < calibrationMinEncoderDeltaCounts || absRight < calibrationMinEncoderDeltaCounts) {
    return false;
  }

  flipLeftEncoder = (leftDelta < 0);
  flipRightEncoder = (rightDelta < 0);

  float leftStartLen = lengthFromCounts(leftStart, flipLeftEncoder);
  float leftEndLen = lengthFromCounts(leftEnd, flipLeftEncoder);
  float rightStartLen = lengthFromCounts(rightStart, flipRightEncoder);
  float rightEndLen = lengthFromCounts(rightEnd, flipRightEncoder);
  return (leftEndLen > leftStartLen) && (rightEndLen > rightStartLen);
}

void setup() {
  pinMode(L_M_DIR, OUTPUT);
  pinMode(L_M_PWM, OUTPUT);
  pinMode(R_M_DIR, OUTPUT);
  pinMode(R_M_PWM, OUTPUT);
  pinMode(PAUSEPIN, INPUT_PULLUP);
  pinMode(CURSORPIN, INPUT_PULLUP);

  Wire.begin();
  pixels.begin();
  pixels.setBrightness(255);

  redButton.setDebounceTime(25);
  greenButton.setDebounceTime(25);

  tcaselect(0);
  encL.begin();
  delay(50);
  encL.setDirection(AS5600_CLOCK_WISE);

  tcaselect(1);
  encR.begin();
  delay(50);
  encR.setDirection(AS5600_CLOCK_WISE);

  stopAllMotors();
  enterState(CAL_WAIT_START);
}

void loop() {
  redButton.loop();
  greenButton.loop();

  switch (state) {
    case CAL_WAIT_START:
      // Green starts calibration.
      if (greenButton.getState() == LOW || greenButton.isReleased()) {
        enterState(CAL_PREMOVE_DELAY);
        return;
      }
      tickBlink(255, 100, 0, calibrationStartBlinkMs);
      return;

    case CAL_PREMOVE_DELAY:
      if (millis() - stateStartedMs >= calibrationPreMoveDelayMs) {
        enterState(CAL_RIGHT_PLAYOUT);
      }
      return;

    case CAL_RIGHT_PLAYOUT:
      if (millis() - stateStartedMs >= calibrationMotorRunMs) {
        tcaselect(1);
        rightDeltaCounts = encR.getCumulativePosition() - rightStartCounts;
        enterState(CAL_RIGHT_PROMPT);
      }
      return;

    case CAL_RIGHT_PROMPT:
      if (greenButton.getState() == LOW || greenButton.isReleased()) {
        rightGotLonger = true;
        enterState(CAL_RIGHT_REWIND);
        return;
      }
      if (redButton.getState() == LOW || redButton.isReleased()) {
        rightGotLonger = false;
        enterState(CAL_RIGHT_REWIND);
        return;
      }
      tickBlink(0, 0, 255, calibrationPromptBlinkMs);
      return;

    case CAL_RIGHT_REWIND:
      if (millis() - stateStartedMs >= calibrationMotorRunMs) {
        driveMotor(0, false);
        enterState(CAL_LEFT_PLAYOUT);
      }
      return;

    case CAL_LEFT_PLAYOUT:
      if (millis() - stateStartedMs >= calibrationMotorRunMs) {
        tcaselect(0);
        leftDeltaCounts = encL.getCumulativePosition() - leftStartCounts;
        enterState(CAL_LEFT_PROMPT);
      }
      return;

    case CAL_LEFT_PROMPT:
      if (greenButton.getState() == LOW || greenButton.isReleased()) {
        leftGotLonger = true;
        enterState(CAL_LEFT_REWIND);
        return;
      }
      if (redButton.getState() == LOW || redButton.isReleased()) {
        leftGotLonger = false;
        enterState(CAL_LEFT_REWIND);
        return;
      }
      tickBlink(0, 0, 255, calibrationPromptBlinkMs);
      return;

    case CAL_LEFT_REWIND:
      if (millis() - stateStartedMs >= calibrationMotorRunMs) {
        driveMotor(0, true);
        enterState(CAL_SAVE);
      }
      return;

    case CAL_SAVE: {
      int32_t absRight = rightDeltaCounts < 0 ? -rightDeltaCounts : rightDeltaCounts;
      int32_t absLeft = leftDeltaCounts < 0 ? -leftDeltaCounts : leftDeltaCounts;
      if (absRight < calibrationMinEncoderDeltaCounts || absLeft < calibrationMinEncoderDeltaCounts) {
        enterState(CAL_FAIL);
        return;
      }

      // Seed from per-motor prompt responses.
      flipRightEncoder = (rightGotLonger != (rightDeltaCounts > 0));
      flipLeftEncoder = (leftGotLonger != (leftDeltaCounts > 0));

      if (!runPostVerify()) {
        enterState(CAL_FAIL);
        return;
      }

      saveCalibration();
      enterState(CAL_SUCCESS);
      return;
    }

    case CAL_SUCCESS:
      if (tickBlink(0, 255, 0, 200) && (millis() - stateStartedMs > calibrationSuccessBlinkCount * 400UL)) {
        showAllPixels(0, 255, 0);
      }
      return;

    case CAL_FAIL:
      tickBlink(255, 0, 0, 200);
      return;

    default:
      enterState(CAL_WAIT_START);
      return;
  }
}
