/*
Serial control sketch for penplot bot.

Protocol (115200 baud, newline-terminated):
  HELP
  PING
  STATUS
  GETENC
  SETSIZE <0|1|2>
  LOADCAL
  SAVECAL
  SETFLIP <mr> <ml> <er> <el>        (0/1 each)
  PEN <UP|DOWN|angle>
  GOTO <xNorm> <yNorm> [U|D] [WAIT]  (x unbounded, y in -4000..10000)
  HOME [WAIT]
  STOP
  MOTOR <L|R> <speed>                (-255..255 continuous)
  JOGMS <L|R> <speed> <ms>
  JOGDELTA <L|R> <speed> <counts>

Notes:
- GOTO/HOME default to non-blocking; append WAIT to block until complete.
- Calibration flags in EEPROM follow the same layout as drawing firmware.
*/

#include <Wire.h>
#include <AS5600.h>
#include <Servo.h>
#include <Adafruit_NeoPixel.h>
#include <EEPROM.h>

#define TCAADDR 0x70
#define SERVOPIN 9
#define LEDPIN 10
#define L_M_DIR 2
#define L_M_PWM 3
#define R_M_DIR 4
#define R_M_PWM 5

#define EEPROM_MAGIC_BYTE_A 0xCA
#define EEPROM_MAGIC_BYTE_B 0x53
#define EEPROM_ADDR_MAGIC 0
#define EEPROM_ADDR_FLIP_R 1
#define EEPROM_ADDR_FLIP_L 2
#define EEPROM_ADDR_MAGIC2 3
#define EEPROM_ADDR_FLIP_ENC_R 4
#define EEPROM_ADDR_FLIP_ENC_L 5

#define GOTO_Y_MIN -4000
#define GOTO_Y_MAX 10000
#define MOTION_TIMEOUT_MS 15000

#define SMALL_WIDTH 500
#define SMALL_INIT 260
#define SMALL_DRAW_SIZE 250
#define SMALL_CENTER_Y 300

#define MED_WIDTH 750
#define MED_INIT 500
#define MED_DRAW_SIZE 375
#define MED_CENTER_Y 350

#define LARGE_WIDTH 1250
#define LARGE_INIT 720
#define LARGE_DRAW_SIZE 500
#define LARGE_CENTER_Y 425

struct canvas {
  float canvasWidth;
  uint8_t setSize;
  float drawWidth;
  float drawHeight;
  float drawCenterY;
};

struct motor {
  float maxSpeed;
  float drawSpeed;
};

struct encoder {
  float rollerDiam;
  uint32_t lastUpdateTime;
};

canvas Canvas = {0, 0, 0, 0, 0};
motor Motor = {150, 113};
encoder Encoder = {12.5, 0};

float initStringLengths[2] = {0, 0};
float currentLengths[2] = {0, 0};
float nextLengths[2] = {0, 0};
bool motionActive = false;
bool motionTimedOut = false;
uint32_t motionStartMs = 0;

bool flipRightMotor = false;
bool flipLeftMotor = false;
bool flipRightEncoder = false;
bool flipLeftEncoder = true;

float epsilon = 0.3;
float epsilonScaling = 0.55;
float motorCoastDist = 3.0;
uint8_t minMotorPwm = 75;
uint8_t sampleTime = 5;

uint8_t penUpPos = 70;
uint8_t penDownPos = 0;

AS5600 encL;
AS5600 encR;
Servo myPen;
Adafruit_NeoPixel pixels(10, LEDPIN, NEO_GRB + NEO_KHZ800);

char cmdBuf[96];
uint8_t cmdLen = 0;

void tcaselect(uint8_t i) {
  if (i > 7) return;
  Wire.beginTransmission(TCAADDR);
  Wire.write(1 << i);
  Wire.endTransmission();
}

void applyCanvasPreset(uint8_t preset) {
  Canvas.setSize = preset;
  switch (preset) {
    case 0:
      Canvas.canvasWidth = SMALL_WIDTH - 80;
      Canvas.drawWidth = SMALL_DRAW_SIZE;
      Canvas.drawHeight = SMALL_DRAW_SIZE;
      Canvas.drawCenterY = SMALL_CENTER_Y;
      initStringLengths[0] = SMALL_INIT;
      initStringLengths[1] = SMALL_INIT;
      break;
    case 1:
      Canvas.canvasWidth = MED_WIDTH - 80;
      Canvas.drawWidth = MED_DRAW_SIZE;
      Canvas.drawHeight = MED_DRAW_SIZE;
      Canvas.drawCenterY = MED_CENTER_Y;
      initStringLengths[0] = MED_INIT;
      initStringLengths[1] = MED_INIT;
      break;
    default:
      Canvas.canvasWidth = LARGE_WIDTH - 80;
      Canvas.drawWidth = LARGE_DRAW_SIZE;
      Canvas.drawHeight = LARGE_DRAW_SIZE;
      Canvas.drawCenterY = LARGE_CENTER_Y;
      initStringLengths[0] = LARGE_INIT;
      initStringLengths[1] = LARGE_INIT;
      break;
  }
}

float lengthFromCounts(int32_t pos, bool flip, float initLength) {
  float delta = pos / 4096.0 * Encoder.rollerDiam * PI;
  return (flip ? -delta : delta) + initLength;
}

void updateStringLength() {
  if (millis() - Encoder.lastUpdateTime < sampleTime) return;
  Encoder.lastUpdateTime = millis();

  tcaselect(0);
  int32_t thetaL = encL.getCumulativePosition();
  currentLengths[0] = lengthFromCounts(thetaL, flipLeftEncoder, initStringLengths[0]);

  tcaselect(1);
  int32_t thetaR = encR.getCumulativePosition();
  currentLengths[1] = lengthFromCounts(thetaR, flipRightEncoder, initStringLengths[1]);
}

void XYToLengths(float x, float y, float *L) {
  L[0] = sqrt(pow(x, 2.0) + pow(y, 2.0));
  L[1] = sqrt(pow((Canvas.canvasWidth - x), 2.0) + pow(y, 2.0));
}

void driveMotorRaw(int speed, bool left) {
  if (left) {
    digitalWrite(L_M_DIR, speed < 0 ? HIGH : LOW);
    analogWrite(L_M_PWM, abs(speed));
  } else {
    digitalWrite(R_M_DIR, speed < 0 ? HIGH : LOW);
    analogWrite(R_M_PWM, abs(speed));
  }
}

void driveMotorsCommanded(int speed, bool left) {
  int s = speed;
  if (left && flipLeftMotor) s = -s;
  if (!left && flipRightMotor) s = -s;
  driveMotorRaw(s, left);
}

void stopAllMotors() {
  driveMotorRaw(0, true);
  driveMotorRaw(0, false);
}

void setAllPixels(uint8_t r, uint8_t g, uint8_t b) {
  for (uint8_t i = 0; i < pixels.numPixels(); i++) {
    pixels.setPixelColor(i, pixels.Color(r, g, b));
  }
  pixels.show();
}

void getSpeeds(float toLengthLeft, float toLengthRight, int *nextSpeeds) {
  float errL = toLengthLeft - currentLengths[0];
  float errR = toLengthRight - currentLengths[1];
  float speedL, speedR;

  if (abs(errL) < epsilon) {
    float scale = max(abs(errL) / epsilon, epsilonScaling);
    speedL = Motor.drawSpeed * scale * (errL >= 0 ? 1 : -1);
  } else if (abs(errL) < motorCoastDist) {
    speedL = errL >= 0 ? Motor.drawSpeed : -Motor.drawSpeed;
  } else {
    speedL = errL >= 0 ? Motor.maxSpeed : -Motor.maxSpeed;
  }

  if (abs(errR) < epsilon) {
    float scale = max(abs(errR) / epsilon, epsilonScaling);
    speedR = Motor.drawSpeed * scale * (errR >= 0 ? 1 : -1);
  } else if (abs(errR) < motorCoastDist) {
    speedR = errR >= 0 ? Motor.drawSpeed : -Motor.drawSpeed;
  } else {
    speedR = errR >= 0 ? Motor.maxSpeed : -Motor.maxSpeed;
  }

  if (abs(errL) >= epsilon && abs(speedL) < minMotorPwm) {
    speedL = (speedL >= 0) ? minMotorPwm : -minMotorPwm;
  }
  if (abs(errR) >= epsilon && abs(speedR) < minMotorPwm) {
    speedR = (speedR >= 0) ? minMotorPwm : -minMotorPwm;
  }

  nextSpeeds[0] = (int)speedL;
  nextSpeeds[1] = (int)speedR;
}

bool tickMotion() {
  if (!motionActive) return false;

  if ((uint32_t)(millis() - motionStartMs) > MOTION_TIMEOUT_MS) {
    stopAllMotors();
    motionActive = false;
    motionTimedOut = true;
    return false;
  }

  int nextSpeeds[2];
  updateStringLength();
  getSpeeds(nextLengths[0], nextLengths[1], nextSpeeds);

  driveMotorsCommanded(nextSpeeds[0], true);
  driveMotorsCommanded(nextSpeeds[1], false);

  bool posLReached = (abs(currentLengths[0] - nextLengths[0]) < epsilon);
  bool posRReached = (abs(currentLengths[1] - nextLengths[1]) < epsilon);
  if (posLReached && posRReached) {
    stopAllMotors();
    motionActive = false;
    return false;
  }
  return true;
}

bool waitForMotion(uint32_t timeoutMs) {
  uint32_t start = millis();
  while (motionActive) {
    tickMotion();
    if (millis() - start > timeoutMs) {
      stopAllMotors();
      motionActive = false;
      motionTimedOut = true;
      return false;
    }
  }
  return !motionTimedOut;
}

bool loadCalibrationFromEEPROM() {
  if (EEPROM.read(EEPROM_ADDR_MAGIC) != EEPROM_MAGIC_BYTE_A ||
      EEPROM.read(EEPROM_ADDR_MAGIC2) != EEPROM_MAGIC_BYTE_B) {
    return false;
  }
  uint8_t rawFlipR = EEPROM.read(EEPROM_ADDR_FLIP_R);
  uint8_t rawFlipL = EEPROM.read(EEPROM_ADDR_FLIP_L);
  uint8_t rawFlipEncR = EEPROM.read(EEPROM_ADDR_FLIP_ENC_R);
  uint8_t rawFlipEncL = EEPROM.read(EEPROM_ADDR_FLIP_ENC_L);
  if ((rawFlipR > 1) || (rawFlipL > 1) || (rawFlipEncR > 1) || (rawFlipEncL > 1)) {
    return false;
  }
  flipRightMotor = (rawFlipR == 1);
  flipLeftMotor = (rawFlipL == 1);
  flipRightEncoder = (rawFlipEncR == 1);
  flipLeftEncoder = (rawFlipEncL == 1);
  return true;
}

void saveCalibrationToEEPROM() {
  EEPROM.update(EEPROM_ADDR_MAGIC, EEPROM_MAGIC_BYTE_A);
  EEPROM.update(EEPROM_ADDR_FLIP_R, flipRightMotor ? 1 : 0);
  EEPROM.update(EEPROM_ADDR_FLIP_L, flipLeftMotor ? 1 : 0);
  EEPROM.update(EEPROM_ADDR_FLIP_ENC_R, flipRightEncoder ? 1 : 0);
  EEPROM.update(EEPROM_ADDR_FLIP_ENC_L, flipLeftEncoder ? 1 : 0);
  EEPROM.update(EEPROM_ADDR_MAGIC2, EEPROM_MAGIC_BYTE_B);
}

bool parseLong(const char *s, long *out) {
  if (!s) return false;
  char *end = nullptr;
  long v = strtol(s, &end, 10);
  if (end == s || *end != '\0') return false;
  *out = v;
  return true;
}

void printStatus() {
  updateStringLength();
  Serial.print(F("OK STATUS size="));
  Serial.print(Canvas.setSize);
  Serial.print(F(" flips="));
  Serial.print(flipRightMotor ? 1 : 0);
  Serial.print(',');
  Serial.print(flipLeftMotor ? 1 : 0);
  Serial.print(',');
  Serial.print(flipRightEncoder ? 1 : 0);
  Serial.print(',');
  Serial.print(flipLeftEncoder ? 1 : 0);
  Serial.print(F(" curL="));
  Serial.print(currentLengths[0], 3);
  Serial.print(F(" curR="));
  Serial.print(currentLengths[1], 3);
  Serial.print(F(" target="));
  Serial.print(nextLengths[0], 3);
  Serial.print(',');
  Serial.print(nextLengths[1], 3);
  Serial.print(F(" moving="));
  Serial.print(motionActive ? 1 : 0);
  Serial.print(F(" timeout="));
  Serial.println(motionTimedOut ? 1 : 0);
}

void cmdHelp() {
  Serial.println(F("INFO CMDS HELP PING STATUS GETENC SETSIZE LOADCAL SAVECAL SETFLIP PEN GOTO HOME STOP MOTOR JOGMS JOGDELTA LED LEDBLINK"));
}

void executeCommand(char *line) {
  char *tok = strtok(line, " \t\r\n");
  if (!tok) return;

  if (!strcasecmp(tok, "HELP")) {
    cmdHelp();
    return;
  }
  if (!strcasecmp(tok, "PING")) {
    Serial.println(F("OK PONG"));
    return;
  }
  if (!strcasecmp(tok, "STATUS")) {
    printStatus();
    return;
  }
  if (!strcasecmp(tok, "GETENC")) {
    tcaselect(0);
    long l = encL.getCumulativePosition();
    tcaselect(1);
    long r = encR.getCumulativePosition();
    Serial.print(F("OK ENC "));
    Serial.print(l);
    Serial.print(' ');
    Serial.println(r);
    return;
  }
  if (!strcasecmp(tok, "SETSIZE")) {
    long v;
    if (!parseLong(strtok(nullptr, " \t\r\n"), &v) || v < 0 || v > 2) {
      Serial.println(F("ERR SETSIZE"));
      return;
    }
    applyCanvasPreset((uint8_t)v);
    Serial.println(F("OK SETSIZE"));
    return;
  }
  if (!strcasecmp(tok, "LOADCAL")) {
    bool ok = loadCalibrationFromEEPROM();
    Serial.println(ok ? F("OK LOADCAL") : F("ERR LOADCAL"));
    return;
  }
  if (!strcasecmp(tok, "SAVECAL")) {
    saveCalibrationToEEPROM();
    Serial.println(F("OK SAVECAL"));
    return;
  }
  if (!strcasecmp(tok, "SETFLIP")) {
    long mr, ml, er, el;
    if (!parseLong(strtok(nullptr, " \t\r\n"), &mr) ||
        !parseLong(strtok(nullptr, " \t\r\n"), &ml) ||
        !parseLong(strtok(nullptr, " \t\r\n"), &er) ||
        !parseLong(strtok(nullptr, " \t\r\n"), &el)) {
      Serial.println(F("ERR SETFLIP"));
      return;
    }
    flipRightMotor = (mr != 0);
    flipLeftMotor = (ml != 0);
    flipRightEncoder = (er != 0);
    flipLeftEncoder = (el != 0);
    Serial.println(F("OK SETFLIP"));
    return;
  }
  if (!strcasecmp(tok, "PEN")) {
    char *arg = strtok(nullptr, " \t\r\n");
    if (!arg) {
      Serial.println(F("ERR PEN"));
      return;
    }
    if (!strcasecmp(arg, "UP")) {
      myPen.write(penUpPos);
      Serial.println(F("OK PEN UP"));
      return;
    }
    if (!strcasecmp(arg, "DOWN")) {
      myPen.write(penDownPos);
      Serial.println(F("OK PEN DOWN"));
      return;
    }
    long angle;
    if (!parseLong(arg, &angle) || angle < 0 || angle > 180) {
      Serial.println(F("ERR PEN"));
      return;
    }
    myPen.write((uint8_t)angle);
    Serial.println(F("OK PEN ANG"));
    return;
  }
  if (!strcasecmp(tok, "LED")) {
    long r, g, b;
    if (!parseLong(strtok(nullptr, " \t\r\n"), &r) ||
        !parseLong(strtok(nullptr, " \t\r\n"), &g) ||
        !parseLong(strtok(nullptr, " \t\r\n"), &b) ||
        r < 0 || r > 255 || g < 0 || g > 255 || b < 0 || b > 255) {
      Serial.println(F("ERR LED"));
      return;
    }
    setAllPixels((uint8_t)r, (uint8_t)g, (uint8_t)b);
    Serial.println(F("OK LED"));
    return;
  }
  if (!strcasecmp(tok, "LEDBLINK")) {
    long r, g, b, ms;
    if (!parseLong(strtok(nullptr, " \t\r\n"), &r) ||
        !parseLong(strtok(nullptr, " \t\r\n"), &g) ||
        !parseLong(strtok(nullptr, " \t\r\n"), &b) ||
        !parseLong(strtok(nullptr, " \t\r\n"), &ms) ||
        r < 0 || r > 255 || g < 0 || g > 255 || b < 0 || b > 255 ||
        ms < 1 || ms > 10000) {
      Serial.println(F("ERR LEDBLINK"));
      return;
    }
    setAllPixels((uint8_t)r, (uint8_t)g, (uint8_t)b);
    delay((uint16_t)ms);
    setAllPixels(0, 0, 0);
    Serial.println(F("OK LEDBLINK"));
    return;
  }
  if (!strcasecmp(tok, "STOP")) {
    motionActive = false;
    motionTimedOut = false;
    stopAllMotors();
    Serial.println(F("OK STOP"));
    return;
  }
  if (!strcasecmp(tok, "MOTOR")) {
    char *side = strtok(nullptr, " \t\r\n");
    long speed;
    if (!side || !parseLong(strtok(nullptr, " \t\r\n"), &speed) || speed < -255 || speed > 255) {
      Serial.println(F("ERR MOTOR"));
      return;
    }
    if (!strcasecmp(side, "L")) {
      driveMotorsCommanded((int)speed, true);
      Serial.println(F("OK MOTOR L"));
      return;
    }
    if (!strcasecmp(side, "R")) {
      driveMotorsCommanded((int)speed, false);
      Serial.println(F("OK MOTOR R"));
      return;
    }
    Serial.println(F("ERR MOTOR"));
    return;
  }
  if (!strcasecmp(tok, "JOGMS")) {
    char *side = strtok(nullptr, " \t\r\n");
    long speed, ms;
    if (!side || !parseLong(strtok(nullptr, " \t\r\n"), &speed) ||
        !parseLong(strtok(nullptr, " \t\r\n"), &ms) ||
        speed < -255 || speed > 255 || ms < 1 || ms > 60000) {
      Serial.println(F("ERR JOGMS"));
      return;
    }
    bool left = !strcasecmp(side, "L");
    bool right = !strcasecmp(side, "R");
    if (!left && !right) {
      Serial.println(F("ERR JOGMS"));
      return;
    }
    driveMotorsCommanded((int)speed, left);
    uint32_t until = millis() + (uint32_t)ms;
    while ((int32_t)(millis() - until) < 0) {
      updateStringLength();
    }
    driveMotorRaw(0, left);
    Serial.println(F("OK JOGMS"));
    return;
  }
  if (!strcasecmp(tok, "JOGDELTA")) {
    char *side = strtok(nullptr, " \t\r\n");
    long speed, counts;
    if (!side || !parseLong(strtok(nullptr, " \t\r\n"), &speed) ||
        !parseLong(strtok(nullptr, " \t\r\n"), &counts) ||
        speed < -255 || speed > 255 || counts < 1 || counts > 200000) {
      Serial.println(F("ERR JOGDELTA"));
      return;
    }
    bool left = !strcasecmp(side, "L");
    bool right = !strcasecmp(side, "R");
    if (!left && !right) {
      Serial.println(F("ERR JOGDELTA"));
      return;
    }

    int32_t start = 0;
    if (left) {
      tcaselect(0);
      start = encL.getCumulativePosition();
    } else {
      tcaselect(1);
      start = encR.getCumulativePosition();
    }

    driveMotorsCommanded((int)speed, left);
    uint32_t timeoutAt = millis() + 120000;
    while (true) {
      int32_t now;
      if (left) {
        tcaselect(0);
        now = encL.getCumulativePosition();
      } else {
        tcaselect(1);
        now = encR.getCumulativePosition();
      }
      int32_t delta = now - start;
      if (delta < 0) delta = -delta;
      if (delta >= counts) break;
      if ((int32_t)(millis() - timeoutAt) >= 0) {
        driveMotorRaw(0, left);
        Serial.println(F("ERR JOGDELTA TIMEOUT"));
        return;
      }
    }
    driveMotorRaw(0, left);
    Serial.println(F("OK JOGDELTA"));
    return;
  }
  if (!strcasecmp(tok, "GOTO")) {
    long xNorm, yNorm;
    if (!parseLong(strtok(nullptr, " \t\r\n"), &xNorm) ||
        !parseLong(strtok(nullptr, " \t\r\n"), &yNorm) ||
        yNorm < GOTO_Y_MIN || yNorm > GOTO_Y_MAX) {
      Serial.println(F("ERR GOTO"));
      return;
    }

    bool penDown = false;
    bool wait = false;
    char *opt;
    while ((opt = strtok(nullptr, " \t\r\n")) != nullptr) {
      if (!strcasecmp(opt, "D")) penDown = true;
      else if (!strcasecmp(opt, "U")) penDown = false;
      else if (!strcasecmp(opt, "WAIT")) wait = true;
      else {
        Serial.println(F("ERR GOTO"));
        return;
      }
    }

    myPen.write(penDown ? penDownPos : penUpPos);
    float xMm = (xNorm / 10000.0) * Canvas.drawWidth + (Canvas.canvasWidth * 0.5 - Canvas.drawWidth * 0.5);
    float yMm = (yNorm / 10000.0) * Canvas.drawHeight + (Canvas.drawCenterY - Canvas.drawHeight * 0.5);
    XYToLengths(xMm, yMm, nextLengths);
    motionTimedOut = false;
    motionStartMs = millis();
    motionActive = true;

    if (wait) {
      bool ok = waitForMotion(MOTION_TIMEOUT_MS);
      Serial.println(ok ? F("OK GOTO") : F("ERR GOTO TIMEOUT"));
    } else {
      Serial.println(F("OK GOTO"));
    }
    return;
  }
  if (!strcasecmp(tok, "HOME")) {
    bool wait = false;
    char *opt = strtok(nullptr, " \t\r\n");
    if (opt) {
      if (!strcasecmp(opt, "WAIT")) wait = true;
      else {
        Serial.println(F("ERR HOME"));
        return;
      }
    }
    myPen.write(penUpPos);
    nextLengths[0] = initStringLengths[0];
    nextLengths[1] = initStringLengths[1];
    motionTimedOut = false;
    motionStartMs = millis();
    motionActive = true;
    if (wait) {
      bool ok = waitForMotion(MOTION_TIMEOUT_MS);
      Serial.println(ok ? F("OK HOME") : F("ERR HOME TIMEOUT"));
    } else {
      Serial.println(F("OK HOME"));
    }
    return;
  }

  Serial.println(F("ERR UNKNOWN"));
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        executeCommand(cmdBuf);
        cmdLen = 0;
      }
    } else {
      if (cmdLen < sizeof(cmdBuf) - 1) {
        cmdBuf[cmdLen++] = c;
      }
    }
  }
}

void setup() {
  pinMode(L_M_DIR, OUTPUT);
  pinMode(L_M_PWM, OUTPUT);
  pinMode(R_M_DIR, OUTPUT);
  pinMode(R_M_PWM, OUTPUT);

  Wire.begin();
  pixels.begin();
  pixels.setBrightness(80);
  setAllPixels(0, 0, 0);

  tcaselect(0);
  encL.begin();
  delay(50);
  encL.setDirection(AS5600_CLOCK_WISE);

  tcaselect(1);
  encR.begin();
  delay(50);
  encR.setDirection(AS5600_CLOCK_WISE);

  myPen.attach(SERVOPIN);
  myPen.write(penUpPos);

  applyCanvasPreset(0);
  loadCalibrationFromEEPROM();

  tcaselect(0);
  encL.resetCumulativePosition();
  tcaselect(1);
  encR.resetCumulativePosition();
  updateStringLength();
  nextLengths[0] = currentLengths[0];
  nextLengths[1] = currentLengths[1];

  stopAllMotors();

  Serial.begin(115200);
  while (!Serial) {}
  Serial.println(F("INFO SERIAL_CONTROL READY"));
  cmdHelp();
}

void loop() {
  pollSerial();
  tickMotion();
}
