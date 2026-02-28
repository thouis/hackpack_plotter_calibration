/*
Stateless serial step control sketch for penplot bot.

Protocol (115200 baud, newline-terminated):
  HELP
  PING
  STATUS
  GETENC
  LOADCAL
  SAVECAL
  SETFLIP <mr> <ml> <er> <el>        (0/1 each)
  PEN <UP|DOWN|angle>
  STOP
  STEP <L|R|B> <IN|OUT> <pwm> <counts> [timeout_ms]
  GOTOENC <left_abs> <right_abs> <pwm> [timeout_ms]
  MOTOR <L|R> <speed>
  LED <r> <g> <b>

Notes:
- STEP and GOTOENC are blocking commands.
- Timeout always stops both motors and returns ERR.
- IN/OUT are interpreted in string-length space using encoder flip flags.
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

#define DEFAULT_TIMEOUT_MS 15000UL
#define MIN_TIMEOUT_MS 50UL
#define MAX_TIMEOUT_MS 120000UL
#define ENCODER_EPS 8

bool flipRightMotor = false;
bool flipLeftMotor = false;
bool flipRightEncoder = false;
bool flipLeftEncoder = true;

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

int32_t readEncoderRaw(bool left) {
  if (left) {
    tcaselect(0);
    return encL.getCumulativePosition();
  }
  tcaselect(1);
  return encR.getCumulativePosition();
}

void driveMotorRaw(int speed, bool left) {
  int s = speed;
  if (s > 255) s = 255;
  if (s < -255) s = -255;

  if (left) {
    digitalWrite(L_M_DIR, s < 0 ? HIGH : LOW);
    analogWrite(L_M_PWM, abs(s));
  } else {
    digitalWrite(R_M_DIR, s < 0 ? HIGH : LOW);
    analogWrite(R_M_PWM, abs(s));
  }
}

void driveMotorCommanded(int speed, bool left) {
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

int8_t signum(int32_t v) {
  if (v > 0) return 1;
  if (v < 0) return -1;
  return 0;
}

bool runToTargets(bool useL, bool useR, int32_t targetL, int32_t targetR, int pwm, uint32_t timeoutMs) {
  if (!useL && !useR) return true;
  if (pwm < 1 || pwm > 255) return false;

  uint32_t start = millis();
  int32_t prevAbsErrL = 0x7fffffff;
  int32_t prevAbsErrR = 0x7fffffff;
  uint8_t worseCountL = 0;
  uint8_t worseCountR = 0;
  bool invertCmdL = false;
  bool invertCmdR = false;
  bool triedInvertL = false;
  bool triedInvertR = false;

  while (true) {
    int32_t nowL = useL ? readEncoderRaw(true) : 0;
    int32_t nowR = useR ? readEncoderRaw(false) : 0;

    int32_t errL = useL ? (targetL - nowL) : 0;
    int32_t errR = useR ? (targetR - nowR) : 0;
    int32_t absErrL = useL ? abs(errL) : 0;
    int32_t absErrR = useR ? abs(errR) : 0;

    bool doneL = !useL || (absErrL <= ENCODER_EPS);
    bool doneR = !useR || (absErrR <= ENCODER_EPS);
    if (doneL && doneR) {
      stopAllMotors();
      return true;
    }

    if (useL) {
      int cmdL = doneL ? 0 : signum(errL) * pwm;
      if (invertCmdL) cmdL = -cmdL;
      driveMotorCommanded(cmdL, true);
    }
    if (useR) {
      int cmdR = doneR ? 0 : signum(errR) * pwm;
      if (invertCmdR) cmdR = -cmdR;
      driveMotorCommanded(cmdR, false);
    }

    // If absolute error keeps increasing, one direction map is likely wrong.
    // Auto-invert command direction once per motor for this move.
    if (useL && !doneL) {
      if (absErrL > prevAbsErrL + 4) worseCountL++;
      else worseCountL = 0;
      if (!triedInvertL && worseCountL >= 4) {
        invertCmdL = !invertCmdL;
        triedInvertL = true;
        worseCountL = 0;
      }
      prevAbsErrL = absErrL;
    }
    if (useR && !doneR) {
      if (absErrR > prevAbsErrR + 4) worseCountR++;
      else worseCountR = 0;
      if (!triedInvertR && worseCountR >= 4) {
        invertCmdR = !invertCmdR;
        triedInvertR = true;
        worseCountR = 0;
      }
      prevAbsErrR = absErrR;
    }

    if ((uint32_t)(millis() - start) > timeoutMs) {
      stopAllMotors();
      return false;
    }
  }
}

// +1 means encoder counts increase when string length increases (OUT).
int8_t countsSignForOut(bool left) {
  bool flipEnc = left ? flipLeftEncoder : flipRightEncoder;
  return flipEnc ? -1 : 1;
}

void printStatus() {
  int32_t l = readEncoderRaw(true);
  int32_t r = readEncoderRaw(false);
  Serial.print(F("OK STATUS flips="));
  Serial.print(flipRightMotor ? 1 : 0);
  Serial.print(',');
  Serial.print(flipLeftMotor ? 1 : 0);
  Serial.print(',');
  Serial.print(flipRightEncoder ? 1 : 0);
  Serial.print(',');
  Serial.print(flipLeftEncoder ? 1 : 0);
  Serial.print(F(" enc="));
  Serial.print(l);
  Serial.print(',');
  Serial.println(r);
}

void cmdHelp() {
  Serial.println(F("INFO CMDS HELP PING STATUS GETENC LOADCAL SAVECAL SETFLIP PEN STOP STEP GOTOENC MOTOR LED"));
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
    int32_t l = readEncoderRaw(true);
    int32_t r = readEncoderRaw(false);
    Serial.print(F("OK ENC "));
    Serial.print(l);
    Serial.print(' ');
    Serial.println(r);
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
  if (!strcasecmp(tok, "STOP")) {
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
      driveMotorCommanded((int)speed, true);
      Serial.println(F("OK MOTOR L"));
      return;
    }
    if (!strcasecmp(side, "R")) {
      driveMotorCommanded((int)speed, false);
      Serial.println(F("OK MOTOR R"));
      return;
    }
    Serial.println(F("ERR MOTOR"));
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
  if (!strcasecmp(tok, "STEP")) {
    char *side = strtok(nullptr, " \t\r\n");
    char *dir = strtok(nullptr, " \t\r\n");
    long pwm, counts, timeoutMs = (long)DEFAULT_TIMEOUT_MS;

    if (!side || !dir ||
        !parseLong(strtok(nullptr, " \t\r\n"), &pwm) ||
        !parseLong(strtok(nullptr, " \t\r\n"), &counts)) {
      Serial.println(F("ERR STEP"));
      return;
    }
    char *timeoutTok = strtok(nullptr, " \t\r\n");
    if (timeoutTok && !parseLong(timeoutTok, &timeoutMs)) {
      Serial.println(F("ERR STEP"));
      return;
    }
    if (pwm < 1 || pwm > 255 || counts < 1 || counts > 200000 ||
        timeoutMs < (long)MIN_TIMEOUT_MS || timeoutMs > (long)MAX_TIMEOUT_MS) {
      Serial.println(F("ERR STEP"));
      return;
    }

    bool useL = !strcasecmp(side, "L") || !strcasecmp(side, "B");
    bool useR = !strcasecmp(side, "R") || !strcasecmp(side, "B");
    if (!useL && !useR) {
      Serial.println(F("ERR STEP"));
      return;
    }

    bool out = !strcasecmp(dir, "OUT");
    bool in = !strcasecmp(dir, "IN");
    if (!out && !in) {
      Serial.println(F("ERR STEP"));
      return;
    }

    int32_t nowL = useL ? readEncoderRaw(true) : 0;
    int32_t nowR = useR ? readEncoderRaw(false) : 0;

    int32_t signL = useL ? countsSignForOut(true) : 0;
    int32_t signR = useR ? countsSignForOut(false) : 0;
    if (in) {
      signL = -signL;
      signR = -signR;
    }

    int32_t targetL = useL ? (nowL + signL * (int32_t)counts) : 0;
    int32_t targetR = useR ? (nowR + signR * (int32_t)counts) : 0;

    bool ok = runToTargets(useL, useR, targetL, targetR, (int)pwm, (uint32_t)timeoutMs);
    Serial.println(ok ? F("OK STEP") : F("ERR STEP TIMEOUT"));
    return;
  }
  if (!strcasecmp(tok, "GOTOENC")) {
    long leftAbs, rightAbs, pwm, timeoutMs = (long)DEFAULT_TIMEOUT_MS;
    if (!parseLong(strtok(nullptr, " \t\r\n"), &leftAbs) ||
        !parseLong(strtok(nullptr, " \t\r\n"), &rightAbs) ||
        !parseLong(strtok(nullptr, " \t\r\n"), &pwm)) {
      Serial.println(F("ERR GOTOENC"));
      return;
    }
    char *timeoutTok = strtok(nullptr, " \t\r\n");
    if (timeoutTok && !parseLong(timeoutTok, &timeoutMs)) {
      Serial.println(F("ERR GOTOENC"));
      return;
    }
    if (leftAbs < -2000000L || leftAbs > 2000000L ||
        rightAbs < -2000000L || rightAbs > 2000000L ||
        pwm < 1 || pwm > 255 ||
        timeoutMs < (long)MIN_TIMEOUT_MS || timeoutMs > (long)MAX_TIMEOUT_MS) {
      Serial.println(F("ERR GOTOENC"));
      return;
    }

    bool ok = runToTargets(true, true, (int32_t)leftAbs, (int32_t)rightAbs, (int)pwm, (uint32_t)timeoutMs);
    Serial.println(ok ? F("OK GOTOENC") : F("ERR GOTOENC TIMEOUT"));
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

  loadCalibrationFromEEPROM();

  tcaselect(0);
  encL.resetCumulativePosition();
  tcaselect(1);
  encR.resetCumulativePosition();

  stopAllMotors();

  Serial.begin(115200);
  while (!Serial) {}
  Serial.println(F("INFO SERIAL_STEPPER READY"));
  cmdHelp();
}

void loop() {
  pollSerial();
}
