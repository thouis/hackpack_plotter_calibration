#pragma region README
/* Dear HackPack User,

This is firmware for a wall drawing robot that hangs from two anchor points and
draws by adjusting the lengths of each string. Recommended image size is up to
250 x 250 pixels on the "small" preset, 375 x 375 on "medium", and 500 x 500 on
"large". Print times vary from 30 mins to 4 hrs depending on size and density.
Preset dimensions are:

  small  - 500 mm width, 260 mm initial string lengths, 300 mm image centre depth
  medium - 750 mm width, 500 mm initial string lengths, 350 mm image centre depth
  large  - 1250 mm width, 720 mm initial string lengths, 425 mm image centre depth

Images are pre-processed on a PC into ".plt" command files using
penplot_preprocess.py, then copied to the SD card. To use your own images, add
the corresponding filename (without extension) to the files[] list below and
copy the matching ".plt" file to the SD card. The SD card must be FAT32 formatted
(https://www.lifewire.com/format-sd-card-to-fat32-6666166).

On boot, the robot waits for a user selection. The Red button cycles through
menu items; the Green button selects. Items 1-6 correspond to the six pre-loaded
plot files.

  The rectangle icon selects the canvas size preset.
  The pen icon cycles between pen fill styles.
  E1 (error 1) — SD card could not be read.
  E2 (error 2) — the selected ".plt" file could not be opened.

The config.h file contains tuning variables for motor behaviour, servo positions,
pen timing, and encoder orientation. Edit those values to calibrate your robot.

Updated 2/27/2026
*/
#pragma endregion README
#pragma region LICENSE
/*
  ************************************************************************************
  * MIT License
  *
  * Copyright (c) 2025 CrunchLabs LLC (Balance Bot Code)

  * Permission is hereby granted, free of charge, to any person obtaining a copy
  * of this software and associated documentation files (the "Software"), to
  deal
  * in the Software without restriction, including without limitation the rights
  * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
  * copies of the Software, and to permit persons to whom the Software is
  furnished
  * to do so, subject to the following conditions:
  *
  * The above copyright notice and this permission notice shall be included in
  all
  * copies or substantial portions of the Software.
  *
  * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
  IMPLIED,
  * INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR
  A
  * PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
  COPYRIGHT
  * HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN
  ACTION OF
  * CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
  SOFTWARE
  * OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
  *
  ************************************************************************************
*/
#pragma endregion LICENSE

//////////////////////////////////////////////////
//  LIBRARIES AND CONFIGURATION //
//////////////////////////////////////////////////
#pragma region LIBRARIES_AND_CONFIGURATION
#include "config.h"
#include <AS5600.h> // encoder
#include <Adafruit_NeoPixel.h>
#include <Adafruit_Sensor.h> // transitive dependency; TCA9548A is driven via Wire directly
#include <SPI.h>             // SD
#include <Servo.h>
#include <ezButton.h>
#include <SdFat.h>           // SD card reading
#include <EEPROM.h>

// The following options are added to SdFat src/SdFatConfig.h to reduce code size:
// #define USE_FAT_FILE_FLAG_CONTIGUOUS 0
// #define ENABLE_DEDICATED_SPI 0
// #define USE_LONG_FILE_NAMES 0
// #define SDFAT_FILE_TYPE 1
// #define CHECK_FLASH_PROGRAMMING 0

#define TCAADDR 0x70
#define SERVOPIN 9
#define LEDPIN 10
#define SD_CS_PIN 14 // Chip select pin for the SD card module
#define PAUSEPIN 15
#define CURSORPIN 16
#define L_M_DIR 2
#define L_M_PWM 3
#define R_M_DIR 4
#define R_M_PWM 5
#define FILE_NUM 6
#define LED_FILE_OFFSET 2  // file LEDs start at this NeoPixel index
#define LED_SIZE_ICON   8  // NeoPixel index for the size-preset icon
#define LED_STYLE_ICON  9  // NeoPixel index for the pen-style icon
#define EEPROM_MAGIC_BYTE_A 0xCA
#define EEPROM_MAGIC_BYTE_B 0x53
#define EEPROM_ADDR_MAGIC 0
#define EEPROM_ADDR_FLIP_R 1
#define EEPROM_ADDR_FLIP_L 2
#define EEPROM_ADDR_MAGIC2 3

// Canvas size presets (image centering is handled by penplot_preprocess.py) ---
#define SMALL_WIDTH 500
#define SMALL_INIT  260

#define MED_WIDTH   750
#define MED_INIT    500

#define LARGE_WIDTH 1250
#define LARGE_INIT  720

// file list (base names without extension; .plt is appended on open) ----------
const char* files[FILE_NUM] = {"1", "2", "3", "4", "5", "6"};
/*
1 - Mark Rober Logo
2 - CrunchLabs Logo
3 - Hack Pack Logo
4 - Penguin Highway
5 - Rick Roll
6 - Program Test Image
*/
#pragma endregion LIBRARIES_AND_CONFIGURATION

//////////////////////////////////////////////////
//  CLASS OBJECTS //
//////////////////////////////////////////////////
#pragma region CLASS_OBJECTS
// hardware definitions-----------------------------------

ezButton redButton(CURSORPIN, 20);
ezButton greenButton(PAUSEPIN, 20);

Adafruit_NeoPixel pixels(10, LEDPIN, NEO_GRB + NEO_KHZ800);

Servo myPen; // pen Servo

AS5600 encL; //  left
AS5600 encR; //  right

SdFat SD;
File plotFile; // current .plt command file
#pragma endregion CLASS_OBJECTS

//////////////////////////////////////////////////
//  STRUCTS //
//////////////////////////////////////////////////
#pragma region STRUCTS
// canvas params (distance between anchor points, size preset)
struct canvas {
  uint16_t canvasWidth; // Distance between anchor points (mm)
  uint8_t setSize;
};

// movement params-------------------------------------------
struct motor {
  float maxSpeed; // 255 is 100% duty cycle
  float drawSpeed;
};

// hardware specs--------------------------------------------
struct encoder {
  float rollerDiam;    // diameter of encoder spool + string (12.5 mm)
  long lastUpdateTime; // tracks encoder polling
};

// Pen Placement Variables-----------------------------------
struct pen {
  uint8_t penUp;      // servo angle when raised (from config.h penUpPos)
  uint8_t penDownPos; // servo angle when pressed down (distinct from isPenDown flag)

  float penPos;  // current servo position (smoothed)
  float penRes;  // period of each ink cycle (ms); matches config.h penRes

  // penMoveFlag is reused by multiple styles with different semantics:
  //   Style 0 (movePen):  threshold distance (mm) within the penUnit at which pen goes down
  //   Style 1 (movePen2): time offset (ms) applied to the start of the pen-down window
  //   Style 3 (movePen4): ad-hoc boolean (1 = lower pen, 0 = lift); unused by style 2
  float penMoveFlag;

  long lastCallTime;  // millis() of last movePen3() call (gap detection)
  long penDownTime;   // millis() at which the pen should switch from waiting to down
  long nextPenUpdate; // millis() at which the next timing-based pen update fires

  uint8_t darkness; // ink darkness of current target pixel [0=white, 255=black]
  bool isPenDown;   // true when the current command calls for the pen to draw
};

// UI variables-----------------------------------------------
struct ui {
  bool selectMode; // Conditional for UI while loop, no file chosen
  bool paused;     // Conditional for pause while loop

  bool sWasPressed; // Button debounce variables for Scroll button...
  bool pWasPressed; // ... and Pause Button

  uint8_t cursorPos; // cursor for choosing files or settings
};

// Robot global variables-----------------------------------
struct bot {
  float currentCoords[2];  // current XY pos. {X, Y}
  float currentLengths[2]; // current String Lengths (mm) {Left, Right}

  float nextLengths[2]; // target string lengths {Left, Right}

  float savedCoords[2];       // {X, Y} used by movePen() to track distance
  float initStringLengths[2]; // {Left, Right} robot's startup position
};

///////////////////////////// INIT STRUCTS /////////////////////////////////////

// canvas width (set from preset on first file selection), size preset index
canvas Canvas = {0, bootSize};
// motor travel speed, draw speed
motor Motor = {motorTravelSpeed, drawSpeed};
// encoder spool diameter (mm), last update timestamp
encoder Encoder = {12.5, 0};
// penUp, penDownPos, penPos, penRes, penMoveFlag, lastCallTime, penDownTime, nextPenUpdate, darkness, isPenDown
pen Pen = {penUpPos, penDownPos, 0, penRes, dotTime, 0, 0, 0, 0, false};
// menu flag (starts true), is paused (starts false), scroll pressed, pause pressed, cursor
ui UI = {true, false, false, false, initCursorPos};
// current XY, current string lengths, target lengths, saved coords, initial lengths
bot Plotter = {{0}, {0}, {0}, {0}, {0}};

// True once initStringLengths has been set from the preset on first file selection.
bool stringLengthsSet = false;

// Calibration runtime state
bool calibrated = false;
bool calibrating = false;
float calibrationStartLeft = 0.0;
float calibrationStartRight = 0.0;
uint32_t calibrationStartTime = 0;
uint32_t nextCalibLedUpdate = 0;
uint32_t redPressStart = 0; // millis() when red button was pressed
bool redHoldFired = false;  // true once 3s hold has dispatched calibration
#pragma endregion STRUCTS

//////////////////////////////////////////////////
//  SETUP //
//////////////////////////////////////////////////
#pragma region SETUP_FUNCTIONS
/////////////////////// I2C Multiplexer Port Selector //////////////////////////
void tcaselect(uint8_t i) {
  if (i > 7)
    return;

  Wire.beginTransmission(TCAADDR);
  Wire.write(1 << i);
  Wire.endTransmission();
}

// Error prompt during startup failures.
// Returns true for green (retry), false for red (reselect file/menu).
bool waitForStartErrorAction(uint8_t errorPixel) {
  while (true) {
    redButton.loop();
    greenButton.loop();

    if (greenButton.isReleased()) return true;
    if (redButton.isReleased()) return false;

    int sinwave = 255 * (0.5 + 0.5 * sin(millis() / 500.0));
    pixels.clear();
    pixels.setPixelColor(errorPixel, pixels.Color(sinwave, 0, 0));
    pixels.show();
  }
}

////////////////////////////////// UI /////////////////////////////////////
// Enters this loop first. Prompts users to the use buttons to select a file, or
// edit settings before running the plotter.
void runUI() {
  while (UI.selectMode) {
    redButton.loop(); // MUST call the loop() each iteration to update button
    greenButton.loop();

    // check for scroll/cancel (red) button press and release
    if (redButton.isPressed()) {
      UI.sWasPressed = true;
    }
    if (redButton.isReleased() && UI.sWasPressed) {
      UI.sWasPressed = false;
      UI.cursorPos += 1;            // cycle thru menu
      UI.cursorPos %= FILE_NUM + 2; // wrap back after the draw settings
    }

    // check for choose/pause (green) button press and release
    if (greenButton.isPressed()) {
      UI.pWasPressed = true;
    }

    if (greenButton.isReleased() && UI.pWasPressed) {
      // if hit choose on size icon
      if (UI.cursorPos == FILE_NUM) { // if size preset selection
        pixels.clear();

        Canvas.setSize += 1; // change size
        Canvas.setSize %= 3;
        switch (Canvas.setSize) {
        case 0:
          pixels.setPixelColor(LED_SIZE_ICON, pixels.Color(0, 255, 0)); // green, small
          break;
        case 1:
          pixels.setPixelColor(LED_SIZE_ICON, pixels.Color(255, 180, 0)); // yellow, med
          break;
        case 2:
          pixels.setPixelColor(LED_SIZE_ICON, pixels.Color(255, 0, 0)); // red, large
          break;
        default:
          break;
        }
        pixels.show();
      }

      // if hit choose on pen icon
      else if (UI.cursorPos == FILE_NUM + 1) { // pen movement style selection
        pixels.clear();

        penStyle += 1;
        penStyle %= 4;
        pixels.show();
      }

      // otherwise, we've hit choose on a file number
      else {
        UI.pWasPressed = false; // ensure not paused
        UI.selectMode = false;  // Exit UI loop with this flag

        for (uint8_t i = 0; i < 3; i++) { // flash selected pixel green
          pixels.clear();
          pixels.show();
          pixels.setPixelColor(UI.cursorPos + LED_FILE_OFFSET, pixels.Color(0, 255, 0));
          pixels.show();
          delay(300);
          pixels.setPixelColor(UI.cursorPos + LED_FILE_OFFSET, pixels.Color(0, 0, 0));
          pixels.show();
          delay(300);
        }
        if (!stringLengthsSet) {
          stringLengthsSet = true;
          switch (Canvas.setSize) {
          case 0:
            Canvas.canvasWidth = SMALL_WIDTH - 80;
            Plotter.initStringLengths[0] = SMALL_INIT;
            Plotter.initStringLengths[1] = SMALL_INIT;
            break;
          case 1:
            Canvas.canvasWidth = MED_WIDTH - 80;
            Plotter.initStringLengths[0] = MED_INIT;
            Plotter.initStringLengths[1] = MED_INIT;
            break;
          case 2:
            Canvas.canvasWidth = LARGE_WIDTH - 80;
            Plotter.initStringLengths[0] = LARGE_INIT;
            Plotter.initStringLengths[1] = LARGE_INIT;
            break;
          default:
            break;
          }
        }
      }
    }

    // Throttle LED updates to ~30 fps (33 ms) to reduce NeoPixel interrupt load.
    static uint32_t lastLedUpdate = 0;
    if (millis() - lastLedUpdate >= 33) {
      lastLedUpdate = millis();

      // Blink cursor LED purple if over file
      if (UI.cursorPos < FILE_NUM) {
        int col = 255 * (0.5 + 0.5 * sin(millis() / 300.0));
        pixels.clear();
        pixels.setPixelColor(UI.cursorPos + LED_FILE_OFFSET, pixels.Color(col, 0, col));
        pixels.show();
      }
      // change cursor LED's color to select sizes
      else if (UI.cursorPos == FILE_NUM) {
        int col = 255;
        pixels.clear();
        switch (Canvas.setSize) {
        case 0:
          pixels.setPixelColor(LED_SIZE_ICON, pixels.Color(0, col, 0));
          break;
        case 1:
          pixels.setPixelColor(LED_SIZE_ICON, pixels.Color(col, 180, 0));
          break;
        case 2:
          pixels.setPixelColor(LED_SIZE_ICON, pixels.Color(col, 0, 0));
          break;
        default:
          break;
        }
        pixels.show();
      }
      // change cursor LED's color to select pen style
      else {
        int col = 255;
        pixels.clear();
        switch (penStyle) {
        case 0:
          pixels.setPixelColor(LED_STYLE_ICON, pixels.Color(col, 0, 0));
          break;
        case 1:
          pixels.setPixelColor(LED_STYLE_ICON, pixels.Color(0, col, 0));
          break;
        case 2:
          pixels.setPixelColor(LED_STYLE_ICON, pixels.Color(0, 0, col));
          break;
        case 3:
          pixels.setPixelColor(LED_STYLE_ICON, pixels.Color(col, col, col));
          break;
        default:
          break;
        }
        pixels.show();
      }
    }
  }
}

// Runs after each file selection (on boot and after restart).
// Re-opens SD card, re-zeroes encoders, and prepares the first move target.
void startSession() {
  bool needSelection = true;
  while (true) {
    if (needSelection) {
      UI.selectMode = true; // ensure runUI() loops until a file is chosen
      runUI();
      needSelection = false;
    }

    // Attach servo only after file selection; servo is not needed during UI.
    myPen.attach(SERVOPIN);
    myPen.write(Pen.penUp);

    // SD Card ----------------------------------------------------------
    if (!SD.begin(SD_CS_PIN)) {
      // E1: green retries SD init, red goes back to file selection.
      if (!waitForStartErrorAction(0)) needSelection = true;
      continue;
    }

    char fname[16];
    snprintf(fname, sizeof(fname), "%s.plt", files[UI.cursorPos]);
    plotFile = SD.open(fname);
    if (!plotFile) {
      // E2: green retries opening the selected file, red reselects file.
      if (!waitForStartErrorAction(1)) needSelection = true;
      continue;
    }
    break;
  }

  // Zero encoders at the start of each session (begin/setDirection stay in setup).
  tcaselect(0);
  encL.resetCumulativePosition();
  tcaselect(1);
  encR.resetCumulativePosition();

  // Set initial target to current position; runPlotter() reads the first
  // command on the next loop iteration.
  Plotter.nextLengths[0] = Plotter.initStringLengths[0];
  Plotter.nextLengths[1] = Plotter.initStringLengths[1];

  for (uint8_t i = LED_FILE_OFFSET; i < LED_FILE_OFFSET + UI.cursorPos; i++) {
    pixels.setPixelColor(i, pixels.Color(5, 1, 5));
  }
  pixels.setPixelColor(LED_FILE_OFFSET + UI.cursorPos, pixels.Color(100, 0, 100));
  pixels.show();
}

///////////////////////////// SETUP ///////////////////////////////
void setup() {
  pinMode(L_M_DIR, OUTPUT);
  pinMode(L_M_PWM, OUTPUT);
  pinMode(R_M_DIR, OUTPUT);
  pinMode(R_M_PWM, OUTPUT);
  pinMode(SERVOPIN, OUTPUT);
  pinMode(PAUSEPIN, INPUT_PULLUP);
  pinMode(CURSORPIN, INPUT_PULLUP);

  Wire.begin();
  pixels.begin();

  redButton.setDebounceTime(25);
  greenButton.setDebounceTime(25);

  // Init encoders once — resetCumulativePosition() is called each session.
  tcaselect(0);
  encL.begin();
  delay(50);
  encL.setDirection(AS5600_CLOCK_WISE);

  tcaselect(1);
  encR.begin();
  delay(50);
  encR.setDirection(AS5600_CLOCK_WISE);

  delay(800);
  pixels.setBrightness(255);

  loadCalibrationFromEEPROM();
  startSession();
}
#pragma endregion SETUP_FUNCTIONS

//////////////////////////////////////////////////
//  LOOP //
//////////////////////////////////////////////////
#pragma region LOOP
void loop() {
  // Check for user inputs
  pollButtons();
  // Check if paused
  if (UI.paused) {
    pause();
    return; // end loop here
  }
  // Run bot
  runPlotter();
}
#pragma endregion LOOP

//////////////////////////////////////////////////
// BUTTON PRESS ACTIONS//
//////////////////////////////////////////////////
#pragma region RUN_BUTTONS
///////////////////////////// UI Functions ////////////////////////////////
bool pollBlockingControls() {
  redButton.loop();
  greenButton.loop();

  if (redButton.isPressed()) UI.sWasPressed = true;
  if (redButton.isReleased() && UI.sWasPressed) {
    UI.sWasPressed = false;
    UI.pWasPressed = false;
    UI.paused = false;
    return true; // reset requested
  }

  if (greenButton.isPressed()) UI.pWasPressed = true;
  if (greenButton.isReleased() && UI.pWasPressed) {
    UI.pWasPressed = false;
    UI.paused = !UI.paused; // pause/unpause while blocking
    if (!UI.paused) {
      pixels.clear();
      pixels.setPixelColor(UI.cursorPos + LED_FILE_OFFSET, pixels.Color(100, 0, 100));
      pixels.show();
    }
  }

  while (UI.paused) {
    pause();
    redButton.loop();
    greenButton.loop();

    if (redButton.isPressed()) UI.sWasPressed = true;
    if (redButton.isReleased() && UI.sWasPressed) {
      UI.sWasPressed = false;
      UI.paused = false;
      return true;
    }

    if (greenButton.isPressed()) UI.pWasPressed = true;
    if (greenButton.isReleased() && UI.pWasPressed) {
      UI.pWasPressed = false;
      UI.paused = false;
      pixels.clear();
      pixels.setPixelColor(UI.cursorPos + LED_FILE_OFFSET, pixels.Color(100, 0, 100));
      pixels.show();
      break;
    }
  }
  return false;
}

// looks for user inputs for pause or restart
void pollButtons() {
  redButton.loop(); // MUST call the loop() first
  greenButton.loop();

  if (redButton.isPressed()) {
    UI.sWasPressed = true;
    redPressStart = millis();
    redHoldFired = false;
  }

  // Hold red for 3 seconds to run interactive motor calibration.
  if (UI.sWasPressed && !redHoldFired && (millis() - redPressStart >= calibrationHoldMs)) {
    redHoldFired = true;
    UI.sWasPressed = false; // suppress restart on later release
    runMotorCalibration();
    return;
  }

  if (redButton.isReleased() && UI.sWasPressed) {
    UI.sWasPressed = false;
    restart(true); // restart on release
    return;
  }

  if (greenButton.isPressed()) {
    UI.pWasPressed = true;
  }
  if (greenButton.isReleased() && UI.pWasPressed) {
    UI.pWasPressed = false;
    UI.paused = !UI.paused; // toggle pause on release
    if (UI.paused) {
      myPen.detach();
    } else {
      myPen.attach(SERVOPIN); // if resume, light selected file
      pixels.clear();
      pixels.setPixelColor(UI.cursorPos + LED_FILE_OFFSET, pixels.Color(100, 0, 100));
      pixels.show();
    }
  }
}

// Freeze motors, Lift Pen, and run light animations for paused state.
// pause() is called every loop() iteration while paused. Stopping motors on
// every call is a no-op after the first, but is intentional: it keeps the
// logic simple rather than tracking a "motors already stopped" flag.
void pause() {
  driveMotors(0, true);  // left -> true
  driveMotors(0, false); // right -> false
  myPen.write(Pen.penUp);

  for (uint8_t i = 0; i < pixels.numPixels(); i++) { // "paused" LED animation
    uint32_t color =
        pixels.Color(0, 255 * (0.5 + 0.5 * sin(millis() / 1000.0)), 0);

    pixels.setPixelColor(i, color);
  }
  pixels.show();
}

// Homes the plotter then re-runs file selection.
// homeFirst=true: user cancelled — home before re-selecting.
// homeFirst=false: drawing finished — skip homing so the pen doesn't drag back.
void restart(bool homeFirst) {
  plotFile.close();

  uint32_t nextUpdate = 0; // for light animations
  int lightPos = pixels.numPixels(); // int to prevent underflow wrap on decrement
  int fillPos = 0;

  UI.selectMode = true;
  UI.paused = false;
  Pen.isPenDown = false; // ensure pen is up during homing

  // Home to the position the robot was at when drawing started
  Plotter.nextLengths[0] = Plotter.initStringLengths[0];
  Plotter.nextLengths[1] = Plotter.initStringLengths[1];

  if (homeFirst) {
    while (moveBot()) {            // runs until home is reached
      if (pollBlockingControls()) {
        driveMotors(0, true);
        driveMotors(0, false);
        UI.paused = false;
        delay(100);
        startSession();
        return;
      }
      if (millis() > nextUpdate) { // animate homing light effect
        nextUpdate = millis() + 100;
        pixels.clear();
        pixels.setPixelColor(lightPos, pixels.Color(0, 255, 0));
        lightPos--;

        if (lightPos < fillPos + 1) {
          lightPos = pixels.numPixels();
          fillPos++;
          fillPos %= pixels.numPixels();
        }

        for (uint8_t i = 0; i < fillPos; i++) {
          pixels.setPixelColor(i, pixels.Color(0, 255, 0));
        }
        pixels.show();
      }
    }
  }

  // Stop both motors after homing
  driveMotors(0, true);  // left
  driveMotors(0, false); // right

  // Only update initStringLengths when homing (user-cancelled session).
  // When a drawing finishes normally (homeFirst=false) the robot is powered
  // off before the next drawing, so initStringLengths keeps its original value.
  if (homeFirst) {
    Plotter.initStringLengths[0] = Plotter.currentLengths[0];
    Plotter.initStringLengths[1] = Plotter.currentLengths[1];
  }

  delay(100);
  startSession();
}
#pragma endregion RUN_BUTTONS

//////////////////////////////////////////////////
//  MOVE ROBOT //
//////////////////////////////////////////////////
#pragma region RUN_BOT
/////////////////////////// Plotter Run Functions //////////////////////////////
// Reads one command at a time from the .plt file and drives the motors.
void runPlotter() {

  // Determine motor winding direction before drawing when EEPROM does not
  // contain a valid persisted calibration yet.
  if (!calibrated) {
    if (!calibrating) {
      calibrating = true;
      calibrationStartTime = millis();
      nextCalibLedUpdate   = 0;
      updateStringLength();
      calibrationStartLeft  = Plotter.currentLengths[0];
      calibrationStartRight = Plotter.currentLengths[1];

      myPen.write(Pen.penUp); // raise pen before moving
      // Drive both motors in what we believe is the positive (lengthening) direction.
      driveMotors(drawSpeed, true);  // left
      driveMotors(drawSpeed, false); // right
      return;
    } else {
      // Timeout: a motor is likely stalled. Halt and flash amber error.
      if (millis() - calibrationStartTime > (uint32_t)calibrationTimeoutMs) {
        driveMotors(0, true);
        driveMotors(0, false);
        while (true) {
          redButton.loop();
          if (redButton.isPressed()) UI.sWasPressed = true;
          if (redButton.isReleased() && UI.sWasPressed) {
            UI.sWasPressed = false;
            calibrating = false;
            restart(true);
            return;
          }
          uint8_t brightness = 128 + 127 * sin(millis() / 300.0);
          pixels.clear();
          for (uint8_t i = 0; i < pixels.numPixels(); i++) {
            pixels.setPixelColor(i, pixels.Color(brightness, brightness / 3, 0));
          }
          pixels.show();
        }
      }

      // Spinning amber dot while calibration is in progress.
      if (millis() > nextCalibLedUpdate) {
        nextCalibLedUpdate = millis() + 80;
        uint8_t ledPos = (millis() / 80) % pixels.numPixels();
        pixels.clear();
        pixels.setPixelColor(ledPos, pixels.Color(255, 100, 0));
        pixels.show();
      }

      updateStringLength();
      // Wait until both motors have moved far enough to read direction reliably.
      if ((abs(Plotter.currentLengths[0] - calibrationStartLeft)  < calibrationLengthMm) ||
          (abs(Plotter.currentLengths[1] - calibrationStartRight) < calibrationLengthMm)) {
        return;
      } else {
        driveMotors(0, true);  // stop left
        driveMotors(0, false); // stop right
        flipLeftMotor  = (Plotter.currentLengths[0] - calibrationStartLeft  < 0);
        flipRightMotor = (Plotter.currentLengths[1] - calibrationStartRight < 0);
        calibrated = true;

        // Home back to the start position now that winding direction is known.
        Plotter.nextLengths[0] = Plotter.initStringLengths[0];
        Plotter.nextLengths[1] = Plotter.initStringLengths[1];
        while (moveBot()) {   // blocking home
          if (pollBlockingControls()) {
            driveMotors(0, true);
            driveMotors(0, false);
            restart(true);
            return;
          }
        }
        driveMotors(0, true);
        driveMotors(0, false);
        pixels.clear();
        pixels.show();
        return;
      }
    }
  }
    
  // Still moving toward current target — keep driving.
  if (moveBot()) return;

  // Target reached — read and execute the next command.
  char line[64];
  if (plotFile.fgets(line, sizeof(line)) <= 0) {
    restart(false); // end of file: done drawing
    return;
  }

  char tag[5];
  float x, y;
  int darkness;
  if (sscanf(line, "%4s %f %f %d", tag, &x, &y, &darkness) != 4) return;

  Pen.isPenDown = (tag[0] == 'd'); // 'down' vs 'up'
  Pen.darkness  = (uint8_t)constrain(darkness, 0, 255);

  XYToLengths(x, y, Plotter.nextLengths);

  if (!Pen.isPenDown) {
    myPen.write(Pen.penUp); // lift pen for travel moves
  }
}

// Drives motors toward the current target string lengths.
// Returns true while either motor still needs to move, false when both are
// within epsilon of their target.
bool moveBot() {
  int nextSpeeds[2]; // motor speeds {L, R}

  updateStringLength(); // updates currentLengths[]

  lengthsToXY(Plotter.currentLengths[0], Plotter.currentLengths[1], Plotter.currentCoords);

  // Run the ink style only when the pen is supposed to be drawing and the robot
  // has arrived within epsilon of its target pixel position.
  bool atTarget = Pen.isPenDown &&
                  abs(Plotter.currentLengths[0] - Plotter.nextLengths[0]) < epsilon &&
                  abs(Plotter.currentLengths[1] - Plotter.nextLengths[1]) < epsilon;

  // Get motor speeds
  getSpeeds(Plotter.nextLengths[0], Plotter.nextLengths[1], nextSpeeds);

  if (atTarget) {
    switch (penStyle) { // run pen movements
    case 0:
      movePen();
      break;
    case 1:
      movePen2();
      break;
    case 2:
      movePen3();
      break;
    case 3:
      movePen4();
      break;
    default:
      break;
    }
  }

  // Drive motors even when atTarget: getSpeeds() returns near-zero values
  // that hold the robot's position with micro-corrections while the pen
  // style runs. This is intentional, not a mistake.
  driveMotors(nextSpeeds[0], true);  // left
  bool posLReached = (abs(Plotter.currentLengths[0] - Plotter.nextLengths[0]) < epsilon);

  driveMotors(nextSpeeds[1], false); // right
  bool posRReached = (abs(Plotter.currentLengths[1] - Plotter.nextLengths[1]) < epsilon);

  // Returns true while either motor still needs to move.
  return !(posLReached && posRReached);
}

// Call function with true to move left motor, false for right motor.
//
// Sign convention: positive speed = string lengthens (motor pays out string);
// negative speed = string shortens (motor reels string in).
//
// The flipLeftMotor / flipRightMotor flags in config.h invert this sign for
// one or both motors to match the actual physical wiring. If a motor drives
// the robot in the wrong direction, toggle the corresponding flip flag.
// The flipLeftEncoder / flipRightEncoder flags are independent — they correct
// the direction of the AS5600 position reading, not the motor drive.
// Getting these four flags right requires hardware-specific debugging; see
// CALIBRATION.md for the recommended process.
void driveMotors(int speed, bool left) {
  if (left) {
    if (speed < 0) {
      digitalWrite(L_M_DIR, HIGH);
    } else {
      digitalWrite(L_M_DIR, LOW);
    }
    analogWrite(L_M_PWM, abs(speed));
  } else {
    if (speed < 0) {
      digitalWrite(R_M_DIR, HIGH);
    } else {
      digitalWrite(R_M_DIR, LOW);
    }
    analogWrite(R_M_PWM, abs(speed));
  }
}

// Style 0 (distance): every penUnit of travel, the pen is held down for
// a darkness/255 fraction of that unit.
void movePen() {

  // Pure white (or near-white) pixels: keep the pen raised and don't mark.
  if (Pen.darkness < 5) {
    myPen.write(Pen.penUp);
    return;
  }

  // calculate distance move since last save position
  float dist = sqrt(pow(Plotter.currentCoords[0] - Plotter.savedCoords[0], 2) +
                    pow(Plotter.currentCoords[1] - Plotter.savedCoords[1], 2));

  // if distance > pen dotting unit...
  if (dist > penUnit) {
    //... create new save position
    Plotter.savedCoords[0] = Plotter.currentCoords[0];
    Plotter.savedCoords[1] = Plotter.currentCoords[1];

    float pixVal = Pen.darkness;
    // Modify pixel darkness to create better effect
    if (pixVal < 128) {
      pixVal = pow(pixVal / 255.0, 0.6) * 255.0;
    }

    // Calculate when to place pen in next unit (based on distance and darkness)
    Pen.penMoveFlag = penUnit - penUnit * (pixVal / 255.0);
  } else {
    if (dist > Pen.penMoveFlag * 0.75) {
      Pen.penPos =
          Pen.penPos * penSmoothFactor + Pen.penDownPos * (1.0 - penSmoothFactor);
      myPen.write(Pen.penPos);
    } else {
      // lift pen
      Pen.penPos = Pen.penUp;
      myPen.write(Pen.penPos);
    }
  }
}

// Style 1 (time): every penRes milliseconds, the pen is down for a
// darkness/255 fraction of that window.
void movePen2() {
  if (millis() > Pen.nextPenUpdate) { // every Pen.penRes ms
    float pixVal = Pen.darkness;

    // Quadratically modify the pixel value to slightly darken lighter colors
    if (pixVal <= 128) {
      pixVal = pow(pixVal / 255.0, 0.75) * 255.0;
    }

    // How long within each window the pen is down (proportional to darkness).
    int penDownDuration = Pen.penRes * pixVal / 255.0;

    // penDownTime is the millis() at which we switch from waiting to lowering.
    // The wait is (penRes - penDownDuration), so darker pixels wait less.
    Pen.penDownTime = millis() + (Pen.penRes - penDownDuration - Pen.penMoveFlag);
    Pen.nextPenUpdate = millis() + Pen.penRes;
  } else {
    // Past the wait period: lower the pen for the remainder of the window.
    if (millis() > Pen.penDownTime) {
      // lower pen
      Pen.penPos =
          Pen.penPos * penSmoothFactor + Pen.penDownPos * (1.0 - penSmoothFactor);
      myPen.write(Pen.penPos);
    } else {
      // lift pen
      Pen.penPos = Pen.penUp;
      myPen.write(Pen.penPos);
    }
  }
}

// Style 2 (wave): pen position follows a cosine wave whose frequency is scaled
// by pixel darkness. Set "dps" in config.h to control dots per second.
void movePen3() {
  // Persists between calls so the cosine phase is consistent within a sequence.
  static long phaseShift = 0;

  // If 800ms has elapsed since the last call, we're starting a new dotting
  // sequence — reset the phase so the cosine starts aligned to the current
  // pen position (avoids pitter-patter jerkiness on resumption).
  if (millis() > Pen.lastCallTime + 800) {
    phaseShift = millis();
  }

  // Record this call time so we can detect resumption gaps.
  Pen.lastCallTime = millis();

  float pixVal = Pen.darkness;

  // quadratic relation to lighten pixels. Seems to help in practice from
  // multiple test runs
  if (pixVal < 128) {
    pixVal = pow((pixVal / 255.0), 2.0) * 255.0;
  }

  // create a cos wave that oscillates "dps" times per second. Then scale the
  // period by pixel color.
  float wave = cos((2.0 * PI * (millis() - phaseShift) / (1000.0 / dps)) *
                   (pixVal / 255.0));
  // multiply amplitude to the wave.
  Pen.penPos = wave * (Pen.penUp - Pen.penDownPos + 2.0 * penHold) / 2.0 +
               (Pen.penUp + Pen.penDownPos) / 2.0; // centering shift for pos
  // constrain to pen position to bounds
  Pen.penPos = constrain(Pen.penPos, Pen.penDownPos, Pen.penUp);

  myPen.write(Pen.penPos);
}

// Style 3 (chance): pixel darkness is used as the probability (out of 255)
// that a dot is placed each 50 ms tick.
void movePen4() {
  if (millis() > Pen.nextPenUpdate) { // every chanceTickMs ms
    float pixVal = Pen.darkness;
    int roll = random(0, 255);

    if (roll <= int(pixVal)) {
      Pen.penMoveFlag = 1;
    } else {
      Pen.penMoveFlag = 0;
    }

    if (Pen.penMoveFlag != 0) {
      Pen.penPos = max(Pen.penDownPos, Pen.penPos - 30);
      myPen.write(Pen.penPos);
      if (Pen.penPos == Pen.penDownPos) {
        Pen.penMoveFlag = 0;
      }
    } else {
      Pen.penPos = Pen.penUp;
      myPen.write(Pen.penPos);
    }

    Pen.nextPenUpdate = millis() + chanceTickMs;
  }
}

/////////////////////// Movement Control Functions //////////////////////////
// Computes PWM speeds for both motors toward their target string lengths.
// Speed is scaled by distance-to-go: maxSpeed far away, drawSpeed within
// coastDist, and linearly tapered to a minimum within epsilon.
void getSpeeds(float toLengthLeft, float toLengthRight, int *nextSpeeds) {
  float errL = toLengthLeft - Plotter.currentLengths[0];
  float errR = toLengthRight - Plotter.currentLengths[1];
  float speedL, speedR;

  // Scale speed based on distance to target:
  //   within epsilon     → slow down linearly (min epsilonScaling)
  //   within coastDist   → drawSpeed
  //   beyond coastDist   → maxSpeed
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

  if (flipLeftMotor)  speedL = -speedL;
  if (flipRightMotor) speedR = -speedR;

  nextSpeeds[0] = (int)speedL;
  nextSpeeds[1] = (int)speedR;
}
#pragma endregion RUN_BOT

//////////////////////////////////////////////////
//  READ ENCODERS FOR STRING LENGTHS //
//////////////////////////////////////////////////
#pragma region ENCODERS
//////////////////////// Encoder Functions ////////////////////////////
// Updates currentLengths based on encoder positions, throttled to sampleTime ms.
void updateStringLength() {
  if (millis() - Encoder.lastUpdateTime >= sampleTime) {
    Encoder.lastUpdateTime = millis();

    // Left Encoder
    tcaselect(0);
    int32_t thetaL = encL.getCumulativePosition();
    Plotter.currentLengths[0] = lengthFromCounts(thetaL, flipLeftEncoder,  Plotter.initStringLengths[0]);

    // Right Encoder
    tcaselect(1);
    int32_t thetaR = encR.getCumulativePosition();
    Plotter.currentLengths[1] = lengthFromCounts(thetaR, flipRightEncoder, Plotter.initStringLengths[1]);
  }
}

// Returns string length (mm) from encoder counts, flip flag, and initial length.
float lengthFromCounts(int32_t pos, bool flip, float initLength) {
  float delta = pos / 4096.0 * Encoder.rollerDiam * PI;
  return (flip ? -delta : delta) + initLength;
}
#pragma endregion ENCODERS

//////////////////////////////////////////////////
//  INVERSE KINEMATICS //
//////////////////////////////////////////////////
#pragma region COORDINATE_MAPPING
////////////////////// Inverse Kinematic Functions ////////////////////////
// The heart of the program lies in these few lines of code. The math below
// converts string lengths to cartesian coordinates, allowing us to position the
// robot where we want.
void lengthsToXY(float lengthLeft, float lengthRight, float *XY) {
  float s = (lengthLeft + lengthRight + Canvas.canvasWidth) / 2.0;
  float area =
      sqrt(s * (s - lengthLeft) * (s - lengthRight) * (s - Canvas.canvasWidth));

  XY[1] = 2.0 * area / Canvas.canvasWidth;              // Y - coord
  XY[0] = sqrt(pow(lengthLeft, 2.0) - pow(XY[1], 2.0)); // X - coord
}

// Converts cartesian coordinates to string lengths.
void XYToLengths(float x, float y, float *L) {
  L[0] = sqrt(pow(x, 2.0) + pow(y, 2.0));                        // left
  L[1] = sqrt(pow((Canvas.canvasWidth - x), 2.0) + pow(y, 2.0)); // right
}

#pragma endregion COORDINATE_MAPPING
