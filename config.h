// config.h - 

//Key UI variables------------------------------------------
uint8_t bootSize = 0;      // [0 - 2] 0 - small, 1 - medium, 2 - large
uint8_t initCursorPos = 6; // [0-5] file slots, [6] size icon, [7] style icon

uint8_t penStyle = 3;     // [0 - 3] Default pen style: dist, time, wave, chance

//Drawing Related Variables-----------------------------------
float penSmoothFactor = 0.05;  // [0 - 0.5], complementary filter for servo pos

float epsilon = 0.3;      // [0.1 - 1] tolerated error (mm) when moving to pos

uint8_t penUpPos = 70;    // [60 - 90] servo angle when pen is raised
uint8_t penDownPos = 0;   // [0 - 10]  servo angle when pen is pressed down

float penUnit = 0.3;           // minimum movement needed to update pen position
float dps = 3.5;               // [0 - 5] dots per second (max) of pen
int penRes = 500;              // [100 - 750] time (ms) of each pen "pixel".
int dotTime = 150;             // [50 - 300] time it takes for pen to place dot
uint8_t penHold = 35;          // [0 - 100] how long pendown persits after a dot
uint8_t chanceTickMs = 50;     // [10 - 200] Style 3 tick interval (ms)

//Motor Variables---------------------------------------------
uint8_t sampleTime = 5;         // [5 - 200] how often (ms) encoders are updated

uint8_t drawSpeed = 190;        // [0 - 255]
uint8_t motorTravelSpeed = 255; // [0 - 255]
uint8_t motorCoastDist = 3;     // [0 - 5] within dist mm we reduce motor speed
float epsilonScaling = 0.4;     // [0.1 - 0.9] scale motor speed near target

bool flipRightMotor = false;  
bool flipLeftMotor = false;

bool flipRightEncoder = false;  // CCW is positive
bool flipLeftEncoder = true;

// Calibration tuning ----------------------------------------
uint8_t calibrationMotorPwm = 180;          // PWM used during interactive motor calibration
uint16_t calibrationMotorRunMs = 1000;      // play-out/rewind duration per motor
uint16_t calibrationPreMoveDelayMs = 500;   // delay before first calibration motion
uint16_t calibrationPromptBlinkMs = 700;    // yes/no prompt blink cadence
uint16_t calibrationStartBlinkMs = 250;     // start-confirmation blink cadence
uint16_t calibrationHoldMs = 3000;          // red-button hold duration to start calibration
uint8_t calibrationSuccessBlinkCount = 5;   // green success flashes after save
uint16_t calibrationSuccessBlinkMs = 200;   // success flash on/off duration
uint16_t calibrationLengthMm = 200;         // auto-calibration travel target (mm)
uint16_t calibrationTimeoutMs = 5000;       // auto-calibration timeout (ms)
