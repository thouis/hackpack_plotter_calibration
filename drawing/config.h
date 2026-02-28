// config.h - 

//Key UI variables------------------------------------------
uint8_t bootSize = 0;      // [0 - 2] 0 - small, 1 - medium, 2 - large
uint8_t initCursorPos = 6; // [0-5] file slots, [6] size icon

//Drawing Related Variables-----------------------------------
float epsilon = 0.3;      // [0.1 - 1] tolerated error (mm) when moving to pos

uint8_t penUpPos = 70;    // [60 - 90] servo angle when pen is raised
uint8_t penDownPos = 0;   // [0 - 10]  servo angle when pen is pressed down

//Motor Variables---------------------------------------------
uint8_t sampleTime = 5;         // [5 - 200] how often (ms) encoders are updated

uint8_t drawSpeed = 113;        // [0 - 255] ~25% faster than 90
uint8_t motorTravelSpeed = 150; // [0 - 255] ~25% faster than 120
uint8_t motorCoastDist = 3;     // [0 - 5] within dist mm we reduce motor speed
float epsilonScaling = 0.55;    // [0.1 - 0.9] keep near-target PWM above stall
uint8_t minMotorPwm = 75;       // minimum nonzero PWM while error is outside epsilon

bool flipRightMotor = false;  
bool flipLeftMotor = false;

bool flipRightEncoder = false;  // CCW is positive
bool flipLeftEncoder = true;
