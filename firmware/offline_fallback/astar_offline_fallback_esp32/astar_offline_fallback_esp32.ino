// ============================================================================
// A* ROBOT PLANNER — INDEPENDENT OFFLINE / AUTONOMOUS FALLBACK FIRMWARE (.ino)
// ============================================================================
// Target MCU     : ESP32 (ESP-WROOM-32, ESP32 DevKit 30-pin)
// Framework      : Arduino-ESP32 Core 3.x (ledcAttach / ledcWrite)
// FQBN           : esp32:esp32:esp32
// Mode           : 100% OFFLINE (NO Wi-Fi, NO MQTT, NO Internet, NO Web HMI)
// Control / CLI  : USB Serial @ 115200 baud (newline-terminated commands)
//
// PURPOSE:
//   Standalone backup firmware that runs the EXACT 3D A* path planner
//   (x, y, heading) onboard the ESP32 using the repository's default 122x122 cm
//   maze, C-space obstacle inflation, turn penalty, and Manhattan heuristic,
//   then executes waypoint navigation locally with safety interlocks.
//
// HARDWARE INTERFACE ASSUMPTIONS (VERIFY BEFORE PHYSICAL USE):
//   - Motor Driver : Generic dual H-bridge PWM + IN1 + IN2 interface (1 kHz).
//                    Physical IC identity (e.g., L293D vs L298N) must be
//                    confirmed on the robot chassis before powering motors.
//   - Encoders     : Dual single-channel photoelectric encoders on GPIO 34 & 35
//                    (input-only pins: NO internal pull-up/pull-down on ESP32;
//                    external pull-up required if open-collector; 5V->3.3V
//                    level shifting required if powered from 5V).
//   - Ultrasonics  : 3x independent HC-SR04 (Left, Center, Right) polled
//                    round-robin every 50 ms to avoid acoustic crosstalk.
//                    ALL 5V ECHO pins MUST use a 5V->3.3V level shifter or
//                    resistive voltage divider before connecting to ESP32.
//   - IMU          : GY-521 (MPU6050) polled via I2C (SDA=21, SCL=22).
//                    INT pin (optional GPIO 13) is NOT required.
//
// NAVIGATION SCOPE & LIMITATIONS:
//   - Static A* planning on known maze map (onboard ESP32).
//   - Online obstacle detection via 3x ultrasonic -> SAFE STOP on front threat.
//   - Dynamic replanning around newly discovered obstacles is NOT implemented.
//
// SAFETY INTERLOCKS:
//   - Motors strictly DISARMED on boot; zero autonomous motion on power-up.
//   - Requires explicit PLAN -> ARM -> GO sequence via Serial CLI.
//   - STOP / ESTOP immediately halt motors and disarm.
//   - Safe-stop on front obstacle, IMU failure, encoder stall, or motion timeout.
//
// SERIAL COMMANDS (115200 baud, Newline '\n'):
//   PLAN        : Run onboard 3D A* planner and print waypoints & headings
//   ARM         : Enable drive system (requires valid plan, healthy IMU, no fault)
//   GO          : Execute planned path autonomously (requires ARMED + valid plan)
//   STOP        : Controlled stop and disarm
//   ESTOP       : Emergency stop (latches FAULT_ESTOP; requires RESET to clear)
//   STATUS      : Print full system, planner, sensor, and safety diagnostics
//   RESET       : Clear faults, disarm motors, reset navigation & encoder state
//   CAL_IMU     : Recalibrate MPU6050 gyro bias while stationary & zero yaw
//   SENSORS     : Print live ultrasonic (L/C/R), IMU yaw, and encoder readings
//   MAP DEFAULT : Load repository default guide maze (122x122 cm, 4 walls)
//   MAP EMPTY   : Load empty 122x122 cm arena (no interior walls, for testing)
//   MAP BLOCKED : Load blocked test maze (for testing no-path handling)
//   HELP        : List available Serial commands
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// ============================================================================
// 1. HARDWARE PIN MAPPING (ESP32 DevKit 30-pin, Zero Pin Conflicts)
// ============================================================================
// Candidate wiring from hardware audit:
//   Channel A (25/26/27) & Channel B (14/32/33).
// Set SWAP_MOTOR_CHANNELS_FOR_CHASSIS to 0 to use candidate mapping literally
// (Left=25/26/27, Right=14/32/33), or 1 to match WASD polarity test on chassis
// (Left=14/33/32, Right=25/26/27). Verify wheel spin direction with wheels lifted!
#define SWAP_MOTOR_CHANNELS_FOR_CHASSIS 0

#if SWAP_MOTOR_CHANNELS_FOR_CHASSIS
  const uint8_t PIN_ML_PWM  = 14;
  const uint8_t PIN_ML_IN1  = 33;
  const uint8_t PIN_ML_IN2  = 32;
  const uint8_t PIN_MR_PWM  = 25;
  const uint8_t PIN_MR_IN1  = 26;
  const uint8_t PIN_MR_IN2  = 27;
#else
  const uint8_t PIN_ML_PWM  = 25; // Candidate: Motor Kiri ENA/PWM
  const uint8_t PIN_ML_IN1  = 26; // Candidate: Motor Kiri IN1
  const uint8_t PIN_ML_IN2  = 27; // Candidate: Motor Kiri IN2
  const uint8_t PIN_MR_PWM  = 14; // Candidate: Motor Kanan ENB/PWM
  const uint8_t PIN_MR_IN1  = 32; // Candidate: Motor Kanan IN3
  const uint8_t PIN_MR_IN2  = 33; // Candidate: Motor Kanan IN4
#endif

// Dual Photoelectric Encoders (GPIO 34 & 35 are input-only, NO internal pull-up)
const uint8_t PIN_ENC_L     = 34;
const uint8_t PIN_ENC_R     = 35;

// 3x Independent HC-SR04 Ultrasonic Sensors (5V ECHO -> level shift to 3.3V!)
const uint8_t PIN_US_L_TRIG = 16; // Left ultrasonic TRIG
const uint8_t PIN_US_L_ECHO = 17; // Left ultrasonic ECHO (level shifted)
const uint8_t PIN_US_C_TRIG = 18; // Center/Front ultrasonic TRIG
const uint8_t PIN_US_C_ECHO = 19; // Center/Front ultrasonic ECHO (level shifted)
const uint8_t PIN_US_R_TRIG = 23; // Right ultrasonic TRIG
const uint8_t PIN_US_R_ECHO = 4;  // Right ultrasonic ECHO (level shifted)

// GY-521 MPU6050 I2C (Polling mode; INT pin GPIO 13 not required)
const int8_t  PIN_I2C_SDA   = 21;
const int8_t  PIN_I2C_SCL   = 22;

// ============================================================================
// 2. CALIBRATION & PROVISIONAL ASSUMPTIONS (MUST CALIBRATE ON PHYSICAL ROBOT)
// ============================================================================
// Arena & Grid (Matches js/core/constants.js)
const float   ARENA_CM          = 122.0f;
const uint8_t CELL_CM           = 2;
const uint8_t GRID_N            = 61;     // ceil(122 / 2) = 61
const uint16_t GRID_CELLS       = GRID_N * GRID_N;       // 3,721
const uint16_t TOTAL_ASTAR_STATES = GRID_CELLS * 4;      // 14,884

// Robot Footprint & C-Space Safety Margin (Measured physical robot)
const float   ROBOT_WIDTH_CM    = 16.5f;
const float   ROBOT_LENGTH_CM   = 15.5f;
const float   SAFETY_MARGIN_CM  = 1.0f;   // safetyRadius = hypot(16.5,15.5)/2 + 1 = 12.32 cm

// Drivetrain & Encoder Calibration (Wheel & track measured; PPR still provisional)
const float   WHEEL_RADIUS_CM   = 3.0f;   // Measured diameter 6.0 cm -> radius 3.0 cm
const float   WHEELBASE_CM      = 14.0f;  // Measured center-to-center wheel track
const float   ENCODER_PPR       = 20.0f;  // Pulses per wheel revolution (post-gearbox, calibrate!)
const float   CM_PER_TICK       = (2.0f * 3.1415926f * WHEEL_RADIUS_CM) / ENCODER_PPR;
const float   ASTAR_TURN_PENALTY = 3.0f;  // Matches default params.tp = 3

// Verified on robot: turning LEFT (CCW) gave CW on GY-521 mount -> inverted (-1)
const int8_t  GYRO_Z_SIGN       = -1;

// Ultrasonic Mounting Angles (PROVISIONAL INITIAL ESTIMATES — measure physically)
const float   US_LEFT_ANGLE_DEG   =  40.0f;
const float   US_CENTER_ANGLE_DEG =   0.0f;
const float   US_RIGHT_ANGLE_DEG  = -40.0f;

// Ultrasonic Timing & Safety Thresholds
const uint32_t US_POLL_INTERVAL_MS = 50UL;    // 50 ms/sensor => 150 ms full cycle
const uint32_t US_PULSE_TIMEOUT_US = 12000UL; // ~205 cm max range
const uint32_t US_NOISE_MIN_US     = 120UL;   // < 2.0 cm echo treated as noise
const float    STOP_FRONT_OBS_CM   = 15.0f;   // Trigger stop & dynamic A* replan (cm)
const float    WARN_SIDE_OBS_CM    = 9.0f;    // Safe-stop threshold if side hits wall
const uint8_t  US_OBS_CONFIRM_HITS = 2;       // Consecutive readings before action
const uint8_t  US_FRONT_FAIL_LIMIT = 8;       // Consecutive invalid front reads -> fault
const uint8_t  MAX_REPLANS         = 5;       // Max dynamic A* replans per run

// Motor PWM, Breakaway Kickstart & Control Tuning (calibrated for fast 12V gearbox motors)
const uint32_t PWM_FREQ_HZ       = 1000UL;
const int16_t  KICK_PWM          = 100;   // Breakaway pulse PWM to overcome static deadband
const uint32_t KICK_MS           = 60UL;  // Duration of breakaway pulse from standstill
const int16_t  DRIVE_BASE_PWM    = 85;    // Cruise PWM after kickstart (0..255)
const int16_t  DRIVE_MAX_PWM     = 140;
const int16_t  TURN_MIN_PWM      = 75;    // Sustaining PWM after kickstart
const int16_t  TURN_MAX_PWM      = 98;
const float    TURN_SLOW_DEG     = 22.0f; // Enter pulse-and-coast below this error
const float    TURN_TOL_DEG      = 4.5f;  // Acceptable turn finish tolerance (deg)
const uint32_t TURN_PULSE_ON_MS  = 28UL;
const uint32_t TURN_PULSE_OFF_MS = 70UL;
const uint32_t TURN_SETTLE_MS    = 120UL;
uint32_t gMoveKickUntilMs = 0;

// Straight-line Heading + Dual-Encoder Sync PID (PROVISIONAL)
const float    KP_YAW            = 3.0f;
const float    KI_YAW            = 0.05f;
const float    KD_YAW            = 0.40f;
const float    KP_ENC            = 2.5f;
const float    KI_ENC            = 0.05f;
const float    KD_ENC            = 0.30f;

// Motion Safety Timeouts (Prevents runaway if wheels slip/stall or sensor fails)
const uint32_t TURN_TIMEOUT_MS         = 6000UL;  // Max time allowed for one pivot turn
const uint32_t SEG_MIN_TIMEOUT_MS      = 4000UL;  // Min timeout for any straight segment
const float    MIN_EXPECTED_SPEED_CMS  = 4.0f;    // Used to bound max segment time
const uint32_t ENCODER_STALL_MS        = 2500UL;  // Safe-stop if 0 ticks while moving

const uint32_t SERIAL_BAUD       = 115200UL;
const uint8_t  MAX_WAYPOINTS     = 64;

// ============================================================================
// 3. DEFAULT MAP, START, GOAL & DIRECTION TABLES (EXACT REPO PARITY)
// ============================================================================
// Matches js/core/constants.js:
//   DIRECTIONS = [0:Timur(+X), 1:Utara(+Y), 2:Barat(-X), 3:Selatan(-Y)]
const int8_t DIR_DX[4] = { 1, 0, -1,  0 };
const int8_t DIR_DY[4] = { 0, 1,  0, -1 };
const float  DIR_DEG[4] = { 0.0f, 90.0f, 180.0f, -90.0f };
const char*  DIR_NAME[4] = { "Timur(0)", "Utara(90)", "Barat(180)", "Selatan(-90)" };
const int16_t TURN_ANGLE_MAP[4] = { 0, 90, 180, -90 };

struct WallSegment {
  float x1, y1, x2, y2;
};

// Exact DEFAULT_WALL_SEGMENTS from js/core/constants.js
const WallSegment DEFAULT_WALLS[] = {
  {  0.0f, 90.0f,  32.0f, 90.0f },
  { 30.0f, 67.0f,  92.0f, 67.0f },
  { 30.0f, 35.0f,  30.0f, 67.0f },
  { 90.0f, 32.0f, 122.0f, 32.0f }
};
const uint8_t DEFAULT_WALL_COUNT = sizeof(DEFAULT_WALLS) / sizeof(DEFAULT_WALLS[0]);

// Blocked test wall (cuts across full arena so A* has no path)
const WallSegment BLOCKED_TEST_WALLS[] = {
  {  0.0f, 60.0f, 122.0f, 60.0f }
};
const uint8_t BLOCKED_TEST_WALL_COUNT = 1;

enum MapPreset : uint8_t { MAP_DEFAULT = 0, MAP_EMPTY = 1, MAP_BLOCKED = 2 };

// Default Start & Goal from js/core/constants.js
float   gStartXCm     = 108.0f; // Snaps to cell (54, 7) => (109.0, 15.0) cm
float   gStartYCm     = 15.0f;
uint8_t gStartHeading = 2;      // 2 = Barat (180 deg)
float   gGoalXCm      = 16.0f;  // Snaps to cell (8, 53) => (17.0, 107.0) cm
float   gGoalYCm      = 106.0f;
MapPreset gMapPreset  = MAP_DEFAULT;

// ============================================================================
// 4. DATA STRUCTURES & GLOBAL STATE
// ============================================================================
enum NavState : uint8_t {
  NAV_DISARMED = 0,
  NAV_ARMED_IDLE = 1,
  NAV_TURNING = 2,
  NAV_MOVING = 3,
  NAV_GOAL_REACHED = 4,
  NAV_FAULT_STOP = 5
};

enum SafetyFault : uint8_t {
  FAULT_NONE = 0,
  FAULT_ESTOP = 1,
  FAULT_OBSTACLE_FRONT = 2,
  FAULT_OBSTACLE_SIDE = 3,
  FAULT_SENSOR_INVALID = 4,
  FAULT_IMU = 5,
  FAULT_ENCODER_STALL = 6,
  FAULT_MOTION_TIMEOUT = 7,
  FAULT_NO_PLAN = 8,
  FAULT_NO_PATH = 9
};

enum UsReadingStatus : uint8_t {
  US_UNINITIALIZED = 0,
  US_VALID = 1,
  US_TIMEOUT = 2,
  US_NOISE = 3
};

struct UltrasonicChannel {
  uint8_t trigPin;
  uint8_t echoPin;
  float angleDeg;
  float distanceCm;
  UsReadingStatus status;
  uint32_t lastUpdateMs;
  uint8_t consecutiveBad;
};

struct Waypoint {
  float xCm;
  float yCm;
  uint8_t heading;
  float segDistCm;
  int16_t turnAngleDeg;
};

struct HeapNode {
  float f;
  uint16_t stateKey;
};

// Grid buffers (static: 2 * 3,721 B = 7.4 KB)
uint8_t gWallGrid[GRID_CELLS];
uint8_t gBlockedGrid[GRID_CELLS];

// Planned mission output
Waypoint gWaypoints[MAX_WAYPOINTS];
uint8_t  gWaypointCount = 0;
bool     gPlanValid = false;
float    gPlanTotalDistCm = 0.0f;
uint16_t gPlanExpandedNodes = 0;
uint32_t gPlanElapsedMs = 0;
uint8_t  gReplanCount = 0;

// Safety & Navigation state
NavState    gState = NAV_DISARMED;
SafetyFault gFault = FAULT_NONE;
bool        gArmed = false;
uint8_t     gActiveWpIdx = 1; // Waypoint 0 is Start; first target is index 1

float    gPosX = 109.0f;
float    gPosY = 15.0f;
float    gSegDistCm = 0.0f;
float    gTargetYawDeg = 180.0f;
int32_t  gSegStartL = 0;
int32_t  gSegStartR = 0;
uint32_t gPhaseStartMs = 0;
uint32_t gPhaseTimeoutMs = 0;
uint32_t gLastEncProgressMs = 0;
int32_t  gLastEncSum = 0;

// Turn & Straight PID state
uint32_t gTurnPulseMs = 0;
bool     gTurnPulseActive = false;
uint32_t gTurnSettleMs = 0;
float    gYawInt = 0.0f, gYawPrevErr = 0.0f;
float    gEncInt = 0.0f, gEncPrevErr = 0.0f;
uint32_t gLastPidUs = 0;

// Continuous odometry state
int32_t  gOdoPrevL = 0, gOdoPrevR = 0;
uint32_t gLastOdoMs = 0;
int16_t  gLastLPwm = 0, gLastRPwm = 0;

// Encoders (IRAM_ATTR ISRs + critical section)
portMUX_TYPE gEncMux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t gTicksL = 0;
volatile int32_t gTicksR = 0;
void IRAM_ATTR isrEncLeft()  { gTicksL++; }
void IRAM_ATTR isrEncRight() { gTicksR++; }

int32_t readTicksAtomic(volatile int32_t* ptr) {
  portENTER_CRITICAL(&gEncMux);
  int32_t v = *ptr;
  portEXIT_CRITICAL(&gEncMux);
  return v;
}

void resetEncodersAtomic() {
  portENTER_CRITICAL(&gEncMux);
  gTicksL = 0;
  gTicksR = 0;
  portEXIT_CRITICAL(&gEncMux);
  gSegStartL = 0;
  gSegStartR = 0;
  gOdoPrevL = 0;
  gOdoPrevR = 0;
  gLastEncSum = 0;
}

// MPU6050 IMU state
float    gGyroBias = 0.0f;
float    gYawDeg = 180.0f;
float    gYawRateDps = 0.0f;
uint32_t gLastImuUs = 0;
bool     gImuOk = false;
uint8_t  gImuFailCount = 0;

// 3x Ultrasonic state (0=Left, 1=Center, 2=Right)
UltrasonicChannel gUs[3] = {
  { PIN_US_L_TRIG, PIN_US_L_ECHO, US_LEFT_ANGLE_DEG,   999.0f, US_UNINITIALIZED, 0, 0 },
  { PIN_US_C_TRIG, PIN_US_C_ECHO, US_CENTER_ANGLE_DEG, 999.0f, US_UNINITIALIZED, 0, 0 },
  { PIN_US_R_TRIG, PIN_US_R_ECHO, US_RIGHT_ANGLE_DEG,  999.0f, US_UNINITIALIZED, 0, 0 }
};
uint8_t  gUsSlot = 0;
uint32_t gLastUsMs = 0;
uint8_t  gFrontObsHits = 0;
uint8_t  gSideObsHits = 0;

// Serial CLI buffer
char    gCliBuf[96];
uint8_t gCliLen = 0;
uint32_t gLastProgressLogMs = 0;

// ============================================================================
// 5. STRING HELPERS & MATH UTILITIES
// ============================================================================
const char* navStateStr(NavState s) {
  switch (s) {
    case NAV_DISARMED:     return "DISARMED";
    case NAV_ARMED_IDLE:   return "ARMED_IDLE";
    case NAV_TURNING:      return "TURNING";
    case NAV_MOVING:       return "MOVING";
    case NAV_GOAL_REACHED: return "GOAL_REACHED";
    default:               return "FAULT_STOP";
  }
}

const char* faultStr(SafetyFault f) {
  switch (f) {
    case FAULT_NONE:           return "NONE";
    case FAULT_ESTOP:          return "ESTOP";
    case FAULT_OBSTACLE_FRONT: return "OBSTACLE_FRONT";
    case FAULT_OBSTACLE_SIDE:  return "OBSTACLE_SIDE";
    case FAULT_SENSOR_INVALID: return "SENSOR_INVALID";
    case FAULT_IMU:            return "IMU_FAULT";
    case FAULT_ENCODER_STALL:  return "ENCODER_STALL";
    case FAULT_MOTION_TIMEOUT: return "MOTION_TIMEOUT";
    case FAULT_NO_PLAN:        return "NO_PLAN";
    case FAULT_NO_PATH:        return "NO_PATH";
    default:                   return "UNKNOWN";
  }
}

const char* usStatusStr(UsReadingStatus s) {
  switch (s) {
    case US_VALID:   return "VALID";
    case US_TIMEOUT: return "TIMEOUT";
    case US_NOISE:   return "NOISE";
    default:         return "INIT";
  }
}

float wrapDeg(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a <= -180.0f) a += 360.0f;
  return a;
}

// ============================================================================
// 6. MOTOR DRIVER & SAFETY STOP (Arduino-ESP32 Core 3.x LEDC)
// ============================================================================
void driveChannel(uint8_t pwmPin, uint8_t in1, uint8_t in2, int16_t cmd) {
  if (cmd > 255) cmd = 255;
  if (cmd < -255) cmd = -255;
  uint8_t mag = (uint8_t)abs(cmd);
  digitalWrite(in1, (cmd > 0) ? HIGH : LOW);
  digitalWrite(in2, (cmd < 0) ? HIGH : LOW);
  ledcWrite(pwmPin, mag);
}

void setMotors(int16_t lCmd, int16_t rCmd) {
  gLastLPwm = lCmd;
  gLastRPwm = rCmd;
  driveChannel(PIN_ML_PWM, PIN_ML_IN1, PIN_ML_IN2, lCmd);
  driveChannel(PIN_MR_PWM, PIN_MR_IN1, PIN_MR_IN2, rCmd);
}

void safeStop(SafetyFault fault, const char* reason = nullptr) {
  setMotors(0, 0);
  gArmed = false;
  if (fault != FAULT_NONE) {
    gFault = fault;
    gState = NAV_FAULT_STOP;
    Serial.print(F("[SAFE_STOP] Fault="));
    Serial.print(faultStr(fault));
    if (reason) {
      Serial.print(F(" | "));
      Serial.print(reason);
    }
    Serial.println();
  } else {
    gState = NAV_DISARMED;
  }
}

// ============================================================================
// 7. MPU6050 IMU DRIVER (I2C Polling, No INT Required)
// ============================================================================
bool readGyroZ(float& dps) {
  Wire.beginTransmission(0x68);
  Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)0x68, (uint8_t)2) < 2 || Wire.available() < 2) return false;
  int16_t raw = (int16_t)((Wire.read() << 8) | Wire.read());
  dps = (float)raw / 131.0f;
  return true;
}

bool calibrateImu(float resetYawDeg) {
  float sum = 0.0f;
  uint16_t ok = 0;
  for (uint16_t i = 0; i < 400; i++) {
    float d = 0.0f;
    if (readGyroZ(d)) {
      sum += d;
      ok++;
    }
    delay(2);
  }
  if (ok < 150) {
    gImuOk = false;
    return false;
  }
  gGyroBias = sum / (float)ok;
  gYawDeg = wrapDeg(resetYawDeg);
  gYawRateDps = 0.0f;
  gLastImuUs = micros();
  gImuFailCount = 0;
  gImuOk = true;
  return true;
}

bool initImu() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setTimeOut(50);
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0x00); // Wake MPU6050
  if (Wire.endTransmission() != 0) {
    gImuOk = false;
    return false;
  }
  return calibrateImu(DIR_DEG[gStartHeading]);
}

void updateImu() {
  float dps = 0.0f;
  if (!readGyroZ(dps)) {
    if (gImuFailCount < 10) gImuFailCount++;
    if (gImuFailCount >= 5) gImuOk = false;
    return;
  }
  gImuFailCount = 0;
  uint32_t now = micros();
  float rate = (dps - gGyroBias) * (float)GYRO_Z_SIGN;
  if (fabsf(rate) < 0.4f) rate = 0.0f;
  gYawRateDps = rate;
  gYawDeg = wrapDeg(gYawDeg + rate * ((float)(now - gLastImuUs) * 1e-6f));
  gLastImuUs = now;
  gImuOk = true;
}

// ============================================================================
// 8. THREE INDEPENDENT ULTRASONICS (ROUND-ROBIN: LEFT -> CENTER -> RIGHT)
// ============================================================================
void pollUltrasonicChannel(UltrasonicChannel& ch, uint32_t nowMs) {
  digitalWrite(ch.trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(ch.trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(ch.trigPin, LOW);

  unsigned long dur = pulseIn(ch.echoPin, HIGH, US_PULSE_TIMEOUT_US);
  ch.lastUpdateMs = nowMs;

  if (dur == 0UL) {
    ch.status = US_TIMEOUT;
    ch.distanceCm = 999.0f;
    if (ch.consecutiveBad < 255) ch.consecutiveBad++;
  } else if (dur < US_NOISE_MIN_US) {
    ch.status = US_NOISE;
    ch.distanceCm = 999.0f;
    if (ch.consecutiveBad < 255) ch.consecutiveBad++;
  } else {
    ch.status = US_VALID;
    ch.distanceCm = (float)dur * 0.0343f * 0.5f;
    ch.consecutiveBad = 0;
  }
}

void updateUltrasonics(uint32_t nowMs) {
  if (nowMs - gLastUsMs < US_POLL_INTERVAL_MS) return;
  gLastUsMs = nowMs;

  // Strict sequence: 0=Left -> 1=Center -> 2=Right (50 ms spacing)
  pollUltrasonicChannel(gUs[gUsSlot], nowMs);

  if (gUsSlot == 1) {
    // Center/Front sensor obstacle confirmation
    if (gUs[1].status == US_VALID && gUs[1].distanceCm < STOP_FRONT_OBS_CM) {
      if (gFrontObsHits < 10) gFrontObsHits++;
    } else if (gUs[1].status == US_VALID) {
      gFrontObsHits = 0;
    }
  } else {
    // Side sensors (Left/Right): track dangerously close wall contact
    bool sideClose = (gUs[0].status == US_VALID && gUs[0].distanceCm < WARN_SIDE_OBS_CM) ||
                     (gUs[2].status == US_VALID && gUs[2].distanceCm < WARN_SIDE_OBS_CM);
    if (sideClose) {
      if (gSideObsHits < 10) gSideObsHits++;
    } else {
      gSideObsHits = 0;
    }
  }

  gUsSlot = (gUsSlot + 1) % 3;
}

// ============================================================================
// 9. ONBOARD MAP RASTERIZATION, C-SPACE INFLATION & 3D A* PLANNER
// ============================================================================
void inflateCspaceFromWalls() {
  memset(gBlockedGrid, 0, sizeof(gBlockedGrid));
  // Exact computeSafetyRadius(rw, rl, mg) = hypot(rw, rl) / 2 + mg
  const float safetyRadius = hypotf(ROBOT_WIDTH_CM, ROBOT_LENGTH_CM) * 0.5f + SAFETY_MARGIN_CM;
  const float R = safetyRadius / (float)CELL_CM;
  const int   K = (int)ceilf(R) + 1;
  const float limit = R + 0.5f;

  for (int j = 0; j < GRID_N; j++) {
    float Y = ((float)j + 0.5f) * (float)CELL_CM;
    for (int i = 0; i < GRID_N; i++) {
      float X = ((float)i + 0.5f) * (float)CELL_CM;
      float edgeDist = fminf(fminf(X, Y), fminf(ARENA_CM - X, ARENA_CM - Y));
      if (edgeDist < safetyRadius) {
        gBlockedGrid[j * GRID_N + i] = 1;
      }
      if (gWallGrid[j * GRID_N + i]) {
        for (int b = -K; b <= K; b++) {
          int v = j + b;
          if (v < 0 || v >= GRID_N) continue;
          for (int a = -K; a <= K; a++) {
            int u = i + a;
            if (u < 0 || u >= GRID_N) continue;
            if (hypotf((float)a, (float)b) <= limit) {
              gBlockedGrid[v * GRID_N + u] = 1;
            }
          }
        }
      }
    }
  }
}

// Exact parity with js/core/grid.js (createPresetWall + computeBlockedGrid)
void buildMapAndCspace() {
  memset(gWallGrid, 0, sizeof(gWallGrid));

  const WallSegment* segs = nullptr;
  uint8_t segCount = 0;
  if (gMapPreset == MAP_DEFAULT) {
    segs = DEFAULT_WALLS;
    segCount = DEFAULT_WALL_COUNT;
  } else if (gMapPreset == MAP_BLOCKED) {
    segs = BLOCKED_TEST_WALLS;
    segCount = BLOCKED_TEST_WALL_COUNT;
  }

  const float halfCell = (float)CELL_CM * 0.5f;
  for (uint8_t s = 0; s < segCount; s++) {
    const WallSegment& w = segs[s];
    for (int j = 0; j < GRID_N; j++) {
      float Y = ((float)j + 0.5f) * (float)CELL_CM;
      if (Y < w.y1 - halfCell || Y >= w.y2 + halfCell) continue;
      for (int i = 0; i < GRID_N; i++) {
        float X = ((float)i + 0.5f) * (float)CELL_CM;
        if (X >= w.x1 - halfCell && X < w.x2 + halfCell) {
          gWallGrid[j * GRID_N + i] = 1;
        }
      }
    }
  }

  inflateCspaceFromWalls();
}

uint8_t nearestHeadingIndex(float yawDeg) {
  float w = wrapDeg(yawDeg);
  if (w >= -45.0f && w < 45.0f) return 0;   // Timur (0)
  if (w >= 45.0f && w < 135.0f) return 1;   // Utara (90)
  if (w >= -135.0f && w < -45.0f) return 3; // Selatan (-90)
  return 2;                                 // Barat (180)
}

void markObstacleInFront(float distCm) {
  float rad = gYawDeg * 0.01745329f;
  // Place obstacle at measured distance + half robot length ahead of center
  float obsDist = distCm + (ROBOT_LENGTH_CM * 0.5f);
  float ox = gPosX + obsDist * cosf(rad);
  float oy = gPosY + obsDist * sinf(rad);
  int ci = (int)floorf(ox / (float)CELL_CM);
  int cj = (int)floorf(oy / (float)CELL_CM);
  if (ci >= 0 && cj >= 0 && ci < GRID_N && cj < GRID_N) {
    gWallGrid[cj * GRID_N + ci] = 1;
    Serial.print(F("[REPLAN] Marked obstacle at cell ("));
    Serial.print(ci); Serial.print(','); Serial.print(cj);
    Serial.print(F(") ~(")); Serial.print(ox, 1); Serial.print(','); Serial.print(oy, 1);
    Serial.println(F(") cm"));
  }
}

// Binary min-heap helpers for onboard 3D A*
inline void heapPush(HeapNode* heap, uint16_t& len, uint16_t cap, float f, uint16_t key) {
  if (len >= cap) return;
  uint16_t i = len++;
  heap[i].f = f;
  heap[i].stateKey = key;
  while (i > 0) {
    uint16_t p = (i - 1) >> 1;
    if (heap[p].f <= heap[i].f) break;
    HeapNode tmp = heap[p];
    heap[p] = heap[i];
    heap[i] = tmp;
    i = p;
  }
}

inline HeapNode heapPop(HeapNode* heap, uint16_t& len) {
  HeapNode top = heap[0];
  HeapNode last = heap[--len];
  if (len > 0) {
    heap[0] = last;
    uint16_t i = 0;
    for (;;) {
      uint16_t m = i;
      uint16_t a = (uint16_t)(2 * i + 1);
      uint16_t b = (uint16_t)(a + 1);
      if (a < len && heap[a].f < heap[m].f) m = a;
      if (b < len && heap[b].f < heap[m].f) m = b;
      if (m == i) break;
      HeapNode tmp = heap[m];
      heap[m] = heap[i];
      heap[i] = tmp;
      i = m;
    }
  }
  return top;
}

// Exact 3D A* over (x, y, heading) matching js/core/astar.js + kinematics.js
bool runOnboardAstar(bool rebuildBaseMap = true, float useStartX = -1.0f, float useStartY = -1.0f, uint8_t useHeading = 255) {
  gPlanValid = false;
  gWaypointCount = 0;
  gPlanTotalDistCm = 0.0f;
  gPlanExpandedNodes = 0;

  uint32_t t0 = millis();
  if (rebuildBaseMap) buildMapAndCspace();
  else inflateCspaceFromWalls();

  float planStartX = (useStartX >= 0.0f) ? useStartX : gStartXCm;
  float planStartY = (useStartY >= 0.0f) ? useStartY : gStartYCm;
  uint8_t planHeading = (useHeading < 4) ? useHeading : gStartHeading;

  int sx = (int)floorf(planStartX / (float)CELL_CM);
  int sy = (int)floorf(planStartY / (float)CELL_CM);
  int gx = (int)floorf(gGoalXCm / (float)CELL_CM);
  int gy = (int)floorf(gGoalYCm / (float)CELL_CM);

  if (sx < 0 || sy < 0 || sx >= GRID_N || sy >= GRID_N ||
      gx < 0 || gy < 0 || gx >= GRID_N || gy >= GRID_N) {
    Serial.println(F("[PLAN ERROR] Start or Goal out of arena bounds."));
    return false;
  }
  if (!rebuildBaseMap) {
    // Allow replanning from robot's current cell even if inflation touches it
    gBlockedGrid[sy * GRID_N + sx] = 0;
  }
  if (gBlockedGrid[sy * GRID_N + sx] || gBlockedGrid[gy * GRID_N + gx]) {
    Serial.println(F("[PLAN ERROR] Start or Goal lies inside blocked C-space."));
    return false;
  }

  // Allocate temporary search buffers from ESP32 heap (~170 KB peak; freed immediately)
  const uint16_t HEAP_CAP = 8192;
  float*    gScore = (float*)malloc(sizeof(float) * TOTAL_ASTAR_STATES);
  int16_t*  parent = (int16_t*)malloc(sizeof(int16_t) * TOTAL_ASTAR_STATES);
  uint8_t*  closed = (uint8_t*)calloc(TOTAL_ASTAR_STATES, sizeof(uint8_t));
  HeapNode* heap   = (HeapNode*)malloc(sizeof(HeapNode) * HEAP_CAP);

  if (!gScore || !parent || !closed || !heap) {
    Serial.println(F("[PLAN ERROR] Out of ESP32 heap memory for A* buffers."));
    free(gScore); free(parent); free(closed); free(heap);
    return false;
  }

  for (uint16_t i = 0; i < TOTAL_ASTAR_STATES; i++) {
    gScore[i] = 1e9f;
    parent[i] = -1;
  }

  uint16_t heapLen = 0;
  uint16_t k0 = (uint16_t)((sy * GRID_N + sx) * 4 + (planHeading & 3));
  gScore[k0] = 0.0f;
  float h0 = (float)(abs(sx - gx) + abs(sy - gy));
  heapPush(heap, heapLen, HEAP_CAP, h0, k0);

  int32_t endState = -1;
  uint16_t expanded = 0;

  while (heapLen > 0) {
    HeapNode cur = heapPop(heap, heapLen);
    uint16_t k = cur.stateKey;
    if (closed[k]) continue;
    closed[k] = 1;
    expanded++;

    uint8_t d = (uint8_t)(k & 3);
    uint16_t c = (uint16_t)(k >> 2);
    int x = (int)(c % GRID_N);
    int y = (int)(c / GRID_N);

    if (x == gx && y == gy) {
      endState = (int32_t)k;
      break;
    }

    float curG = gScore[k];
    for (uint8_t nd = 0; nd < 4; nd++) {
      int nx = x + DIR_DX[nd];
      int ny = y + DIR_DY[nd];
      if (nx < 0 || ny < 0 || nx >= GRID_N || ny >= GRID_N) continue;
      if (gBlockedGrid[ny * GRID_N + nx]) continue;

      uint8_t dd = (uint8_t)((nd - d + 4) % 4);
      float turnCost = dd ? ASTAR_TURN_PENALTY * (dd == 2 ? 2.0f : 1.0f) : 0.0f;
      uint16_t nk = (uint16_t)((ny * GRID_N + nx) * 4 + nd);
      float nc = curG + 1.0f + turnCost;

      if (nc < gScore[nk]) {
        gScore[nk] = nc;
        parent[nk] = (int16_t)k;
        float nh = (float)(abs(nx - gx) + abs(ny - gy));
        heapPush(heap, heapLen, HEAP_CAP, nc + nh, nk);
      }
    }
  }

  gPlanExpandedNodes = expanded;
  gPlanElapsedMs = millis() - t0;

  if (endState < 0) {
    Serial.print(F("[PLAN ERROR] No valid path found (expanded="));
    Serial.print(expanded);
    Serial.println(F(")."));
    free(gScore); free(parent); free(closed); free(heap);
    return false;
  }

  // Reconstruct cell sequence into compact temporary array
  uint16_t pathLen = 0;
  for (int32_t k = endState; k >= 0; k = parent[k]) pathLen++;

  uint16_t* revStates = (uint16_t*)malloc(sizeof(uint16_t) * pathLen);
  if (!revStates) {
    Serial.println(F("[PLAN ERROR] Heap exhausted reconstructing path."));
    free(gScore); free(parent); free(closed); free(heap);
    return false;
  }

  uint16_t idx = pathLen;
  for (int32_t k = endState; k >= 0; k = parent[k]) {
    revStates[--idx] = (uint16_t)k;
  }

  // Extract orthogonal waypoints (exact parity with js/core/kinematics.js)
  auto stateToX = [](uint16_t st) -> float { return ((float)((st >> 2) % GRID_N) + 0.5f) * (float)CELL_CM; };
  auto stateToY = [](uint16_t st) -> float { return ((float)((st >> 2) / GRID_N) + 0.5f) * (float)CELL_CM; };

  gWaypoints[0].xCm = stateToX(revStates[0]);
  gWaypoints[0].yCm = stateToY(revStates[0]);
  gWaypoints[0].heading = planHeading;
  gWaypoints[0].segDistCm = 0.0f;
  gWaypoints[0].turnAngleDeg = 0;
  gWaypointCount = 1;

  for (uint16_t i = 1; i < pathLen; i++) {
    uint8_t curDir = (uint8_t)(revStates[i] & 3);
    bool isTurnOrEnd = (i == pathLen - 1) || (curDir != (uint8_t)(revStates[i + 1] & 3));
    if (isTurnOrEnd) {
      if (gWaypointCount >= MAX_WAYPOINTS) {
        Serial.println(F("[PLAN ERROR] Path exceeds MAX_WAYPOINTS."));
        free(revStates); free(gScore); free(parent); free(closed); free(heap);
        return false;
      }
      Waypoint& prev = gWaypoints[gWaypointCount - 1];
      Waypoint& wp   = gWaypoints[gWaypointCount];
      wp.xCm = stateToX(revStates[i]);
      wp.yCm = stateToY(revStates[i]);
      wp.heading = curDir;
      wp.segDistCm = hypotf(wp.xCm - prev.xCm, wp.yCm - prev.yCm);
      wp.turnAngleDeg = TURN_ANGLE_MAP[(wp.heading - prev.heading + 4) % 4];
      gPlanTotalDistCm += wp.segDistCm;
      gWaypointCount++;
    }
  }

  free(revStates);
  free(gScore);
  free(parent);
  free(closed);
  free(heap);

  gPlanValid = true;
  return true;
}

void printPlanSummary() {
  if (!gPlanValid) {
    Serial.println(F("[PLAN] No valid plan available."));
    return;
  }
  Serial.println(F("=== ONBOARD 3D A* PLAN RESULT ==="));
  Serial.print(F("Waypoints : ")); Serial.println(gWaypointCount);
  Serial.print(F("Total Dist: ")); Serial.print(gPlanTotalDistCm, 1); Serial.println(F(" cm"));
  Serial.print(F("Expanded  : ")); Serial.print(gPlanExpandedNodes);
  Serial.print(F(" states in ")); Serial.print(gPlanElapsedMs); Serial.println(F(" ms"));
  for (uint8_t i = 0; i < gWaypointCount; i++) {
    const Waypoint& w = gWaypoints[i];
    Serial.print(F("  WP[")); Serial.print(i); Serial.print(F("] ("));
    Serial.print(w.xCm, 1); Serial.print(F(", ")); Serial.print(w.yCm, 1);
    Serial.print(F(") cm | Hdg=")); Serial.print(DIR_NAME[w.heading]);
    Serial.print(F(" | Seg=")); Serial.print(w.segDistCm, 1);
    Serial.print(F(" cm | Turn=")); Serial.print(w.turnAngleDeg); Serial.println(F(" deg"));
  }
  Serial.println(F("================================="));
}

// ============================================================================
// 10. NAVIGATION EXECUTION & ODOMETRY
// ============================================================================
void resetStraightPid() {
  gYawInt = 0.0f; gYawPrevErr = 0.0f;
  gEncInt = 0.0f; gEncPrevErr = 0.0f;
  gLastPidUs = micros();
}

void updateOdometry(uint32_t nowMs) {
  if (nowMs - gLastOdoMs < 50UL) return;
  gLastOdoMs = nowMs;
  int32_t curL = readTicksAtomic(&gTicksL);
  int32_t curR = readTicksAtomic(&gTicksR);
  int32_t dL = curL - gOdoPrevL;
  int32_t dR = curR - gOdoPrevR;
  gOdoPrevL = curL;
  gOdoPrevR = curR;

  // Single-channel encoders cannot detect direction: skip integration during pivot turns
  if (gState == NAV_MOVING) {
    float ds = 0.5f * (float)(dL + dR) * CM_PER_TICK;
    if (ds != 0.0f) {
      float rad = gYawDeg * 0.01745329f;
      gPosX += ds * cosf(rad);
      gPosY += ds * sinf(rad);
    }
  }
}

void beginWaypointSegment(uint8_t wpIdx, uint32_t nowMs) {
  const Waypoint& target = gWaypoints[wpIdx];
  const Waypoint& prev   = gWaypoints[wpIdx - 1];
  gSegDistCm = target.segDistCm;
  gTargetYawDeg = DIR_DEG[target.heading];
  gSegStartL = readTicksAtomic(&gTicksL);
  gSegStartR = readTicksAtomic(&gTicksR);
  gTurnPulseActive = false;
  gTurnSettleMs = 0;
  gTurnPulseMs = nowMs;
  gPhaseStartMs = nowMs;
  gPhaseTimeoutMs = TURN_TIMEOUT_MS;
  gLastEncProgressMs = nowMs;
  gLastEncSum = gSegStartL + gSegStartR;
  gState = NAV_TURNING;

  Serial.print(F("[NAV] Segment ")); Serial.print(wpIdx);
  Serial.print(F(" (")); Serial.print(prev.xCm, 1); Serial.print(','); Serial.print(prev.yCm, 1);
  Serial.print(F(")->(")); Serial.print(target.xCm, 1); Serial.print(','); Serial.print(target.yCm, 1);
  Serial.print(F(") dist=")); Serial.print(gSegDistCm, 1);
  Serial.print(F(" cm targetYaw=")); Serial.println(gTargetYawDeg, 1);
}

void updateNavigation(uint32_t nowMs) {
  if (!gArmed || (gState != NAV_TURNING && gState != NAV_MOVING)) return;

  // Critical safety checks before every motor update
  if (!gImuOk) {
    safeStop(FAULT_IMU, "MPU6050 communication failed");
    return;
  }
  if (gFrontObsHits >= US_OBS_CONFIRM_HITS) {
    // Stop and attempt sequential dynamic A* replanning instead of immediate FAULT_STOP
    setMotors(0, 0);
    gFrontObsHits = 0;
    if (gReplanCount >= MAX_REPLANS) {
      safeStop(FAULT_OBSTACLE_FRONT, "Max dynamic replans reached");
      return;
    }
    gReplanCount++;
    Serial.print(F("[REPLAN] Obstacle detected at ")); Serial.print(gUs[1].distanceCm, 1);
    Serial.print(F(" cm (attempt ")); Serial.print(gReplanCount);
    Serial.print('/'); Serial.print(MAX_REPLANS); Serial.println(F(") — searching new A* path..."));
    markObstacleInFront(gUs[1].distanceCm);
    uint8_t curHdg = nearestHeadingIndex(gYawDeg);
    if (runOnboardAstar(false, gPosX, gPosY, curHdg) && gWaypointCount >= 2) {
      printPlanSummary();
      gActiveWpIdx = 1;
      beginWaypointSegment(gActiveWpIdx, millis());
    } else {
      safeStop(FAULT_NO_PATH, "No alternate path found around obstacle");
    }
    return;
  }
  if (gSideObsHits >= US_OBS_CONFIRM_HITS) {
    safeStop(FAULT_OBSTACLE_SIDE, "Side ultrasonic wall proximity below safe limit");
    return;
  }
  if (gUs[1].consecutiveBad >= US_FRONT_FAIL_LIMIT) {
    safeStop(FAULT_SENSOR_INVALID, "Front ultrasonic invalid/timeout repeatedly");
    return;
  }
  if (nowMs - gPhaseStartMs > gPhaseTimeoutMs) {
    safeStop(FAULT_MOTION_TIMEOUT, (gState == NAV_TURNING) ? "Pivot turn exceeded timeout" : "Straight segment exceeded timeout");
    return;
  }

  if (gState == NAV_TURNING) {
    float err = wrapDeg(gTargetYawDeg - gYawDeg);
    if (fabsf(err) <= TURN_TOL_DEG) {
      setMotors(0, 0);
      gTurnPulseActive = false;
      if (gTurnSettleMs == 0) gTurnSettleMs = nowMs;
      if (nowMs - gTurnSettleMs >= TURN_SETTLE_MS) {
        gTurnSettleMs = 0;
        gSegStartL = readTicksAtomic(&gTicksL);
        gSegStartR = readTicksAtomic(&gTicksR);
        gLastEncSum = gSegStartL + gSegStartR;
        gLastEncProgressMs = nowMs;
        gPhaseStartMs = nowMs;
        uint32_t calcTo = (uint32_t)((gSegDistCm / MIN_EXPECTED_SPEED_CMS) * 1000.0f) + 3000UL;
        gPhaseTimeoutMs = (calcTo > SEG_MIN_TIMEOUT_MS) ? calcTo : SEG_MIN_TIMEOUT_MS;
        resetStraightPid();
        gMoveKickUntilMs = nowMs + KICK_MS;
        gState = NAV_MOVING;
      }
    } else {
      gTurnSettleMs = 0;
      int8_t dir = (err > 0.0f) ? 1 : -1;
      float absErr = fabsf(err);
      if (absErr > TURN_SLOW_DEG) {
        float frac = constrain((absErr - TURN_SLOW_DEG) / 68.0f, 0.0f, 1.0f);
        int16_t p = (int16_t)(TURN_MIN_PWM + frac * (float)(TURN_MAX_PWM - TURN_MIN_PWM));
        setMotors(-dir * p, dir * p);
        gTurnPulseActive = true;
        gTurnPulseMs = nowMs;
      } else {
        uint32_t waitMs = gTurnPulseActive ? TURN_PULSE_ON_MS : TURN_PULSE_OFF_MS;
        if (nowMs - gTurnPulseMs >= waitMs) {
          gTurnPulseActive = !gTurnPulseActive;
          gTurnPulseMs = nowMs;
        }
        if (gTurnPulseActive) setMotors(-dir * TURN_MIN_PWM, dir * TURN_MIN_PWM);
        else setMotors(0, 0);
      }
    }
  } else if (gState == NAV_MOVING) {
    int32_t curL = readTicksAtomic(&gTicksL);
    int32_t curR = readTicksAtomic(&gTicksR);
    int32_t dL = curL - gSegStartL;
    int32_t dR = curR - gSegStartR;

    // Encoder stall detection (prevents blind driving if encoders or motors fail)
    int32_t encSum = curL + curR;
    if (encSum != gLastEncSum) {
      gLastEncSum = encSum;
      gLastEncProgressMs = nowMs;
    } else if (nowMs - gLastEncProgressMs > ENCODER_STALL_MS) {
      safeStop(FAULT_ENCODER_STALL, "No encoder ticks detected while driving");
      return;
    }

    float traveledCm = 0.5f * (float)(dL + dR) * CM_PER_TICK;
    if (traveledCm >= gSegDistCm) {
      gActiveWpIdx++;
      if (gActiveWpIdx >= gWaypointCount) {
        setMotors(0, 0);
        gArmed = false;
        gState = NAV_GOAL_REACHED;
        Serial.println(F("[NAV] GOAL_REACHED! Motors stopped and disarmed."));
      } else {
        beginWaypointSegment(gActiveWpIdx, nowMs);
      }
      return;
    }

    uint32_t nowUs = micros();
    float dt = (float)(nowUs - gLastPidUs) * 1e-6f;
    if (dt < 0.001f) dt = 0.001f;
    if (dt > 0.1f) dt = 0.1f;
    gLastPidUs = nowUs;

    // 1. Heading PID (MPU6050 yaw)
    float errYaw = wrapDeg(gTargetYawDeg - gYawDeg);
    gYawInt = constrain(gYawInt + errYaw * dt, -30.0f, 30.0f);
    float dYaw = (errYaw - gYawPrevErr) / dt;
    gYawPrevErr = errYaw;
    float uYaw = KP_YAW * errYaw + KI_YAW * gYawInt + KD_YAW * dYaw;

    // 2. Dual-Encoder Sync PID (disabled automatically if one channel reads 0)
    float uEnc = 0.0f;
    bool oneEncoderDead = ((dL + dR) >= 6) && (dL == 0 || dR == 0);
    if (!oneEncoderDead) {
      float errEnc = (float)(dL - dR);
      gEncInt = constrain(gEncInt + errEnc * dt, -20.0f, 20.0f);
      float dEnc = (errEnc - gEncPrevErr) / dt;
      gEncPrevErr = errEnc;
      uEnc = constrain(KP_ENC * errEnc + KI_ENC * gEncInt + KD_ENC * dEnc, -55.0f, 55.0f);
    }

    int16_t basePwm = ((long)(nowMs - gMoveKickUntilMs) < 0) ? KICK_PWM : DRIVE_BASE_PWM;
    int16_t corr = (int16_t)constrain(uYaw + uEnc, -60.0f, 60.0f);
    int16_t lPwm = constrain(basePwm - corr, -DRIVE_MAX_PWM, DRIVE_MAX_PWM);
    int16_t rPwm = constrain(basePwm + corr, -DRIVE_MAX_PWM, DRIVE_MAX_PWM);
    setMotors(lPwm, rPwm);
  }
}

// ============================================================================
// 11. SERIAL DIAGNOSTICS & OPERATOR COMMAND INTERFACE (100% OFFLINE)
// ============================================================================
void printSensors() {
  int32_t eL = readTicksAtomic(&gTicksL);
  int32_t eR = readTicksAtomic(&gTicksR);
  Serial.print(F("[SENSORS] US L=")); Serial.print(gUs[0].distanceCm, 1); Serial.print('('); Serial.print(usStatusStr(gUs[0].status)); Serial.print(')');
  Serial.print(F(" C=")); Serial.print(gUs[1].distanceCm, 1); Serial.print('('); Serial.print(usStatusStr(gUs[1].status)); Serial.print(')');
  Serial.print(F(" R=")); Serial.print(gUs[2].distanceCm, 1); Serial.print('('); Serial.print(usStatusStr(gUs[2].status)); Serial.print(')');
  Serial.print(F(" | IMU=")); Serial.print(gImuOk ? F("OK") : F("FAULT"));
  Serial.print(F(" Yaw=")); Serial.print(gYawDeg, 1);
  Serial.print(F(" deg | Enc L=")); Serial.print(eL);
  Serial.print(F(" R=")); Serial.println(eR);
}

void printStatus() {
  Serial.println(F("=== OFFLINE A* ROBOT STATUS ==="));
  Serial.print(F("State   : ")); Serial.print(navStateStr(gState));
  Serial.print(F(" | Armed=")); Serial.print(gArmed ? F("YES") : F("NO"));
  Serial.print(F(" | Fault=")); Serial.println(faultStr(gFault));
  Serial.print(F("Plan    : ")); Serial.print(gPlanValid ? F("VALID") : F("NONE"));
  Serial.print(F(" | WPs=")); Serial.print(gWaypointCount);
  Serial.print(F(" | ActiveWP=")); Serial.print(gActiveWpIdx);
  Serial.print(F(" | Map=")); Serial.println(gMapPreset == MAP_DEFAULT ? F("DEFAULT") : (gMapPreset == MAP_EMPTY ? F("EMPTY") : F("BLOCKED")));
  Serial.print(F("Pose    : (")); Serial.print(gPosX, 1); Serial.print(F(", ")); Serial.print(gPosY, 1);
  Serial.print(F(") cm | Yaw=")); Serial.print(gYawDeg, 1);
  Serial.print(F(" deg | PWM L=")); Serial.print(gLastLPwm); Serial.print(F(" R=")); Serial.println(gLastRPwm);
  printSensors();
  Serial.println(F("==============================="));
}

void printHelp() {
  Serial.println(F("Commands: PLAN | ARM | GO | STOP | ESTOP | STATUS | RESET | CAL_IMU | SENSORS | MAP DEFAULT | MAP EMPTY | MAP BLOCKED | HELP"));
}

void handleSerialCommand(char* raw) {
  // Trim trailing whitespace & uppercase in place
  size_t n = strlen(raw);
  while (n > 0 && (raw[n - 1] == ' ' || raw[n - 1] == '\t' || raw[n - 1] == '\r')) raw[--n] = '\0';
  if (n == 0) return;
  for (size_t i = 0; i < n; i++) {
    if (raw[i] >= 'a' && raw[i] <= 'z') raw[i] = (char)(raw[i] - 'a' + 'A');
  }

  if (strcmp(raw, "ESTOP") == 0 || strcmp(raw, "E-STOP") == 0) {
    safeStop(FAULT_ESTOP, "Operator ESTOP command");
    return;
  }
  if (strcmp(raw, "STOP") == 0) {
    safeStop(FAULT_NONE);
    Serial.println(F("[OK] Stopped and disarmed."));
    return;
  }
  if (strcmp(raw, "STATUS") == 0) {
    printStatus();
    return;
  }
  if (strcmp(raw, "SENSORS") == 0) {
    printSensors();
    return;
  }
  if (strcmp(raw, "HELP") == 0) {
    printHelp();
    return;
  }
  if (strcmp(raw, "RESET") == 0) {
    safeStop(FAULT_NONE);
    gFault = FAULT_NONE;
    gFrontObsHits = 0;
    gSideObsHits = 0;
    gReplanCount = 0;
    gUs[0].consecutiveBad = 0;
    gUs[1].consecutiveBad = 0;
    gUs[2].consecutiveBad = 0;
    resetEncodersAtomic();
    gActiveWpIdx = 1;
    if (gPlanValid && gWaypointCount > 0) {
      gPosX = gWaypoints[0].xCm;
      gPosY = gWaypoints[0].yCm;
    } else {
      gPosX = gStartXCm;
      gPosY = gStartYCm;
    }
    Serial.println(F("[OK] Faults cleared, encoders & navigation state reset (DISARMED)."));
    return;
  }
  if (strcmp(raw, "PLAN") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING) {
      Serial.println(F("[ERR] Stop robot before running PLAN."));
      return;
    }
    if (runOnboardAstar()) {
      gPosX = gWaypoints[0].xCm;
      gPosY = gWaypoints[0].yCm;
      gActiveWpIdx = 1;
      printPlanSummary();
    }
    return;
  }
  if (strcmp(raw, "ARM") == 0) {
    if (gFault != FAULT_NONE) {
      Serial.println(F("[ERR] Active fault present. Run RESET before ARM."));
      return;
    }
    if (!gImuOk) {
      Serial.println(F("[ERR] MPU6050 IMU offline. Check I2C wiring or run CAL_IMU."));
      return;
    }
    if (!gPlanValid || gWaypointCount < 2) {
      Serial.println(F("[ERR] No valid multi-waypoint plan. Run PLAN first."));
      return;
    }
    gArmed = true;
    gState = NAV_ARMED_IDLE;
    Serial.println(F("[OK] Robot ARMED (idle). Send GO to start autonomous run."));
    return;
  }
  if (strcmp(raw, "GO") == 0) {
    if (!gArmed || gFault != FAULT_NONE) {
      Serial.println(F("[ERR] Robot must be ARMED with FAULT=NONE before GO."));
      return;
    }
    if (!gPlanValid || gWaypointCount < 2) {
      safeStop(FAULT_NO_PLAN, "GO requested without valid plan");
      return;
    }
    if (!gImuOk) {
      safeStop(FAULT_IMU, "IMU unhealthy at GO");
      return;
    }
    gPosX = gWaypoints[0].xCm;
    gPosY = gWaypoints[0].yCm;
    gOdoPrevL = readTicksAtomic(&gTicksL);
    gOdoPrevR = readTicksAtomic(&gTicksR);
    gActiveWpIdx = 1;
    beginWaypointSegment(gActiveWpIdx, millis());
    return;
  }
  if (strcmp(raw, "CAL_IMU") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING) {
      Serial.println(F("[ERR] Stop robot before calibrating IMU."));
      return;
    }
    Serial.println(F("[IMU] Calibrating bias (~0.8 s)... keep robot completely still."));
    if (calibrateImu(DIR_DEG[gStartHeading])) {
      Serial.print(F("[OK] IMU calibrated. Yaw zeroed to "));
      Serial.print(gYawDeg, 1); Serial.println(F(" deg."));
    } else {
      Serial.println(F("[ERR] IMU calibration failed (MPU6050 not responding)."));
    }
    return;
  }
  if (strcmp(raw, "MAP DEFAULT") == 0) {
    gMapPreset = MAP_DEFAULT; gPlanValid = false;
    Serial.println(F("[OK] Map set to DEFAULT guide maze. Run PLAN."));
    return;
  }
  if (strcmp(raw, "MAP EMPTY") == 0) {
    gMapPreset = MAP_EMPTY; gPlanValid = false;
    Serial.println(F("[OK] Map set to EMPTY arena. Run PLAN."));
    return;
  }
  if (strcmp(raw, "MAP BLOCKED") == 0) {
    gMapPreset = MAP_BLOCKED; gPlanValid = false;
    Serial.println(F("[OK] Map set to BLOCKED test maze. Run PLAN."));
    return;
  }

  Serial.print(F("[ERR] Unknown command: ")); Serial.println(raw);
  printHelp();
}

void pollSerialCli() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      gCliBuf[gCliLen] = '\0';
      handleSerialCommand(gCliBuf);
      gCliLen = 0;
    } else if (gCliLen < sizeof(gCliBuf) - 1) {
      gCliBuf[gCliLen++] = c;
    }
  }
}

// ============================================================================
// 12. SETUP & MAIN LOOP
// ============================================================================
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(200);

  // Motor driver outputs (Arduino-ESP32 Core 3.x LEDC API) — strictly OFF on boot
  ledcAttach(PIN_ML_PWM, PWM_FREQ_HZ, 8); ledcWrite(PIN_ML_PWM, 0);
  ledcAttach(PIN_MR_PWM, PWM_FREQ_HZ, 8); ledcWrite(PIN_MR_PWM, 0);
  pinMode(PIN_ML_IN1, OUTPUT); digitalWrite(PIN_ML_IN1, LOW);
  pinMode(PIN_ML_IN2, OUTPUT); digitalWrite(PIN_ML_IN2, LOW);
  pinMode(PIN_MR_IN1, OUTPUT); digitalWrite(PIN_MR_IN1, LOW);
  pinMode(PIN_MR_IN2, OUTPUT); digitalWrite(PIN_MR_IN2, LOW);
  setMotors(0, 0);

  // 3x Independent Ultrasonic pins
  for (uint8_t i = 0; i < 3; i++) {
    pinMode(gUs[i].trigPin, OUTPUT);
    digitalWrite(gUs[i].trigPin, LOW);
    pinMode(gUs[i].echoPin, INPUT);
  }

  // Dual Encoders (GPIO 34 & 35 are input-only: INPUT mode, external pull-up if needed)
  pinMode(PIN_ENC_L, INPUT);
  pinMode(PIN_ENC_R, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L), isrEncLeft, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R), isrEncRight, RISING);

  Serial.println();
  Serial.println(F("================================================="));
  Serial.println(F(" A* ROBOT PLANNER — OFFLINE AUTONOMOUS FALLBACK "));
  Serial.println(F("================================================="));
  Serial.println(F("[SAFETY] Motors DISARMED on boot. No auto-motion."));

  bool imuReady = initImu();
  Serial.print(F("[BOOT] MPU6050 IMU: "));
  Serial.println(imuReady ? F("OK (calibrated)") : F("OFFLINE / CHECK I2C"));

  printHelp();
}

void loop() {
  uint32_t nowMs = millis();
  pollSerialCli();
  updateImu();
  updateOdometry(nowMs);
  updateUltrasonics(nowMs);
  updateNavigation(nowMs);

  // Periodic lightweight progress log only while actively moving/turning
  if (gArmed && (gState == NAV_TURNING || gState == NAV_MOVING) && (nowMs - gLastProgressLogMs >= 500UL)) {
    gLastProgressLogMs = nowMs;
    Serial.print(F("[RUN] ")); Serial.print(navStateStr(gState));
    Serial.print(F(" WP=")); Serial.print(gActiveWpIdx);
    Serial.print(F(" Pose=(")); Serial.print(gPosX, 1); Serial.print(','); Serial.print(gPosY, 1);
    Serial.print(F(") Yaw=")); Serial.print(gYawDeg, 1);
    Serial.print(F(" US(L/C/R)=")); Serial.print(gUs[0].distanceCm, 1); Serial.print('/');
    Serial.print(gUs[1].distanceCm, 1); Serial.print('/'); Serial.println(gUs[2].distanceCm, 1);
  }
}
