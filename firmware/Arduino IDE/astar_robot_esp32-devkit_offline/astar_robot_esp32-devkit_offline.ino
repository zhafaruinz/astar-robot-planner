// ============================================================================
// A* ROBOT PLANNER â€” ESP32 OFFLINE SERIAL FIRMWARE (No Wi-Fi / No MQTT)
// Target Board : ESP32 Dev Module (Xtensa Dual-Core)
// Framework    : Arduino-ESP32 3.x | FQBN: esp32:esp32:esp32
// Usage        : Buka Serial Monitor @ 115200 baud, ketik HELP lalu Enter.
// SAFETY       : Motors DISABLED on boot. Ketik A (ARM) lalu G (GO).
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>
#include "encoder_isr.h"

#define FW_VERSION "4.1.0-OFFLINE"
#define TARGET_MCU "ESP32"
#define TARGET_BOARD "esp32-devkit"
#define MQTT_PROTO_VER "1.0"

#define DRIVER_MODE_PWM_DIR 1
#define DRIVER_MODE_DUAL_PWM 2
#define ACTIVE_DRIVER_MODE DRIVER_MODE_PWM_DIR
#define HAS_MOTOR_STBY 0
#define HAS_TRIPLE_ULTRASONIC 1
#define SINGLE_ENCODER_RIGHT 0
// Verified on robot: turning LEFT (CCW) gave CW on GY-521 mount -> inverted (-1)
#define GYRO_Z_SIGN -1
// 1 = Time-based straight distance (calibrated 7 cm / 250 ms = 28 cm/s @ PWM 85) + MPU6050 heading lock
// 0 = Encoder-based straight distance + dual-encoder sync PID
#define USE_TIME_BASED_NAV 1

// --- BOARD-SPECIFIC PIN CONFIGURATION (Verify before flashing!) ---
const uint8_t PIN_ENC_L   = 34;
const uint8_t PIN_ENC_R   = 35;
const uint8_t PIN_ML_PWM  = 14;
const uint8_t PIN_ML_IN1  = 33;
const uint8_t PIN_ML_IN2  = 32;
const uint8_t PIN_MR_PWM  = 25;
const uint8_t PIN_MR_IN1  = 26;
const uint8_t PIN_MR_IN2  = 27;
const uint8_t PIN_MOTOR_STBY = 255;
const uint8_t PIN_US_TRIG = 18;
const uint8_t PIN_US_ECHO = 19;
#if HAS_TRIPLE_ULTRASONIC
const uint8_t PIN_US_L_TRIG = 16;
const uint8_t PIN_US_L_ECHO = 17;
const uint8_t PIN_US_R_TRIG = 23;
const uint8_t PIN_US_R_ECHO = 4;
#endif
const int8_t  PIN_I2C_SDA = 21;
const int8_t  PIN_I2C_SCL = 22;

// --- PROVISIONAL ROBOT & SAFETY PARAMETERS ---
// ENCODER MODE: Single-channel RISING ISR only (NOT quadrature A/B; direction not decoded).
// PPR must be calibrated at the wheel shaft (post-gearbox): CM_PER_TICK = (2 * pi * WHEEL_R_CM) / PPR.
const float WHEEL_R_CM    = 3.00f;
const float CM_PER_TICK   = (2.0f * 3.1415926f * WHEEL_R_CM) / 20.0f;
const float STOP_OBS_CM_DEFAULT = 10.0f;
float gStopObsCm = STOP_OBS_CM_DEFAULT; // Hard halt during the final straight stage
const float BACKUP_TRIGGER_CM_DEFAULT = 5.0f;
float gBackupTriggerCm = BACKUP_TRIGGER_CM_DEFAULT; // Live-tunable via MQTT SET_BACKUP_TRIGGER
const float BACKUP_DISTANCE_CM_DEFAULT = 2.0f;
float gBackupTargetCm = BACKUP_DISTANCE_CM_DEFAULT; // Requested reverse travel before clearance may complete
const float FRONT_TURN_CM = 14.0f;  // Primary front-wall trigger distance before turning (cm)
const float OPEN_SIDE_CM  = 25.0f;  // Side ultrasonic opening threshold for turn-assist (cm)
const float SIDE_ASSIST_MAX_CM = 18.0f; // Max extra distance to wait for ultrasonic trigger (cm)
const int16_t MIN_PWM     = 90;
const int16_t MAX_PWM     = 200;
const uint32_t COMM_TO_MS = 5000UL;
const uint32_t HOST_CMD_TO_MS = 30000UL;
const uint32_t BAUD_RATE  = 115200UL;
const uint8_t MAX_WAYPOINTS = 48;
const uint8_t MAX_WAYPOINTS_PER_CHUNK = 6;

// --- STRAIGHT-LINE PID CONSTANTS (Tunable on physical floor) ---
const float KP_YAW = 3.0f;   // Heading proportional gain (MPU6050 yaw)
const float KI_YAW = 0.05f;  // Heading integral gain (anti-windup clamped)
const float KD_YAW = 0.40f;  // Heading derivative damping
const float KP_ENC = 2.5f;   // Dual-encoder sync gain (equalizes Left vs Right pulses)
const float KI_ENC = 0.05f;
const float KD_ENC = 0.30f;
const float KP_WALL = 1.4f;  // Side ultrasonic wall-centering gain (prioritized over IMU inside corridors)
const float WALL_MAX_CM = 42.0f;
const float WALL_REPEL_CM = 16.0f;

// --- PIVOT TURN CONTROL (Linear scaling + pulse-and-coast near target to prevent overshoot/wobble) ---
const int16_t  KICK_PWM         = 155;   // Breakaway pulse PWM to overcome static deadband
const uint32_t KICK_MS          = 60UL;  // Breakaway pulse duration from standstill
const int16_t  DRIVE_CRUISE_PWM = 115;   // Straight cruise PWM after kickstart
const float    STRAIGHT_CM_PER_SEC = 23.0f; // Calibrated default straight scale (cm/s)
float          gStraightCmPerSec   = STRAIGHT_CM_PER_SEC; // Live-tunable via MQTT SET_SPEED
const float TURN_SCALE      = 0.60f;  // Linear turn PWM ratio relative to cruise PWM
const float TURN_SLOW_DEG   = 22.0f;  // Enter pulse-and-coast braking zone below this error (deg)
const float TURN_TOL_DEG    = 4.0f;   // Require a tighter final heading before advancing
const float TURN_BRAKE_LOOKAHEAD_SEC = 0.10f; // Predict coast angle from measured yaw rate
const float TURN_RATE_SETTLE_DPS = 8.0f;     // Heading must be nearly stationary before advancing
const int16_t TURN_MIN_PWM  = 115;    // Sustaining PWM after breakaway
const int16_t TURN_MAX_PWM  = 120;
// Runtime motor & turn tuning (live-tunable via MQTT SET_TUNING and persisted to ESP32 NVS via SAVE_PRESET)
int16_t gKickPwm    = KICK_PWM;
int16_t gCruisePwm  = DRIVE_CRUISE_PWM;
float   gTurnScale  = TURN_SCALE;
int16_t gTurnMinPwm = TURN_MIN_PWM;
int16_t gTurnMaxPwm = TURN_MAX_PWM;
const uint32_t TURN_PULSE_ON_MS  = 28UL;
const uint32_t TURN_PULSE_OFF_MS = 70UL;
const uint32_t TURN_SETTLE_MS    = 180UL;
uint32_t gTurnPulseMs = 0;
bool gTurnPulseActive = false;
uint32_t gTurnSettleMs = 0;
uint32_t gTurnStallMs = 0;
float    gTurnBestErr = 180.0f;
int16_t  gTurnStallBoost = 0;
uint32_t gMoveKickUntilMs = 0;
uint32_t gMoveStartMs = 0;
uint32_t gBackupStartMs = 0;
uint32_t gBackupLastFrontSampleMs = 0;
const float    BACKUP_CLEAR_CM = 12.0f; // Required front clearance before resuming navigation
const uint32_t BACKUP_STOP_MS  = 120UL; // Confirm motor stop before reversing
const uint32_t BACKUP_KICK_MS  = 90UL;  // Reverse breakaway pulse after the stop interval
const float BACKUP_MIN_DISTANCE_CM = 2.0f;
const float BACKUP_MAX_DISTANCE_CM = 18.0f; // Allow clearance even when the bumper begins almost against the wall
const float POST_BACKUP_PROBE_CM = 2.5f; // Short forward check after reverse clearance
const uint8_t BACKUP_CLEAR_HITS_REQUIRED = 2;
const uint32_t BACKUP_MAX_MS   = 1600UL; // Time guard if odometry or range confirmation stalls
const float    FINAL_BRAKE_DISTANCE_CM = 10.0f;
const int16_t  FINAL_APPROACH_MIN_PWM = 70; // Conservative crawl; calibrate on the actual floor
uint32_t gManualKickUntilMs = 0;
int16_t  gManualTargetL = 0, gManualTargetR = 0;

// --- PLATFORM-INDEPENDENT ROBOTICS CORE TYPES ---
enum NavState : uint8_t { NAV_DISARMED=0, NAV_ARMED_IDLE=1, NAV_TURNING=2, NAV_MOVING=3, NAV_GOAL_REACHED=4, NAV_FAULT_STOP=5, NAV_MANUAL=6, NAV_BACKUP=7 };
enum SafetyFault : uint8_t { FAULT_NONE=0, FAULT_ESTOP=1, FAULT_COMM_TIMEOUT=2, FAULT_OBSTACLE=3, FAULT_IMU=4, FAULT_MQTT_LOST=5 };
struct Waypoint2D { float xCm; float yCm; };

const char* navStateName(NavState s) {
  switch (s) {
    case NAV_DISARMED: return "DISARMED";
    case NAV_ARMED_IDLE: return "ARMED_IDLE";
    case NAV_TURNING: return "TURNING";
    case NAV_MOVING: return "MOVING";
    case NAV_GOAL_REACHED: return "GOAL_REACHED";
    case NAV_MANUAL: return "MANUAL";
    case NAV_BACKUP: return "BACKUP";
    default: return "FAULT_STOP";
  }
}

const char* faultName(SafetyFault f) {
  switch (f) {
    case FAULT_NONE: return "NONE";
    case FAULT_ESTOP: return "ESTOP";
    case FAULT_COMM_TIMEOUT: return "COMM_TIMEOUT";
    case FAULT_OBSTACLE: return "OBSTACLE";
    case FAULT_IMU: return "IMU_FAULT";
    case FAULT_MQTT_LOST: return "MQTT_DISCONNECTED";
    default: return "UNKNOWN";
  }
}

// --- PLATFORM ADAPTER: ESPRESSIF ARDUINO-ESP32 3.x (ESP32) ---
namespace hal {
  inline portMUX_TYPE gEncMux = portMUX_INITIALIZER_UNLOCKED;
  inline void initPwmPin(uint8_t pin, uint32_t freqHz) { ledcAttach(pin, freqHz, 8); ledcWrite(pin, 0); }
  inline void writePwm(uint8_t pin, uint8_t d) { ledcWrite(pin, d); }
  inline void initDigitalOut(uint8_t pin) { pinMode(pin, OUTPUT); digitalWrite(pin, LOW); }
  inline void initDigitalIn(uint8_t pin, uint8_t mode = INPUT) { pinMode(pin, mode); }
  inline void writeDigital(uint8_t pin, bool h) { digitalWrite(pin, h ? HIGH : LOW); }
  inline void initI2C(int8_t sda, int8_t scl) { Wire.begin(sda, scl); }
  inline void attachEncoderIsr(uint8_t pin, void (*isr)()) { pinMode(pin, INPUT); attachInterrupt(digitalPinToInterrupt(pin), isr, RISING); }
  inline int32_t readAtomicInt32(volatile int32_t* ptr) { portENTER_CRITICAL(&gEncMux); int32_t v = *ptr; portEXIT_CRITICAL(&gEncMux); return v; }
}

// --- MISSION BUFFER (INITIALIZED FROM A* PLANNER, UPDATABLE VIA MQTT MISSION TRANSFER) ---
Waypoint2D gWaypoints[MAX_WAYPOINTS] = { {75.0f, 15.0f}, {75.0f, 53.0f}, {105.0f, 53.0f}, {105.0f, 107.0f}, {17.0f, 107.0f} };
uint8_t gNumWaypoints = 5;
char gActiveMissionId[32] = "boot-plan";
Waypoint2D gStagingWaypoints[MAX_WAYPOINTS];
uint8_t gStagingCount = 0;
uint8_t gStagingExpected = 0;
uint8_t gStagingExpectedChunks = 0;
uint8_t gStagingNextChunk = 0;
char gStagingMissionId[32] = "";
bool gHostClockAnchored = false;
int64_t gHostEpochOffsetMs = 0;
int64_t gLastIssuedAtMs = 0;

const float START_X_CM = 109.0f;
const float START_Y_CM = 15.0f;
const float START_YAW_DEG = 180.0f;

// --- ENCODER ISRs ---
volatile int32_t gTicksL = 0;
volatile int32_t gTicksR = 0;

// --- MOTOR DRIVER ---
void driveChannel(uint8_t pwmPin, uint8_t in1, uint8_t in2, int16_t cmd) {
  if (cmd > 255) cmd = 255;
  if (cmd < -255) cmd = -255;
  uint8_t mag = (uint8_t)abs(cmd);
#if ACTIVE_DRIVER_MODE == DRIVER_MODE_PWM_DIR
  hal::writeDigital(in1, cmd > 0);
  hal::writeDigital(in2, cmd < 0);
  hal::writePwm(pwmPin, mag);
#else
  (void)pwmPin;
  hal::writePwm(in1, cmd > 0 ? mag : 0);
  hal::writePwm(in2, cmd < 0 ? mag : 0);
#endif
}

void setMotors(int16_t lCmd, int16_t rCmd) {
  driveChannel(PIN_ML_PWM, PIN_ML_IN1, PIN_ML_IN2, lCmd);
  driveChannel(PIN_MR_PWM, PIN_MR_IN1, PIN_MR_IN2, rCmd);
}

// --- MPU6050 IMU DRIVER ---
float gGyroBias = 0.0f, gYawDeg = START_YAW_DEG, gYawRateDps = 0.0f;
uint32_t gLastImuUs = 0;
bool gImuOk = false;
uint8_t gImuFailCount = 0;

bool readGyroZ(float& dps) {
  Wire.beginTransmission(0x68);
  Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)0x68, (uint8_t)2) < 2 || Wire.available() < 2) return false;
  int16_t raw = (int16_t)((Wire.read() << 8) | Wire.read());
  dps = (float)raw / 131.0f;
  return true;
}

bool initImu() {
  hal::initI2C(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setTimeOut(50);
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;
  float sum = 0.0f; uint16_t ok = 0;
  for (uint16_t i = 0; i < 400; i++) { float d = 0.0f; if (readGyroZ(d)) { sum += d; ok++; } delay(2); }
  if (ok < 150) return false;
  gGyroBias = sum / (float)ok;
  gLastImuUs = micros();
  gImuFailCount = 0;
  gImuOk = true;
  return true;
}

bool recalibrateImu(float resetYawDeg) {
  float sum = 0.0f; uint16_t ok = 0;
  for (uint16_t i = 0; i < 400; i++) { float d = 0.0f; if (readGyroZ(d)) { sum += d; ok++; } delay(2); }
  if (ok < 150) { gImuOk = false; return false; }
  gGyroBias = sum / (float)ok;
  while (resetYawDeg > 180.0f) resetYawDeg -= 360.0f;
  while (resetYawDeg <= -180.0f) resetYawDeg += 360.0f;
  gYawDeg = resetYawDeg;
  gYawRateDps = 0.0f;
  gLastImuUs = micros();
  gImuFailCount = 0;
  gImuOk = true;
  return true;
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
  gYawDeg += rate * ((float)(now - gLastImuUs) * 1e-6f);
  gLastImuUs = now;
  while (gYawDeg > 180.0f) gYawDeg -= 360.0f;
  while (gYawDeg <= -180.0f) gYawDeg += 360.0f;
  gImuOk = true;
}

// --- ULTRASONIC DRIVER (ROUND-ROBIN, FILTERED, FRESHNESS-TRACKED) ---
const uint32_t ULTRASONIC_MAX_AGE_MS = 360UL;
const float ULTRASONIC_MIN_CM = 0.5f;
const float ULTRASONIC_MAX_CM = 300.0f;
struct UltrasonicRange {
  float samples[3];
  float rawCm;
  float filteredCm;
  uint32_t lastReadMs;
  uint8_t sampleCount;
  uint8_t nextSample;
  bool valid;
};
UltrasonicRange gLeftRange  = {{0.0f, 0.0f, 0.0f}, 999.0f, 999.0f, 0, 0, 0, false};
UltrasonicRange gFrontRange = {{0.0f, 0.0f, 0.0f}, 999.0f, 999.0f, 0, 0, 0, false};
UltrasonicRange gRightRange = {{0.0f, 0.0f, 0.0f}, 999.0f, 999.0f, 0, 0, 0, false};
uint32_t gLastUsMs = 0;
float gLeftCm = 999.0f, gFrontCm = 999.0f, gRightCm = 999.0f;
uint8_t gObsHits = 0;
uint8_t gBackupHits = 0;
uint8_t gFrontTurnHits = 0;
uint8_t gBackupClearHits = 0;
uint8_t gUsSlot = 0;

bool ultrasonicFresh(bool valid, uint8_t sampleCount, uint32_t lastReadMs, uint32_t nowMs) {
  return valid && sampleCount > 0 && (uint32_t)(nowMs - lastReadMs) <= ULTRASONIC_MAX_AGE_MS;
}

float medianOfThree(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

void recordUltrasonicSample(float samples[3], float& rawCm, float& filteredCm, uint32_t& lastReadMs,
                            uint8_t& sampleCount, uint8_t& nextSample, bool& valid,
                            float measuredCm, uint32_t nowMs, float& outputCm) {
  lastReadMs = nowMs;
  valid = measuredCm >= ULTRASONIC_MIN_CM && measuredCm <= ULTRASONIC_MAX_CM;
  rawCm = valid ? measuredCm : 999.0f;
  if (!valid) {
    // A missed echo is UNKNOWN, never a clear path. Reset the filter so old
    // distances cannot leak into the next valid measurement window.
    sampleCount = 0;
    nextSample = 0;
    filteredCm = 999.0f;
    outputCm = 999.0f;
    return;
  }

  samples[nextSample] = measuredCm;
  nextSample = (uint8_t)((nextSample + 1U) % 3U);
  if (sampleCount < 3U) sampleCount++;
  if (sampleCount == 1U) filteredCm = measuredCm;
  else if (sampleCount == 2U) filteredCm = 0.5f * (samples[0] + samples[1]);
  else filteredCm = medianOfThree(samples[0], samples[1], samples[2]);
  outputCm = filteredCm;
}

float readUltrasonicPin(uint8_t trigPin, uint8_t echoPin) {
  hal::writeDigital(trigPin, false); delayMicroseconds(2);
  hal::writeDigital(trigPin, true);  delayMicroseconds(10);
  hal::writeDigital(trigPin, false);
  // 18ms covers roughly 3m; ignore implausibly short/long echoes.
  unsigned long dur = pulseIn(echoPin, HIGH, 18000UL);
  return (dur >= 30UL && dur <= 17500UL) ? (dur * 0.0343f * 0.5f) : 999.0f;
}

void updateFrontObstacleCounters() {
  // Safety uses the latest raw echo, not the median-filtered navigation range.
  // This keeps filtering latency out of the emergency stop/reverse decision.
  if (!gFrontRange.valid) {
    // An invalid echo cannot confirm a stop or recovery threshold.
    gObsHits = 0;
    gBackupHits = 0;
    gFrontTurnHits = 0;
    return;
  }
  if (gFrontRange.rawCm <= gStopObsCm) {
    // This is a hard halt threshold, independent from the reverse trigger.
    gObsHits = 5;
  } else {
    gObsHits = 0;
  }
  // Require two consecutive raw front returns before considering fallback reverse recovery.
  if (gFrontRange.rawCm <= gBackupTriggerCm) {
    if (gBackupHits < 2) gBackupHits++;
  } else {
    gBackupHits = 0;
  }
  if (gFrontRange.rawCm > 0.5f && gFrontRange.rawCm <= FRONT_TURN_CM) {
    if (gFrontTurnHits < 5) gFrontTurnHits++;
  } else {
    gFrontTurnHits = 0;
  }
}

void updateUltrasonic(uint32_t nowMs) {
#if HAS_TRIPLE_ULTRASONIC
  if (nowMs - gLastUsMs < 50UL) return; // 50ms between pings prevents acoustic crosstalk.
  gLastUsMs = nowMs;
  // Front gets two slots per four pings (100ms); each side gets one (200ms).
  // Every ping remains separated by 50ms to reduce HC-SR04 acoustic crosstalk.
  if (gUsSlot == 0 || gUsSlot == 2) {
    recordUltrasonicSample(gFrontRange.samples, gFrontRange.rawCm, gFrontRange.filteredCm, gFrontRange.lastReadMs, gFrontRange.sampleCount, gFrontRange.nextSample, gFrontRange.valid, readUltrasonicPin(PIN_US_TRIG, PIN_US_ECHO), nowMs, gFrontCm);
    updateFrontObstacleCounters();
  } else if (gUsSlot == 1) {
    recordUltrasonicSample(gLeftRange.samples, gLeftRange.rawCm, gLeftRange.filteredCm, gLeftRange.lastReadMs, gLeftRange.sampleCount, gLeftRange.nextSample, gLeftRange.valid, readUltrasonicPin(PIN_US_L_TRIG, PIN_US_L_ECHO), nowMs, gLeftCm);
  } else {
    recordUltrasonicSample(gRightRange.samples, gRightRange.rawCm, gRightRange.filteredCm, gRightRange.lastReadMs, gRightRange.sampleCount, gRightRange.nextSample, gRightRange.valid, readUltrasonicPin(PIN_US_R_TRIG, PIN_US_R_ECHO), nowMs, gRightCm);
  }
  gUsSlot = (gUsSlot + 1U) % 4U;
#else
  if (nowMs - gLastUsMs < 60UL) return;
  gLastUsMs = nowMs;
  recordUltrasonicSample(gFrontRange.samples, gFrontRange.rawCm, gFrontRange.filteredCm, gFrontRange.lastReadMs, gFrontRange.sampleCount, gFrontRange.nextSample, gFrontRange.valid, readUltrasonicPin(PIN_US_TRIG, PIN_US_ECHO), nowMs, gFrontCm);
  updateFrontObstacleCounters();
#endif
}

float wallSteeringCorrection(uint32_t nowMs) {
#if HAS_TRIPLE_ULTRASONIC
  bool lValid = ultrasonicFresh(gLeftRange.valid, gLeftRange.sampleCount, gLeftRange.lastReadMs, nowMs) && gLeftCm > 1.0f && gLeftCm < WALL_MAX_CM;
  bool rValid = ultrasonicFresh(gRightRange.valid, gRightRange.sampleCount, gRightRange.lastReadMs, nowMs) && gRightCm > 1.0f && gRightCm < WALL_MAX_CM;
  if (lValid && rValid) {
    // Left farther than Right => closer to right wall => steer LEFT (+correction).
    return constrain(KP_WALL * (gLeftCm - gRightCm), -25.0f, 25.0f);
  }
  if (rValid && gRightCm < WALL_REPEL_CM) {
    return constrain(KP_WALL * 1.5f * (WALL_REPEL_CM - gRightCm), 0.0f, 25.0f);
  }
  if (lValid && gLeftCm < WALL_REPEL_CM) {
    return -constrain(KP_WALL * 1.5f * (WALL_REPEL_CM - gLeftCm), 0.0f, 25.0f);
  }
#endif
  return 0.0f;
}
// --- NAVIGATION & SAFETY STATE ---
NavState gState = NAV_DISARMED;
SafetyFault gFault = FAULT_NONE;
bool gArmed = false;
float gPosX = START_X_CM, gPosY = START_Y_CM;
bool gPoseCorrectionPending = false;
float gPoseCorrectionDx = 0.0f, gPoseCorrectionDy = 0.0f;
uint8_t gWpIdx = 0;
uint8_t gStageIndex = 0; // 1-based sequential stage currently executing
bool gPostBackupProbe = false; // True while checking clearance after a reverse recovery.
bool gFrontHaltPending = false; // Forward stage ended at the ultrasonic halt threshold; waiting for turn clearance.
bool gStageAdvancePending = false; // Advance only after the stage-ending turn settles
float gSegDist = 0.0f, gTargetYaw = START_YAW_DEG;
float gMoveDistanceCm = 0.0f; // Time-based distance integrated using commanded motor PWM
float gBackupDistanceCm = 0.0f; // Reverse travel estimate, reset for every backup maneuver
int32_t gSegStartL = 0, gSegStartR = 0;
float gYawInt = 0.0f, gYawPrevErr = 0.0f;
float gEncInt = 0.0f, gEncPrevErr = 0.0f;
uint32_t gLastPidUs = 0;
int32_t gOdoPrevL = 0, gOdoPrevR = 0;
uint32_t gLastOdoMs = 0;
int16_t gLastLPwm = 0, gLastRPwm = 0;
void resetStraightPid() {
  gYawInt = 0.0f; gYawPrevErr = 0.0f;
  gEncInt = 0.0f; gEncPrevErr = 0.0f;
  gLastPidUs = micros();
}
void updateOdometry(uint32_t nowMs) {
  if (nowMs - gLastOdoMs < 50UL) return;
  float dtSec = (float)(nowMs - gLastOdoMs) * 0.001f;
  if (dtSec > 0.25f) dtSec = 0.05f;
  gLastOdoMs = nowMs;
  int32_t curL = hal::readAtomicInt32(&gTicksL);
  int32_t curR = hal::readAtomicInt32(&gTicksR);
#if USE_TIME_BASED_NAV
  gOdoPrevL = curL;
  gOdoPrevR = curR;
  if (gState == NAV_MOVING || gState == NAV_BACKUP) {
    // Scale the calibrated cruise speed by the actual commanded PWM. This makes
    // the pose estimate follow the final-approach speed ramp and reverse motion.
    float pwmAvg = 0.5f * (fabsf((float)gLastLPwm) + fabsf((float)gLastRPwm));
    float pwmScale = constrain(pwmAvg / (float)DRIVE_CRUISE_PWM, 0.0f, 1.5f);
    float ds = gStraightCmPerSec * pwmScale * dtSec;
    float dir = (gState == NAV_BACKUP) ? -1.0f : 1.0f;
    float rad = gYawDeg * 0.01745329f;
    if (gState == NAV_MOVING) gMoveDistanceCm += ds;
    else if (gState == NAV_BACKUP) gBackupDistanceCm += ds;
    gPosX += dir * ds * cosf(rad);
    gPosY += dir * ds * sinf(rad);
  }
#else
  int32_t dR = curR - gOdoPrevR;
#if SINGLE_ENCODER_RIGHT
  float ds = (float)dR * CM_PER_TICK;
#else
  int32_t dL = curL - gOdoPrevL;
  float ds = 0.5f * (float)(dL + dR) * CM_PER_TICK;
#endif
  gOdoPrevL = curL;
  gOdoPrevR = curR;
  // Single-channel encoders cannot detect wheel direction; skip integration during in-place pivot turns
  bool turningInPlace = (gState == NAV_TURNING) || (gState == NAV_MANUAL && (gLastLPwm * gLastRPwm < 0));
  if (!turningInPlace && ds != 0.0f) {
    float dirSign = ((gState == NAV_MANUAL && gLastLPwm < 0 && gLastRPwm < 0) || gState == NAV_BACKUP) ? -1.0f : 1.0f;
    float rad = gYawDeg * 0.01745329f;
    gPosX += dirSign * ds * cosf(rad);
    gPosY += dirSign * ds * sinf(rad);
  }
#endif
}
uint32_t gLastHostMs = 0, gLastTelMs = 0, gLastMqttTryMs = 0, gMqttLostAtMs = 0, gManualUntilMs = 0;
long gLastSeq = 0;
char gSeenIds[16][32] = {};
uint8_t gSeenHead = 0, gSeenCount = 0;
char gSerialRx[36]; uint8_t gSerialRxLen = 0;

// --- OFFLINE SERIAL EVENT LOGGING ---
float wrapDeg(float a) { while (a > 180.0f) a -= 360.0f; while (a <= -180.0f) a += 360.0f; return a; }
void publishEvent(const char* kind, const char* detail) {
  Serial.print(F("[EVENT] ")); Serial.print(kind); Serial.print(F(" | ")); Serial.println(detail);
}

void safeStop(SafetyFault f) {
  setMotors(0, 0);
#if HAS_MOTOR_STBY
  hal::writeDigital(PIN_MOTOR_STBY, false);
#endif
  gLastLPwm = 0; gLastRPwm = 0;
  gPoseCorrectionPending = false;
  gPoseCorrectionDx = 0.0f; gPoseCorrectionDy = 0.0f;
  gFrontHaltPending = false;
  gArmed = false;
  if (f != FAULT_NONE) { gFault = f; gState = NAV_FAULT_STOP; publishEvent("SAFETY_STOP", faultName(f)); }
  else { gState = NAV_DISARMED; }
}

void beginWp(uint8_t idx) {
  gFrontHaltPending = false;
  Waypoint2D wp = gWaypoints[idx];
  float dx = wp.xCm - gPosX, dy = wp.yCm - gPosY;
  gSegDist = hypotf(dx, dy);
  gTargetYaw = wrapDeg(atan2f(dy, dx) * 57.2957795f);
  gSegStartL = hal::readAtomicInt32(&gTicksL);
  gSegStartR = hal::readAtomicInt32(&gTicksR);
  gTurnPulseActive = false;
  gTurnSettleMs = 0;
  gTurnPulseMs = millis();
  gTurnStallMs = millis();
  gTurnBestErr = 180.0f;
  gTurnStallBoost = 0;
  gFrontTurnHits = 0;
  gState = NAV_TURNING;
}

void printHelp() {
  Serial.println(F(""));
  Serial.println(F("=== A* ROBOT OFFLINE COMMANDS (115200 baud) ==="));
  Serial.println(F("  HELP / H / ? : Tampilkan daftar perintah ini"));
  Serial.println(F("  A            : ARM (aktifkan sistem gerak, motor tetap diam)"));
  Serial.println(F("  G            : GO (mulai navigasi otonom A*)"));
  Serial.println(F("  S / X        : STOP / E-STOP darurat (langsung berhenti)"));
  Serial.println(F("  D            : DISARM (matikan motor)"));
  Serial.println(F("  C            : CLEAR_FAULT (hapus status fault)"));
  Serial.println(F("  I            : Kalibrasi ulang IMU (GY-521 MPU6050)"));
  Serial.println(F("  E            : Reset encoder L/R ke 0"));
  Serial.println(F("  P            : STATUS (pose, yaw, ultrasonik, PWM, tuning)"));
  Serial.println(F("  V            : Simpan preset aktif permanen ke Flash NVS"));
  Serial.println(F("  1            : Preset Optimal (23 cm/s, PWM 155/115, Halt 10)"));
  Serial.println(F("  2            : Preset Lambat  (18 cm/s, PWM 145/100, Halt 12)"));
  Serial.println(F("  3            : Preset Cepat   (30 cm/s, PWM 170/135, Halt 10)"));
  Serial.println(F("  J            : Pilih tujuan Goal 1 (kiri atas)"));
  Serial.println(F("  K            : Pilih tujuan Goal 2 (kanan atas)"));
  Serial.println(F("==============================================="));
}

void printStatus() {
  int32_t encL = hal::readAtomicInt32(&gTicksL);
  int32_t encR = hal::readAtomicInt32(&gTicksR);
  Serial.printf("[STATUS] state=%s armed=%s fault=%s imu=%s\n",
                navStateName(gState), gArmed ? "YES" : "NO", faultName(gFault), gImuOk ? "OK" : "OFFLINE");
  Serial.printf("[POSE]   x=%.1f cm  y=%.1f cm  yaw=%.1f deg  wp=%u/%u\n",
                gPosX, gPosY, gYawDeg, (unsigned)gStageIndex, (unsigned)gNumWaypoints);
#if HAS_TRIPLE_ULTRASONIC
  Serial.printf("[US]     L=%.1f cm  F=%.1f cm  R=%.1f cm\n", gLeftCm, gFrontCm, gRightCm);
#else
  Serial.printf("[US]     F=%.1f cm\n", gFrontCm);
#endif
  Serial.printf("[DRIVE]  PWM L=%d R=%d  ENC L=%ld R=%ld\n", gLastLPwm, gLastRPwm, (long)encL, (long)encR);
  Serial.printf("[TUNING] spd=%.1f cm/s kick=%d cruise=%d scale=%.2f turn=%d-%d halt=%.1f trig=%.1f backup=%.1f\n",
                gStraightCmPerSec, gKickPwm, gCruisePwm, gTurnScale, gTurnMinPwm, gTurnMaxPwm,
                gStopObsCm, gBackupTriggerCm, gBackupTargetCm);
}

void applyPreset(float spd, int16_t kick, int16_t cruise, float scale, int16_t tMin, int16_t tMax, float halt, float trig, float bdst, const char* label) {
  if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_BACKUP || gState == NAV_MANUAL) {
    Serial.println(F("[ERR] Berhentikan robot dulu sebelum mengganti preset."));
    return;
  }
  gStraightCmPerSec = spd;
  gKickPwm = kick;
  gCruisePwm = cruise;
  gTurnScale = scale;
  gTurnMinPwm = tMin;
  gTurnMaxPwm = tMax;
  gStopObsCm = halt;
  gBackupTriggerCm = trig;
  gBackupTargetCm = bdst;
  Serial.printf("[PRESET] %s aktif. Ketik V untuk simpan permanen ke Flash NVS.\n", label);
}

bool savePresetToNvs();

void handleSerialLine(const char* raw) {
  while (*raw == ' ' || *raw == '\t') raw++;
  if (*raw == '\0') return;
  char cmd[24];
  size_t len = 0;
  while (raw[len] && raw[len] != ' ' && len + 1 < sizeof(cmd)) {
    char c = raw[len];
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    cmd[len++] = c;
  }
  cmd[len] = '\0';

  if (strcmp(cmd, "HELP") == 0 || strcmp(cmd, "H") == 0 || strcmp(cmd, "?") == 0) {
    printHelp();
  } else if (strcmp(cmd, "S") == 0 || strcmp(cmd, "X") == 0 || strcmp(cmd, "STOP") == 0 || strcmp(cmd, "E-STOP") == 0) {
    safeStop(FAULT_ESTOP);
    Serial.println(F("[OK] E-STOP aktif. Motor berhenti."));
  } else if (strcmp(cmd, "D") == 0 || strcmp(cmd, "DISARM") == 0) {
    safeStop(FAULT_NONE);
    Serial.println(F("[OK] DISARMED. Motor dimatikan."));
  } else if (strcmp(cmd, "C") == 0 || strcmp(cmd, "CLEAR") == 0) {
    gFault = FAULT_NONE;
    safeStop(FAULT_NONE);
    Serial.println(F("[OK] Fault dihapus. Robot DISARMED."));
  } else if (strcmp(cmd, "A") == 0 || strcmp(cmd, "ARM") == 0) {
    if (gFault == FAULT_NONE) {
      gArmed = true;
      gState = NAV_ARMED_IDLE;
#if HAS_MOTOR_STBY
      hal::writeDigital(PIN_MOTOR_STBY, true);
#endif
      Serial.println(gImuOk ? F("[OK] ARMED. Ketik G untuk mulai misi.") : F("[WARN] ARMED tapi IMU offline (navigasi A* butuh IMU)."));
    } else {
      Serial.println(F("[ERR] Ada fault aktif. Ketik C dulu sebelum A."));
    }
  } else if (strcmp(cmd, "G") == 0 || strcmp(cmd, "GO") == 0) {
    if (gArmed && gFault == FAULT_NONE && gImuOk && gNumWaypoints > 0) {
      gPosX = START_X_CM; gPosY = START_Y_CM;
      gOdoPrevL = hal::readAtomicInt32(&gTicksL);
      gOdoPrevR = hal::readAtomicInt32(&gTicksR);
      gWpIdx = 0;
      gStageIndex = 1;
      gStageAdvancePending = false;
      gPostBackupProbe = false;
      gFrontHaltPending = false;
      gObsHits = 0; gBackupHits = 0; gFrontTurnHits = 0; gBackupClearHits = 0;
      beginWp(0);
      Serial.println(F("[OK] GO! Misi otonom A* dimulai."));
    } else {
      Serial.println(F("[ERR] Syarat GO belum terpenuhi: pastikan sudah C (clear), A (ARM), dan IMU OK."));
    }
  } else if (strcmp(cmd, "I") == 0 || strcmp(cmd, "CAL") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_BACKUP || gState == NAV_MANUAL) {
      Serial.println(F("[ERR] Berhentikan robot dulu sebelum kalibrasi IMU."));
      return;
    }
    setMotors(0, 0); gLastLPwm = 0; gLastRPwm = 0;
    if (recalibrateImu(START_YAW_DEG)) {
      Serial.printf("[OK] IMU terkalibrasi. yaw=%.1f deg\n", gYawDeg);
    } else {
      Serial.println(F("[ERR] Gagal kalibrasi IMU (cek koneksi GY-521 SDA/SCL)."));
    }
  } else if (strcmp(cmd, "E") == 0 || strcmp(cmd, "RESET_ENC") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_BACKUP || gState == NAV_MANUAL) {
      Serial.println(F("[ERR] Berhentikan robot dulu sebelum reset encoder."));
      return;
    }
    portENTER_CRITICAL(&hal::gEncMux);
    gTicksL = 0;
    gTicksR = 0;
    portEXIT_CRITICAL(&hal::gEncMux);
    gOdoPrevL = 0; gOdoPrevR = 0;
    Serial.println(F("[OK] Encoder L & R direset ke 0."));
  } else if (strcmp(cmd, "P") == 0 || strcmp(cmd, "STATUS") == 0) {
    printStatus();
  } else if (strcmp(cmd, "V") == 0 || strcmp(cmd, "SAVE") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_BACKUP || gState == NAV_MANUAL) {
      Serial.println(F("[ERR] Berhentikan robot dulu sebelum menyimpan preset."));
      return;
    }
    if (savePresetToNvs()) Serial.println(F("[OK] Preset disimpan permanen ke ESP32 Flash NVS."));
    else Serial.println(F("[ERR] Gagal membuka NVS Flash."));
  } else if (strcmp(cmd, "1") == 0) {
    applyPreset(23.0f, 155, 115, 0.60f, 115, 120, 10.0f, 5.0f, 2.0f, "Optimal");
  } else if (strcmp(cmd, "2") == 0) {
    applyPreset(18.0f, 145, 100, 0.55f, 105, 115, 12.0f, 6.0f, 2.5f, "Lambat");
  } else if (strcmp(cmd, "J") == 0 || strcmp(cmd, "G1") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_BACKUP) {
      Serial.println(F("[ERR] Berhentikan robot dulu sebelum mengganti goal."));
      return;
    }
    const Waypoint2D g1[5] = { {75.0f, 15.0f}, {75.0f, 53.0f}, {105.0f, 53.0f}, {105.0f, 107.0f}, {17.0f, 107.0f} };
    for (uint8_t i = 0; i < 5; i++) gWaypoints[i] = g1[i];
    gNumWaypoints = 5; gWpIdx = 0; gStageIndex = 0;
    Serial.println(F("[OK] Tujuan diatur ke Goal 1 (kiri atas, 17,107)."));
  } else if (strcmp(cmd, "K") == 0 || strcmp(cmd, "G2") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_BACKUP) {
      Serial.println(F("[ERR] Berhentikan robot dulu sebelum mengganti goal."));
      return;
    }
    const Waypoint2D g2[4] = { {75.0f, 15.0f}, {75.0f, 53.0f}, {105.0f, 53.0f}, {105.0f, 107.0f} };
    for (uint8_t i = 0; i < 4; i++) gWaypoints[i] = g2[i];
    gNumWaypoints = 4; gWpIdx = 0; gStageIndex = 0;
    Serial.println(F("[OK] Tujuan diatur ke Goal 2 (kanan atas, 105,107)."));
  } else if (strcmp(cmd, "3") == 0) {
    applyPreset(30.0f, 170, 135, 0.65f, 120, 135, 10.0f, 5.0f, 2.0f, "Cepat");
  } else {
    Serial.printf("[ERR] Perintah '%s' tidak dikenal. Ketik HELP untuk daftar perintah.\n", cmd);
  }
}

void pollSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == ' ' && gSerialRxLen == 0) {
      safeStop(FAULT_ESTOP);
      Serial.println(F("[OK] E-STOP (Spasi) aktif."));
      continue;
    }
    if (c == '\n') {
      gSerialRx[gSerialRxLen] = '\0';
      handleSerialLine(gSerialRx);
      gSerialRxLen = 0;
    } else if (gSerialRxLen < sizeof(gSerialRx) - 1) {
      gSerialRx[gSerialRxLen++] = c;
    }
  }
}

Preferences gPrefs;

void loadSavedPreset() {
  if (!gPrefs.begin("astar_cfg", true)) return;
  if (gPrefs.getUChar("ver", 0) == 1) {
    float spd  = gPrefs.getFloat("spd", STRAIGHT_CM_PER_SEC);
    float halt = gPrefs.getFloat("halt", STOP_OBS_CM_DEFAULT);
    float trig = gPrefs.getFloat("trig", BACKUP_TRIGGER_CM_DEFAULT);
    float bdst = gPrefs.getFloat("bdst", BACKUP_DISTANCE_CM_DEFAULT);
    int16_t k  = (int16_t)gPrefs.getShort("kick", KICK_PWM);
    int16_t cr = (int16_t)gPrefs.getShort("crse", DRIVE_CRUISE_PWM);
    float tsc  = gPrefs.getFloat("tsc", TURN_SCALE);
    int16_t tn = (int16_t)gPrefs.getShort("tmin", TURN_MIN_PWM);
    int16_t tx = (int16_t)gPrefs.getShort("tmax", TURN_MAX_PWM);
    if (isfinite(spd) && spd >= 5.0f && spd <= 120.0f) gStraightCmPerSec = spd;
    if (isfinite(halt) && halt >= 1.0f && halt <= 50.0f) gStopObsCm = halt;
    if (isfinite(trig) && trig >= 1.0f && trig <= 30.0f) gBackupTriggerCm = trig;
    if (isfinite(bdst) && bdst >= 2.0f && bdst <= 18.0f) gBackupTargetCm = bdst;
    if (k >= 0 && k <= 255) gKickPwm = k;
    if (cr >= 0 && cr <= 255) gCruisePwm = cr;
    if (isfinite(tsc) && tsc >= 0.1f && tsc <= 1.5f) gTurnScale = tsc;
    if (tn >= 0 && tn <= 255 && tx >= tn && tx <= 255) { gTurnMinPwm = tn; gTurnMaxPwm = tx; }
    Serial.println(F("[NVS] Loaded saved preset from Flash"));
  }
  gPrefs.end();
}

bool savePresetToNvs() {
  if (!gPrefs.begin("astar_cfg", false)) return false;
  gPrefs.putUChar("ver", 1);
  gPrefs.putFloat("spd", gStraightCmPerSec);
  gPrefs.putFloat("halt", gStopObsCm);
  gPrefs.putFloat("trig", gBackupTriggerCm);
  gPrefs.putFloat("bdst", gBackupTargetCm);
  gPrefs.putShort("kick", gKickPwm);
  gPrefs.putShort("crse", gCruisePwm);
  gPrefs.putFloat("tsc", gTurnScale);
  gPrefs.putShort("tmin", gTurnMinPwm);
  gPrefs.putShort("tmax", gTurnMaxPwm);
  gPrefs.end();
  return true;
}

void setup() {
  Serial.begin(BAUD_RATE);
  loadSavedPreset();
#if ACTIVE_DRIVER_MODE == DRIVER_MODE_PWM_DIR
  hal::initPwmPin(PIN_ML_PWM, 1000); hal::initDigitalOut(PIN_ML_IN1); hal::initDigitalOut(PIN_ML_IN2);
  hal::initPwmPin(PIN_MR_PWM, 1000); hal::initDigitalOut(PIN_MR_IN1); hal::initDigitalOut(PIN_MR_IN2);
#else
  hal::initPwmPin(PIN_ML_IN1, 1000); hal::initPwmPin(PIN_ML_IN2, 1000);
  hal::initPwmPin(PIN_MR_IN1, 1000); hal::initPwmPin(PIN_MR_IN2, 1000);
#endif
#if HAS_MOTOR_STBY
  hal::initDigitalOut(PIN_MOTOR_STBY);
  hal::writeDigital(PIN_MOTOR_STBY, false);
#endif
  setMotors(0, 0); // Motors strictly disabled on boot
  hal::initDigitalOut(PIN_US_TRIG);
  hal::initDigitalIn(PIN_US_ECHO, INPUT);
#if HAS_TRIPLE_ULTRASONIC
  hal::initDigitalOut(PIN_US_L_TRIG); hal::initDigitalIn(PIN_US_L_ECHO, INPUT);
  hal::initDigitalOut(PIN_US_R_TRIG); hal::initDigitalIn(PIN_US_R_ECHO, INPUT);
#endif
#if !SINGLE_ENCODER_RIGHT
  hal::attachEncoderIsr(PIN_ENC_L, isrEncLeft);
#endif
  hal::attachEncoderIsr(PIN_ENC_R, isrEncRight);
  bool imuInit = initImu();
  Serial.print(F("[BOOT] FW=")); Serial.print(F(FW_VERSION));
  Serial.print(F(" | IMU=")); Serial.println(imuInit ? F("OK") : F("OFFLINE (manual WASD still allowed)"));

  Serial.println(F("[OFFLINE] Mode Serial USB aktif (tanpa Wi-Fi/MQTT)."));
  printHelp();
}

void loop() {
  uint32_t nowMs = millis();
  pollSerialCommands();
  nowMs = millis();

  updateImu();
  updateOdometry(nowMs);
  updateUltrasonic(nowMs);

  // Manual WASD pulse drive (auto-stops after durationMs for safety)
  if (gArmed && gState == NAV_MANUAL) {
    if (gLastLPwm > 0 && gLastRPwm > 0 && gObsHits >= 2) {
      safeStop(FAULT_OBSTACLE);
    } else if ((long)(nowMs - gManualUntilMs) >= 0) {
      setMotors(0, 0);
      gLastLPwm = 0; gLastRPwm = 0;
      gManualTargetL = 0; gManualTargetR = 0;
      gManualKickUntilMs = 0;
      gState = NAV_ARMED_IDLE;
    } else if (gManualKickUntilMs > 0 && (long)(nowMs - gManualKickUntilMs) >= 0) {
      // Kickstart finished: drop smoothly to user-requested PWM
      gManualKickUntilMs = 0;
      setMotors(gManualTargetL, gManualTargetR);
    }
  }

  // Local navigation & safety loop â€” internet latency is NEVER in the motor feedback loop
  if (gArmed && (gState == NAV_TURNING || gState == NAV_MOVING || gState == NAV_BACKUP)) {
    if (!gImuOk) { safeStop(FAULT_IMU); }
    // Offline mode: no MQTT host timeout while executing autonomous mission.
    else if (gState == NAV_BACKUP) {
      // Count only distinct, fresh front pings; invalid echoes never mean clear.
      if (gFrontRange.lastReadMs != gBackupLastFrontSampleMs) {
        gBackupLastFrontSampleMs = gFrontRange.lastReadMs;
        if (ultrasonicFresh(gFrontRange.valid, gFrontRange.sampleCount, gFrontRange.lastReadMs, nowMs) && gFrontRange.rawCm >= BACKUP_CLEAR_CM) {
          if (gBackupClearHits < BACKUP_CLEAR_HITS_REQUIRED) gBackupClearHits++;
        } else {
          gBackupClearHits = 0;
        }
      }

      uint32_t backupElapsedMs = nowMs - gBackupStartMs;
      if (backupElapsedMs < BACKUP_STOP_MS) {
        // Let the chassis settle before changing motor direction.
        setMotors(0, 0);
        gLastLPwm = 0; gLastRPwm = 0;
      } else if (gBackupDistanceCm >= BACKUP_MIN_DISTANCE_CM && gBackupDistanceCm >= gBackupTargetCm && gBackupClearHits >= BACKUP_CLEAR_HITS_REQUIRED && ultrasonicFresh(gFrontRange.valid, gFrontRange.sampleCount, gFrontRange.lastReadMs, nowMs) && gFrontRange.rawCm >= BACKUP_CLEAR_CM) {
        setMotors(0, 0);
        gLastLPwm = 0; gLastRPwm = 0;
        gObsHits = 0;
        gBackupHits = 0;
        gFrontTurnHits = 0;
        gBackupClearHits = 0;
        if ((gWpIdx + 1) < gNumWaypoints) {
          // Reverse is a recovery action, not stage completion. Recheck the
          // front range and creep forward briefly before starting the planned turn.
          gPostBackupProbe = true;
          gStageAdvancePending = false;
          gSegDist = POST_BACKUP_PROBE_CM;
          gTargetYaw = gYawDeg;
          gSegStartL = hal::readAtomicInt32(&gTicksL);
          gSegStartR = hal::readAtomicInt32(&gTicksR);
          resetStraightPid();
          gMoveDistanceCm = 0.0f;
          gMoveStartMs = nowMs;
          gMoveKickUntilMs = nowMs + KICK_MS;
          gLastLPwm = 0; gLastRPwm = 0;
          setMotors(0, 0);
          gState = NAV_MOVING;
          publishEvent("BACKUP_RECHECK", gActiveMissionId);
          publishEvent("POST_BACKUP_PROBE", gActiveMissionId);
        } else {
          safeStop(FAULT_OBSTACLE);
        }
      } else if (gBackupDistanceCm >= BACKUP_MAX_DISTANCE_CM || backupElapsedMs >= (BACKUP_STOP_MS + BACKUP_MAX_MS)) {
        // Distance and time are both bounded: if clearance cannot be verified, fail safe.
        setMotors(0, 0);
        gLastLPwm = 0; gLastRPwm = 0;
        safeStop(FAULT_OBSTACLE);
      } else {
        // A short reverse kick overcomes gearbox/static friction; then cruise gently.
        int16_t reversePwm = (backupElapsedMs < (BACKUP_STOP_MS + BACKUP_KICK_MS)) ? gKickPwm : gCruisePwm;
        int16_t sideCorrection = (int16_t)lroundf(constrain(wallSteeringCorrection(nowMs) * -0.65f, -15.0f, 15.0f));
        int16_t reverseBase = -reversePwm;
        // Differential reverse PWM uses fresh left/right ranges for small alignment corrections.
        gLastLPwm = constrain(reverseBase - sideCorrection, -MAX_PWM, MAX_PWM);
        gLastRPwm = constrain(reverseBase + sideCorrection, -MAX_PWM, MAX_PWM);
        setMotors(gLastLPwm, gLastRPwm);
      }
    }
    else if (gState == NAV_MOVING && (gWpIdx + 1) < gNumWaypoints && gFrontHaltPending) {
      // Hold at the halt point until the planned turning side is clear.
      setMotors(0, 0);
      gLastLPwm = 0; gLastRPwm = 0;
      Waypoint2D curWp = gWaypoints[gWpIdx];
      Waypoint2D nxtWp = gWaypoints[gWpIdx + 1];
      float nextYaw = wrapDeg(atan2f(nxtWp.yCm - curWp.yCm, nxtWp.xCm - curWp.xCm) * 57.2957795f);
      float dTurn = wrapDeg(nextYaw - gTargetYaw);
      bool turnSideBlocked = false;
#if HAS_TRIPLE_ULTRASONIC
      if (dTurn > 45.0f && ultrasonicFresh(gLeftRange.valid, gLeftRange.sampleCount, gLeftRange.lastReadMs, nowMs) && gLeftCm < OPEN_SIDE_CM) {
        turnSideBlocked = true;
      } else if (dTurn < -45.0f && ultrasonicFresh(gRightRange.valid, gRightRange.sampleCount, gRightRange.lastReadMs, nowMs) && gRightCm < OPEN_SIDE_CM) {
        turnSideBlocked = true;
      }
#endif
      if (!turnSideBlocked) {
        gFrontHaltPending = false;
        gBackupHits = 0;
        gFrontTurnHits = 0;
        gPostBackupProbe = false;
        gWpIdx++;
        gStageAdvancePending = true;
        beginWp(gWpIdx);
        publishEvent("FRONT_HALT_TURN", gActiveMissionId);
      } else if (gBackupHits >= 2 &&
                 ultrasonicFresh(gFrontRange.valid, gFrontRange.sampleCount, gFrontRange.lastReadMs, nowMs) &&
                 gFrontRange.rawCm <= gBackupTriggerCm) {
        // Reverse is a secondary recovery action only after the halt point is reached
        // and the planned turn is blocked. It never interrupts forward approach.
        gBackupStartMs = nowMs;
        gBackupDistanceCm = 0.0f;
        gBackupClearHits = 0;
        gFrontRange.sampleCount = 0;
        gFrontRange.nextSample = 0;
        gFrontRange.valid = false;
        gFrontRange.rawCm = 999.0f;
        gFrontRange.filteredCm = 999.0f;
        gFrontCm = 999.0f;
        gBackupLastFrontSampleMs = gFrontRange.lastReadMs;
        gFrontHaltPending = false;
        gState = NAV_BACKUP;
        publishEvent("FRONT_HALT_BACKUP", gActiveMissionId);
      }
    }
    else if (gState == NAV_MOVING && (gWpIdx + 1) < gNumWaypoints &&
             ultrasonicFresh(gFrontRange.valid, gFrontRange.sampleCount, gFrontRange.lastReadMs, nowMs) &&
             gFrontRange.rawCm <= gStopObsCm) {
      // Reaching Ultrasonic Halt ends forward travel for this stage, ahead of Reverse Trigger.
      gFrontHaltPending = true;
      setMotors(0, 0);
      gLastLPwm = 0; gLastRPwm = 0;
      publishEvent("FRONT_HALT_REACHED", gActiveMissionId);
    }
    else if (gObsHits >= 2 && gState == NAV_MOVING && (gWpIdx + 1) >= gNumWaypoints) {
      // The halt threshold ends intermediate stages with a planned turn; the final stage safety-stops.
      safeStop(FAULT_OBSTACLE);
    }
    else if (gState == NAV_TURNING) {
      float err = wrapDeg(gTargetYaw - gYawDeg);
      // Predict where the chassis will point after motor torque is removed.
      // Using measured angular velocity prevents the fixed-pulse controller from
      // waiting until the current yaw is already at the target before braking.
      float predictedErr = wrapDeg(err - gYawRateDps * TURN_BRAKE_LOOKAHEAD_SEC);
      if (fabsf(err) <= TURN_TOL_DEG && fabsf(gYawRateDps) <= TURN_RATE_SETTLE_DPS) {
        setMotors(0, 0);
        gLastLPwm = 0; gLastRPwm = 0;
        gTurnPulseActive = false;
        gTurnStallBoost = 0;
        gTurnBestErr = 180.0f;
        gTurnStallMs = nowMs;
        if (gTurnSettleMs == 0) gTurnSettleMs = nowMs;
        if (nowMs - gTurnSettleMs >= TURN_SETTLE_MS) {
          gTurnSettleMs = 0;
          if (gPoseCorrectionPending) {
            gPosX = constrain(gPosX + gPoseCorrectionDx, 0.0f, 122.0f);
            gPosY = constrain(gPosY + gPoseCorrectionDy, 0.0f, 122.0f);
            gPoseCorrectionPending = false;
            gPoseCorrectionDx = 0.0f; gPoseCorrectionDy = 0.0f;
            publishEvent("POSE_CORRECTED", "Front ultrasonic mapped-wall reference");
          }
          gOdoPrevL = hal::readAtomicInt32(&gTicksL);
          gOdoPrevR = hal::readAtomicInt32(&gTicksR);
          gSegStartL = hal::readAtomicInt32(&gTicksL);
          gSegStartR = hal::readAtomicInt32(&gTicksR);
          resetStraightPid();
          gMoveDistanceCm = 0.0f;
          gMoveStartMs = nowMs;
          gMoveKickUntilMs = nowMs + KICK_MS;
          if (gStageAdvancePending) {
            if (gStageIndex < gNumWaypoints) gStageIndex++;
            gStageAdvancePending = false;
            char stageMsg[48];
            snprintf(stageMsg, sizeof(stageMsg), "Stage %u/%u started", (unsigned)gStageIndex, (unsigned)gNumWaypoints);
            publishEvent("STAGE_STARTED", stageMsg);
          }
          gState = NAV_MOVING;
        }
      } else {
        gTurnSettleMs = 0;
        float absErr = fabsf(predictedErr);
        if (absErr <= TURN_TOL_DEG) {
          // Predicted coast angle is already within tolerance: coast, don't
          // counter-steer against momentum. Resume only if the prediction drifts.
          setMotors(0, 0);
          gLastLPwm = 0; gLastRPwm = 0;
          gTurnPulseActive = false;
          gTurnStallBoost = 0;
          gTurnBestErr = 180.0f;
          gTurnStallMs = nowMs;
        } else {
          int8_t dir = (predictedErr > 0.0f) ? 1 : -1;
          if (absErr < gTurnBestErr - 1.0f) {
            gTurnBestErr = absErr;
            gTurnStallMs = nowMs;
          } else if (nowMs - gTurnStallMs >= 350UL) {
            int16_t maxBoostCap = (int16_t)constrain(max((int)gKickPwm, (int)gTurnMaxPwm) - (int)gTurnMinPwm, 0, 255);
            if (gTurnStallBoost < maxBoostCap) gTurnStallBoost = (int16_t)min((int)gTurnStallBoost + 15, (int)maxBoostCap);
            gTurnStallMs = nowMs;
          }
          if (absErr > TURN_SLOW_DEG) {
            // Far from target: smooth linear PWM scaled by gTurnScale (+ anti-stall boost if stuck)
            float frac = constrain((absErr - TURN_SLOW_DEG) / 68.0f, 0.0f, 1.0f);
            int16_t maxScaled = (int16_t)constrain((float)MAX_PWM * gTurnScale, (float)gTurnMinPwm, (float)gTurnMaxPwm);
            int16_t p = (int16_t)constrain((int)(gTurnMinPwm + frac * (float)(maxScaled - gTurnMinPwm)) + (int)gTurnStallBoost, 0, 255);
            gLastLPwm = -dir * p; gLastRPwm = dir * p;
            setMotors(gLastLPwm, gLastRPwm);
            gTurnPulseActive = true;
            gTurnPulseMs = nowMs;
          } else {
            // Near target: pulse-and-coast, now driven by predicted rather than raw yaw error.
            uint32_t onMs = TURN_PULSE_ON_MS + ((gTurnStallBoost > 0) ? 18UL : 0UL);
            uint32_t waitMs = gTurnPulseActive ? onMs : TURN_PULSE_OFF_MS;
            if (nowMs - gTurnPulseMs >= waitMs) {
              gTurnPulseActive = !gTurnPulseActive;
              gTurnPulseMs = nowMs;
            }
            if (gTurnPulseActive) {
              int16_t pulsePwm = (int16_t)constrain((int)gTurnMinPwm + (int)gTurnStallBoost, 0, max((int)gKickPwm, (int)gTurnMaxPwm));
              gLastLPwm = -dir * pulsePwm; gLastRPwm = dir * pulsePwm;
            } else {
              gLastLPwm = 0; gLastRPwm = 0;
            }
            setMotors(gLastLPwm, gLastRPwm);
          }
        }
      }
    } else if (gState == NAV_MOVING) {
#if USE_TIME_BASED_NAV
      float tr = gMoveDistanceCm;
#else
      int32_t dR = hal::readAtomicInt32(&gTicksR) - gSegStartR;
#if SINGLE_ENCODER_RIGHT
      float tr = (float)dR * CM_PER_TICK;
#else
      int32_t dL = hal::readAtomicInt32(&gTicksL) - gSegStartL;
      float tr = 0.5f * (float)(dL + dR) * CM_PER_TICK;
#endif
#endif
      bool turnReady = false;
      bool hasNextWp = (gWpIdx + 1) < gNumWaypoints;
      if (gPostBackupProbe) {
        // The short forward probe must retain a fresh, non-triggering front reading.
        bool probeFrontFresh = ultrasonicFresh(gFrontRange.valid, gFrontRange.sampleCount, gFrontRange.lastReadMs, nowMs);
        turnReady = probeFrontFresh && gFrontRange.rawCm > gBackupTriggerCm && tr >= POST_BACKUP_PROBE_CM;
      } else if (hasNextWp) {
        // If the front halt threshold was reached, the earlier safety branch has
        // already handed control to this planned turn. Otherwise the geometric
        // waypoint distance may complete the forward leg normally.
        if (tr >= gSegDist && tr < (gSegDist + SIDE_ASSIST_MAX_CM)) {
          turnReady = true;
#if HAS_TRIPLE_ULTRASONIC
          Waypoint2D curWp = gWaypoints[gWpIdx];
          Waypoint2D nxtWp = gWaypoints[gWpIdx + 1];
          float nextYaw = wrapDeg(atan2f(nxtWp.yCm - curWp.yCm, nxtWp.xCm - curWp.xCm) * 57.2957795f);
          float dTurn = wrapDeg(nextYaw - gTargetYaw);
          if (dTurn > 45.0f && ultrasonicFresh(gLeftRange.valid, gLeftRange.sampleCount, gLeftRange.lastReadMs, nowMs) && gLeftCm < OPEN_SIDE_CM) {
            turnReady = false; // Next turn is LEFT, wait until left corridor opens
          } else if (dTurn < -45.0f && ultrasonicFresh(gRightRange.valid, gRightRange.sampleCount, gRightRange.lastReadMs, nowMs) && gRightCm < OPEN_SIDE_CM) {
            turnReady = false; // Next turn is RIGHT, wait until right corridor opens
          }
#endif
        } else if (tr >= (gSegDist + SIDE_ASSIST_MAX_CM)) {
          turnReady = true; // Fallback when the estimated segment length is exceeded
        }
      } else {
        turnReady = (tr >= gSegDist); // Final segment: stop at Goal
      }
      if (turnReady) {
        // A completed recovery probe now hands control to the next planned turn.
        gPostBackupProbe = false;
        // Keep continuous odometry pose (do not snap) so LIVE tracker shows real drift
        gWpIdx++;
        if (gWpIdx >= gNumWaypoints) {
          setMotors(0, 0); gLastLPwm = 0; gLastRPwm = 0;
          gStageIndex = gNumWaypoints;
          gStageAdvancePending = false;
          gArmed = false; gState = NAV_GOAL_REACHED;
          publishEvent("GOAL_REACHED", gActiveMissionId);
        } else {
          gStageAdvancePending = true;
          beginWp(gWpIdx);
        }
      } else {
        uint32_t nowUs = micros();
        float dt = (float)(nowUs - gLastPidUs) * 1e-6f;
        if (dt < 0.001f) dt = 0.001f;
        if (dt > 0.1f) dt = 0.1f;
        gLastPidUs = nowUs;

        // 1. Heading PID (MPU6050 yaw)
        float errYaw = wrapDeg(gTargetYaw - gYawDeg);
        gYawInt = constrain(gYawInt + errYaw * dt, -30.0f, 30.0f);
        float dYaw = (errYaw - gYawPrevErr) / dt;
        gYawPrevErr = errYaw;
        float uYaw = KP_YAW * errYaw + KI_YAW * gYawInt + KD_YAW * dYaw;

        // 2. Dual-Encoder Pulse Sync PID (disabled in time-based mode or if one channel reads 0)
        float uEnc = 0.0f;
#if !SINGLE_ENCODER_RIGHT && !USE_TIME_BASED_NAV
        // Safety guard: disable encoder sync if one encoder appears disconnected (0 ticks while other >= 6)
        bool oneEncoderDead = ((dL + dR) >= 6) && (dL == 0 || dR == 0);
        if (!oneEncoderDead) {
          float errEnc = (float)(dL - dR);
          gEncInt = constrain(gEncInt + errEnc * dt, -20.0f, 20.0f);
          float dEnc = (errEnc - gEncPrevErr) / dt;
          gEncPrevErr = errEnc;
          uEnc = constrain(KP_ENC * errEnc + KI_ENC * gEncInt + KD_ENC * dEnc, -60.0f, 60.0f);
        }
#endif
        // 3. Ultrasonic Wall-Centering (prioritized over IMU when side walls are visible)
        float uWall = wallSteeringCorrection(nowMs);
        float yawBlend = (uWall != 0.0f) ? (0.45f * uYaw) : uYaw;
        int16_t corr = (int16_t)constrain(uWall + yawBlend + uEnc, -60.0f, 60.0f);
        int16_t base = ((long)(nowMs - gMoveKickUntilMs) < 0) ? gKickPwm : gCruisePwm;
        // Ramp down near every waypoint, including the final goal, without
        // dropping below a conservative crawl PWM that can still move the robot.
        float brakeDistance = fminf(FINAL_BRAKE_DISTANCE_CM, fmaxf(2.0f, gSegDist * 0.5f));
        float remainingCm = gSegDist - tr;
        if (remainingCm < brakeDistance) {
          float ramp = constrain(remainingCm / brakeDistance, 0.0f, 1.0f);
          int16_t crawl = min((int)gCruisePwm, (int)FINAL_APPROACH_MIN_PWM);
          base = (int16_t)lroundf((float)crawl + ((float)gCruisePwm - (float)crawl) * ramp);
        }
        if (gPostBackupProbe) base = min((int)base, 110); // Slow, monitored forward recheck.
        if (gPostBackupProbe &&
            !ultrasonicFresh(gFrontRange.valid, gFrontRange.sampleCount, gFrontRange.lastReadMs, nowMs)) {
          gLastLPwm = 0; gLastRPwm = 0;
          setMotors(0, 0);
        } else {
          gLastLPwm = constrain(base - corr, -MAX_PWM, MAX_PWM);
          gLastRPwm = constrain(base + corr, -MAX_PWM, MAX_PWM);
          setMotors(gLastLPwm, gLastRPwm);
        }
      }
    }
  }

  if ((gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_BACKUP) && (nowMs - gLastTelMs >= 500UL)) {
    gLastTelMs = nowMs;
    Serial.printf("[NAV] %s wp=%u/%u pos=(%.1f,%.1f) yaw=%.1f US=(L:%.0f F:%.0f R:%.0f) PWM=(%d,%d)\n",
                  navStateName(gState), (unsigned)gStageIndex, (unsigned)gNumWaypoints,
                  gPosX, gPosY, gYawDeg, gLeftCm, gFrontCm, gRightCm, gLastLPwm, gLastRPwm);
  }
}
