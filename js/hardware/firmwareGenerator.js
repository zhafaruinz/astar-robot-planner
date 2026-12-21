import { getBoardById, getFamilyById } from './boardRegistry.js';
import { validateHardwareConfiguration } from './compatibilityValidator.js';

/**
 * Multi-MCU Modular Firmware Generator (Phase 4).
 * Refuses to generate ready-to-use firmware when Compatibility Validator returns BLOCKED.
 * Emits layered HAL + Platform-Independent Robotics Core + Modular Drivers + Serial Protocol v1.
 */

function resolvePinMacro(board, pinName) {
  return board.pinToArduinoMacro?.[pinName] ?? '-1';
}

export function generateMultiMcuFirmware({ hwConfig, planResult, params, startHeading }) {
  const waypointCount = planResult ? Math.max(0, planResult.wp.length - 1) : 0;
  const validation = validateHardwareConfiguration(hwConfig, { waypointCount, params });

  if (!validation.canGenerateFirmware) {
    return {
      ok: false,
      blocked: true,
      validation,
      error: `Generasi firmware diblokir oleh Compatibility Validator (${validation.blockers.length} blocker). Perbaiki konflik hardware terlebih dahulu.`,
      code: null
    };
  }

  if (!planResult || planResult.wp.length <= 1) {
    return {
      ok: false,
      blocked: false,
      validation,
      error: 'Belum ada waypoint aktif (Start sama dengan Goal atau jalur belum tersedia).',
      code: null
    };
  }

  const board = getBoardById(hwConfig.boardId);
  const family = getFamilyById(board.family);
  const isAvr = board.family === 'avr';
  const useMqtt = !isAvr && hwConfig.components.communication === 'comm-mqtt-esp32';
  const driverMode = hwConfig.components.motorDriver === 'driver-generic-in1-in2'
    ? 'DRIVER_MODE_DUAL_PWM'
    : 'DRIVER_MODE_PWM_DIR';
  const hasMotorStby = hwConfig.components.motorDriver === 'driver-tb6612fng';
  const hasTripleUs = hwConfig.components.distanceSensor === 'distance-ultrasonic-triple';
  const singleEncoderRight = hwConfig.sensors?.encoderMode === 'single_right';

  if (useMqtt) {
    return generateEsp32MqttFirmware({ board, family, hwConfig, validation, planResult, params, startHeading, driverMode, hasMotorStby, hasTripleUs, singleEncoderRight });
  }

  const wpEntries = planResult.wp
    .slice(1)
    .map((p) => `{${p[0].toFixed(1)}f, ${p[1].toFixed(1)}f}`)
    .join(', ');

  const startX = planResult.wp[0][0].toFixed(1);
  const startY = planResult.wp[0][1].toFixed(1);
  const startYaw = [0, 90, 180, -90][startHeading] ?? 0;
  const p = hwConfig.pins;
  const safety = hwConfig.safety || {};

  const halSection = isAvr
    ? `// --- PLATFORM ADAPTER: ARDUINO AVR (ATmega328P) ---
// NOTE: ATmega328P supports INPUT and INPUT_PULLUP only (no internal pulldown resistor).
#include <avr/pgmspace.h>
#define HAL_ISR_ATTR
#define HAL_PROGMEM PROGMEM
namespace hal {
  inline void initPwmPin(uint8_t pin, uint32_t) { pinMode(pin, OUTPUT); analogWrite(pin, 0); }
  inline void writePwm(uint8_t pin, uint8_t d) { analogWrite(pin, d); }
  inline void initDigitalOut(uint8_t pin) { pinMode(pin, OUTPUT); digitalWrite(pin, LOW); }
  inline void initDigitalIn(uint8_t pin, uint8_t mode = INPUT) { pinMode(pin, (mode == INPUT_PULLUP) ? INPUT_PULLUP : INPUT); }
  inline void writeDigital(uint8_t pin, bool h) { digitalWrite(pin, h ? HIGH : LOW); }
  inline void initI2C(int8_t, int8_t) { Wire.begin(); }
  inline void attachEncoderIsr(uint8_t pin, void (*isr)()) { pinMode(pin, INPUT_PULLUP); attachInterrupt(digitalPinToInterrupt(pin), isr, RISING); }
  inline int32_t readAtomicInt32(volatile int32_t* ptr) { uint8_t s = SREG; cli(); int32_t v = *ptr; SREG = s; return v; }
  inline Waypoint2D readWaypoint(const Waypoint2D* tbl, uint8_t idx) { Waypoint2D w; w.xCm = pgm_read_float(&tbl[idx].xCm); w.yCm = pgm_read_float(&tbl[idx].yCm); return w; }
}`
    : `// --- PLATFORM ADAPTER: ESPRESSIF ARDUINO-ESP32 3.x (${board.mcu}) ---
#define HAL_ISR_ATTR IRAM_ATTR
#define HAL_PROGMEM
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
  inline Waypoint2D readWaypoint(const Waypoint2D* tbl, uint8_t idx) { return tbl[idx]; }
}`;

  const code = `// ============================================================================
// A* ROBOT PLANNER — MULTI-MCU MODULAR FIRMWARE (Protocol v1.0)
// Target Board : ${board.name}
// Target MCU   : ${board.mcu} (${board.architecture})
// Framework    : ${board.framework} | FQBN: ${hwConfig.fqbn || board.fqbn}
// Validation   : ${validation.status} (Verification: ${hwConfig.verificationStatus})
// SAFETY       : Motors DISABLED on boot. Explicit ARM + GO command required.
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

#define FW_VERSION "4.0.0"
#define TARGET_MCU "${board.mcu}"
#define TARGET_BOARD "${board.id}"

#define DRIVER_MODE_PWM_DIR 1
#define DRIVER_MODE_DUAL_PWM 2
#define ACTIVE_DRIVER_MODE ${driverMode}
#define HAS_MOTOR_STBY ${hasMotorStby ? 1 : 0}
#define HAS_TRIPLE_ULTRASONIC ${hasTripleUs ? 1 : 0}
#define SINGLE_ENCODER_RIGHT ${singleEncoderRight ? 1 : 0}
// Verified on robot: turning LEFT (CCW) gave CW on GY-521 mount -> inverted (-1)
#define GYRO_Z_SIGN -1
// 1 = Time-based straight distance (calibrated 7 cm / 250 ms = 28 cm/s @ PWM 85) + MPU6050 heading lock
// 0 = Encoder-based straight distance + dual-encoder sync PID
#define USE_TIME_BASED_NAV 1

// --- BOARD-SPECIFIC PIN CONFIGURATION (Verify before flashing!) ---
const uint8_t PIN_ENC_L   = ${resolvePinMacro(board, p.encLeft)};
const uint8_t PIN_ENC_R   = ${resolvePinMacro(board, p.encRight)};
const uint8_t PIN_ML_PWM  = ${driverMode === 'DRIVER_MODE_PWM_DIR' ? resolvePinMacro(board, p.motorLeftPwm) : '255'};
const uint8_t PIN_ML_IN1  = ${resolvePinMacro(board, p.motorLeftIn1)};
const uint8_t PIN_ML_IN2  = ${resolvePinMacro(board, p.motorLeftIn2)};
const uint8_t PIN_MR_PWM  = ${driverMode === 'DRIVER_MODE_PWM_DIR' ? resolvePinMacro(board, p.motorRightPwm) : '255'};
const uint8_t PIN_MR_IN1  = ${resolvePinMacro(board, p.motorRightIn1)};
const uint8_t PIN_MR_IN2  = ${resolvePinMacro(board, p.motorRightIn2)};
const uint8_t PIN_MOTOR_STBY = ${hasMotorStby ? resolvePinMacro(board, p.motorStby) : '255'};
const uint8_t PIN_US_TRIG = ${resolvePinMacro(board, p.usTrig)};
const uint8_t PIN_US_ECHO = ${resolvePinMacro(board, p.usEcho)};
#if HAS_TRIPLE_ULTRASONIC
const uint8_t PIN_US_L_TRIG = ${resolvePinMacro(board, p.usLeftTrig)};
const uint8_t PIN_US_L_ECHO = ${resolvePinMacro(board, p.usLeftEcho)};
const uint8_t PIN_US_R_TRIG = ${resolvePinMacro(board, p.usRightTrig)};
const uint8_t PIN_US_R_ECHO = ${resolvePinMacro(board, p.usRightEcho)};
#endif
const int8_t  PIN_I2C_SDA = ${resolvePinMacro(board, p.imuSda)};
const int8_t  PIN_I2C_SCL = ${resolvePinMacro(board, p.imuScl)};

// --- PROVISIONAL ROBOT & SAFETY PARAMETERS ---
// ENCODER MODE: Single-channel RISING ISR only (NOT quadrature A/B; direction not decoded).
// PPR must be calibrated at the wheel shaft (post-gearbox): CM_PER_TICK = (2 * pi * WHEEL_R_CM) / PPR.
const float WHEEL_R_CM    = ${Number(params.rr).toFixed(2)}f;
const float CM_PER_TICK   = (2.0f * 3.1415926f * WHEEL_R_CM) / ${params.ppr}.0f;
const float STOP_OBS_CM   = ${safety.obstacleStopCm ?? 16}.0f;
const int16_t MIN_PWM     = ${safety.minPwm ?? 90};
const int16_t MAX_PWM     = ${safety.maxPwm ?? 200};
const uint32_t COMM_TO_MS = ${safety.commTimeoutMs ?? 2500}UL;
const uint32_t BAUD_RATE  = ${safety.baudRate ?? 115200}UL;

// --- PLATFORM-INDEPENDENT ROBOTICS CORE TYPES ---
enum NavState : uint8_t { NAV_DISARMED=0, NAV_ARMED_IDLE=1, NAV_TURNING=2, NAV_MOVING=3, NAV_GOAL_REACHED=4, NAV_FAULT_STOP=5 };
enum SafetyFault : uint8_t { FAULT_NONE=0, FAULT_ESTOP=1, FAULT_COMM_TIMEOUT=2, FAULT_OBSTACLE=3, FAULT_IMU=4 };
struct Waypoint2D { float xCm; float yCm; };
struct MotorCommand { int16_t leftPwm; int16_t rightPwm; };

${halSection}

// --- WAYPOINTS FROM A* PLANNER (${waypointCount} waypoints) ---
const uint8_t N_WAYPOINTS = ${waypointCount};
const Waypoint2D WAYPOINTS[N_WAYPOINTS] HAL_PROGMEM = { ${wpEntries} };
const float START_X_CM = ${startX}f;
const float START_Y_CM = ${startY}f;
const float START_YAW_DEG = ${startYaw}.0f;

// --- ENCODER ISRs ---
volatile int32_t gTicksL = 0;
volatile int32_t gTicksR = 0;
void HAL_ISR_ATTR isrEncLeft()  { gTicksL++; }
void HAL_ISR_ATTR isrEncRight() { gTicksR++; }

// --- MODULAR MOTOR DRIVER ---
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

// --- MODULAR MPU6050 IMU DRIVER ---
float gGyroBias = 0.0f, gYawDeg = START_YAW_DEG, gYawRateDps = 0.0f;
uint32_t gLastImuUs = 0;
bool gImuOk = false;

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
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;
  float sum = 0.0f; uint16_t ok = 0;
  for (uint16_t i = 0; i < 400; i++) { float d = 0.0f; if (readGyroZ(d)) { sum += d; ok++; } delay(2); }
  if (ok < 150) return false;
  gGyroBias = sum / (float)ok;
  gLastImuUs = micros();
  gImuOk = true;
  return true;
}

void updateImu() {
  float dps = 0.0f;
  if (!readGyroZ(dps)) { gImuOk = false; return; }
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

// --- MODULAR ULTRASONIC DRIVER (NON-BLOCKING ROUND-ROBIN CADENCE) ---
uint32_t gLastUsMs = 0;
float gLeftCm = 999.0f, gFrontCm = 999.0f, gRightCm = 999.0f;
uint8_t gUsSlot = 0;
float readUltrasonicPin(uint8_t trigPin, uint8_t echoPin) {
  hal::writeDigital(trigPin, false); delayMicroseconds(2);
  hal::writeDigital(trigPin, true);  delayMicroseconds(10);
  hal::writeDigital(trigPin, false);
  unsigned long dur = pulseIn(echoPin, HIGH, 12000UL);
  return (dur >= 120UL) ? (dur * 0.0343f * 0.5f) : 999.0f;
}
void updateUltrasonic(uint32_t nowMs) {
#if HAS_TRIPLE_ULTRASONIC
  if (nowMs - gLastUsMs < 50UL) return; // Round-robin 50ms spacing prevents acoustic crosstalk
  gLastUsMs = nowMs;
  if (gUsSlot == 0) gLeftCm = readUltrasonicPin(PIN_US_L_TRIG, PIN_US_L_ECHO);
  else if (gUsSlot == 1) gFrontCm = readUltrasonicPin(PIN_US_TRIG, PIN_US_ECHO);
  else gRightCm = readUltrasonicPin(PIN_US_R_TRIG, PIN_US_R_ECHO);
  gUsSlot = (gUsSlot + 1) % 3;
#else
  if (nowMs - gLastUsMs < 60UL) return;
  gLastUsMs = nowMs;
  gFrontCm = readUltrasonicPin(PIN_US_TRIG, PIN_US_ECHO);
#endif
}

// --- PLATFORM-INDEPENDENT NAVIGATION STATE & SAFETY ---
NavState gState = NAV_DISARMED;
SafetyFault gFault = FAULT_NONE;
bool gArmed = false;
float gPosX = START_X_CM, gPosY = START_Y_CM;
uint8_t gWpIdx = 0;
float gSegDist = 0.0f, gTargetYaw = START_YAW_DEG;
int32_t gSegStartL = 0, gSegStartR = 0;
float gYawInt = 0.0f, gYawPrevErr = 0.0f;
float gEncInt = 0.0f, gEncPrevErr = 0.0f;
uint32_t gLastPidUs = 0;
int32_t gOdoPrevL = 0, gOdoPrevR = 0;
uint32_t gLastOdoMs = 0;
void resetStraightPid() {
  gYawInt = 0.0f; gYawPrevErr = 0.0f;
  gEncInt = 0.0f; gEncPrevErr = 0.0f;
  gLastPidUs = micros();
}
void updateOdometry(uint32_t nowMs) {
  if (nowMs - gLastOdoMs < 50UL) return;
  gLastOdoMs = nowMs;
  int32_t curL = hal::readAtomicInt32(&gTicksL);
  int32_t curR = hal::readAtomicInt32(&gTicksR);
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
  if (gState != NAV_TURNING && ds != 0.0f) {
    float rad = gYawDeg * 0.01745329f;
    gPosX += ds * cosf(rad);
    gPosY += ds * sinf(rad);
  }
}
uint32_t gLastHostMs = 0, gLastTelMs = 0;
int16_t gLastLPwm = 0, gLastRPwm = 0;
char gRxBuf[36]; uint8_t gRxLen = 0;

float wrapDeg(float a) { while (a > 180.0f) a -= 360.0f; while (a <= -180.0f) a += 360.0f; return a; }

void safeStop(SafetyFault f) {
  setMotors(0, 0);
#if HAS_MOTOR_STBY
  hal::writeDigital(PIN_MOTOR_STBY, false);
#endif
  gLastLPwm = 0; gLastRPwm = 0;
  gArmed = false;
  if (f != FAULT_NONE) { gFault = f; gState = NAV_FAULT_STOP; }
  else { gState = NAV_DISARMED; }
}

void beginWp(uint8_t idx) {
  Waypoint2D wp = hal::readWaypoint(WAYPOINTS, idx);
  float dx = wp.xCm - gPosX, dy = wp.yCm - gPosY;
  gSegDist = hypotf(dx, dy);
  gTargetYaw = wrapDeg(atan2f(dy, dx) * 57.2957795f);
  gSegStartL = hal::readAtomicInt32(&gTicksL);
  gSegStartR = hal::readAtomicInt32(&gTicksR);
  gState = NAV_TURNING;
}

void sendId() {
  Serial.print(F("V1,ID,")); Serial.print(F(FW_VERSION)); Serial.print(',');
  Serial.print(F(TARGET_MCU)); Serial.print(','); Serial.println(F(TARGET_BOARD));
}

void handleCommand(const char* cmd, uint32_t nowMs) {
  gLastHostMs = nowMs;
  if (strcmp(cmd, "ID") == 0) { sendId(); return; }
  if (strcmp(cmd, "PING") == 0) { Serial.println(F("V1,ACK,PING")); return; }
  if (strcmp(cmd, "STOP") == 0) { safeStop(FAULT_ESTOP); Serial.println(F("V1,ACK,STOP")); return; }
  if (strcmp(cmd, "DISARM") == 0) { safeStop(FAULT_NONE); Serial.println(F("V1,ACK,DISARM")); return; }
  if (strcmp(cmd, "CLEAR_FAULT") == 0) { gFault = FAULT_NONE; safeStop(FAULT_NONE); Serial.println(F("V1,ACK,CLEAR_FAULT")); return; }
  if (strcmp(cmd, "ARM") == 0) {
    if (gFault == FAULT_NONE) {
      gArmed = true; gState = NAV_ARMED_IDLE;
#if HAS_MOTOR_STBY
      hal::writeDigital(PIN_MOTOR_STBY, true);
#endif
      Serial.println(F("V1,ACK,ARM"));
    } else { Serial.println(F("V1,ERR,1,FAULT_ACTIVE")); }
    return;
  }
  if (strcmp(cmd, "GO") == 0) {
    if (gArmed && gFault == FAULT_NONE && N_WAYPOINTS > 0) { gWpIdx = 0; beginWp(0); Serial.println(F("V1,ACK,GO")); }
    else { Serial.println(F("V1,ERR,2,NOT_ARMED")); }
    return;
  }
  Serial.println(F("V1,ERR,9,UNKNOWN_CMD"));
}

void pollSerial(uint32_t nowMs) {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\\r') continue;
    if (c == '\\n') {
      gRxBuf[gRxLen] = '\\0';
      if (gRxLen > 0) handleCommand(gRxBuf, nowMs);
      gRxLen = 0;
    } else if (gRxLen < sizeof(gRxBuf) - 1) {
      gRxBuf[gRxLen++] = c;
    }
  }
}

void setup() {
  Serial.begin(BAUD_RATE);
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
  initImu();
  sendId();
}

void loop() {
  uint32_t nowMs = millis();
  pollSerial(nowMs);
  updateImu();
  updateOdometry(nowMs);
  updateUltrasonic(nowMs);

  if (gArmed && (gState == NAV_TURNING || gState == NAV_MOVING)) {
    if (!gImuOk) { safeStop(FAULT_IMU); }
    else if (COMM_TO_MS > 0 && gLastHostMs > 0 && nowMs >= gLastHostMs && (nowMs - gLastHostMs) > COMM_TO_MS) { safeStop(FAULT_COMM_TIMEOUT); }
    else if (gFrontCm < STOP_OBS_CM) { safeStop(FAULT_OBSTACLE); }
    else if (gState == NAV_TURNING) {
      float err = wrapDeg(gTargetYaw - gYawDeg);
      if (fabsf(err) < 2.0f) {
        setMotors(0, 0);
        gSegStartL = hal::readAtomicInt32(&gTicksL);
        gSegStartR = hal::readAtomicInt32(&gTicksR);
        gState = NAV_MOVING;
      } else {
        int16_t p = (int16_t)(2.5f * err);
        if (p > 160) p = 160; if (p < -160) p = -160;
        if (p > 0 && p < MIN_PWM) p = MIN_PWM;
        if (p < 0 && p > -MIN_PWM) p = -MIN_PWM;
        gLastLPwm = -p; gLastRPwm = p;
        setMotors(gLastLPwm, gLastRPwm);
      }
    } else if (gState == NAV_MOVING) {
      int32_t dR = hal::readAtomicInt32(&gTicksR) - gSegStartR;
#if SINGLE_ENCODER_RIGHT
      float tr = (float)dR * CM_PER_TICK;
#else
      int32_t dL = hal::readAtomicInt32(&gTicksL) - gSegStartL;
      float tr = 0.5f * (float)(dL + dR) * CM_PER_TICK;
#endif
      if (tr >= gSegDist) {
        Waypoint2D wp = hal::readWaypoint(WAYPOINTS, gWpIdx);
        gPosX = wp.xCm; gPosY = wp.yCm;
        gWpIdx++;
        if (gWpIdx >= N_WAYPOINTS) { setMotors(0, 0); gLastLPwm = 0; gLastRPwm = 0; gArmed = false; gState = NAV_GOAL_REACHED; }
        else { beginWp(gWpIdx); }
      } else {
        int16_t corr = (int16_t)(3.0f * wrapDeg(gTargetYaw - gYawDeg));
        int16_t base = (MIN_PWM + MAX_PWM) / 2;
        gLastLPwm = constrain(base - corr, -MAX_PWM, MAX_PWM);
        gLastRPwm = constrain(base + corr, -MAX_PWM, MAX_PWM);
        setMotors(gLastLPwm, gLastRPwm);
      }
    }
  }

  if (nowMs - gLastTelMs >= 100UL) {
    gLastTelMs = nowMs;
    Serial.print(F("V1,TEL,")); Serial.print(nowMs); Serial.print(',');
    Serial.print(gPosX, 1); Serial.print(','); Serial.print(gPosY, 1); Serial.print(',');
    Serial.print(gYawDeg, 1); Serial.print(','); Serial.print(gFrontCm, 1); Serial.print(',');
    Serial.print(gLastLPwm); Serial.print(','); Serial.print(gLastRPwm); Serial.print(',');
    Serial.print((uint8_t)gState); Serial.print(','); Serial.print(gArmed ? 1 : 0); Serial.print(',');
    Serial.println((uint8_t)gFault);
  }
}
`;

  const fqbn = hwConfig.fqbn || board.fqbn;
  const filename = `astar_robot_${board.id.replace(/[^a-z0-9_-]/gi, '_')}.ino`;

  return {
    ok: true,
    blocked: false,
    validation,
    filename,
    boardId: board.id,
    fqbn,
    family: family.name,
    libraries: validation.libraries,
    buildInstructions: [
      `Board: ${board.name} (FQBN: ${fqbn})`,
      `Core: ${family.corePackage} (${board.framework})`,
      `Compile check: arduino-cli compile --fqbn ${fqbn} <folder_sketch>`,
      `Safety: Motor dinonaktifkan saat boot. Kirim perintah 'ARM' lalu 'GO' secara eksplisit setelah pengujian roda terangkat.`
    ],
    code
  };
}

function generateEsp32MqttFirmware({ board, family, hwConfig, validation, planResult, params, startHeading, driverMode, hasMotorStby = false, hasTripleUs = false, singleEncoderRight = false }) {
  const waypointCount = planResult ? Math.max(0, planResult.wp.length - 1) : 0;
  const wpEntries = planResult.wp
    .slice(1)
    .map((pt) => `{${pt[0].toFixed(1)}f, ${pt[1].toFixed(1)}f}`)
    .join(', ');

  const startX = planResult.wp[0][0].toFixed(1);
  const startY = planResult.wp[0][1].toFixed(1);
  const startYaw = [0, 90, 180, -90][startHeading] ?? 0;
  const p = hwConfig.pins;
  const safety = hwConfig.safety || {};

  const code = `// ============================================================================
// A* ROBOT PLANNER — ESP32 MQTT OVER TLS FIRMWARE (Protocol v1.0)
// Target Board : ${board.name}
// Target MCU   : ${board.mcu} (${board.architecture})
// Framework    : ${board.framework} | FQBN: ${hwConfig.fqbn || board.fqbn}
// Validation   : ${validation.status} (Verification: ${hwConfig.verificationStatus})
// Security     : Strict TLS CA verification via ASTAR_EMQX_CA_CERT
//                Place firmware/config/astar_secrets.h in this sketch folder.
// SAFETY       : Motors DISABLED on boot. Local safety enforced on ESP32.
//                USB Serial E-STOP remains active independently of MQTT.
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>
#include <time.h>
#include "astar_secrets.h"
#define HAL_ISR_ATTR IRAM_ATTR

#define FW_VERSION "4.1.0-MQTT"
#define TARGET_MCU "${board.mcu}"
#define TARGET_BOARD "${board.id}"
#define MQTT_PROTO_VER "1.0"

#define DRIVER_MODE_PWM_DIR 1
#define DRIVER_MODE_DUAL_PWM 2
#define ACTIVE_DRIVER_MODE ${driverMode}
#define HAS_MOTOR_STBY ${hasMotorStby ? 1 : 0}
#define HAS_TRIPLE_ULTRASONIC ${hasTripleUs ? 1 : 0}
#define SINGLE_ENCODER_RIGHT ${singleEncoderRight ? 1 : 0}
// Verified on robot: turning LEFT (CCW) gave CW on GY-521 mount -> inverted (-1)
#define GYRO_Z_SIGN -1
// 1 = Time-based straight distance (calibrated 7 cm / 250 ms = 28 cm/s @ PWM 85) + MPU6050 heading lock
// 0 = Encoder-based straight distance + dual-encoder sync PID
#define USE_TIME_BASED_NAV 1

// --- BOARD-SPECIFIC PIN CONFIGURATION (Verify before flashing!) ---
const uint8_t PIN_ENC_L   = ${resolvePinMacro(board, p.encLeft)};
const uint8_t PIN_ENC_R   = ${resolvePinMacro(board, p.encRight)};
const uint8_t PIN_ML_PWM  = ${driverMode === 'DRIVER_MODE_PWM_DIR' ? resolvePinMacro(board, p.motorLeftPwm) : '255'};
const uint8_t PIN_ML_IN1  = ${resolvePinMacro(board, p.motorLeftIn1)};
const uint8_t PIN_ML_IN2  = ${resolvePinMacro(board, p.motorLeftIn2)};
const uint8_t PIN_MR_PWM  = ${driverMode === 'DRIVER_MODE_PWM_DIR' ? resolvePinMacro(board, p.motorRightPwm) : '255'};
const uint8_t PIN_MR_IN1  = ${resolvePinMacro(board, p.motorRightIn1)};
const uint8_t PIN_MR_IN2  = ${resolvePinMacro(board, p.motorRightIn2)};
const uint8_t PIN_MOTOR_STBY = ${hasMotorStby ? resolvePinMacro(board, p.motorStby) : '255'};
const uint8_t PIN_US_TRIG = ${resolvePinMacro(board, p.usTrig)};
const uint8_t PIN_US_ECHO = ${resolvePinMacro(board, p.usEcho)};
#if HAS_TRIPLE_ULTRASONIC
const uint8_t PIN_US_L_TRIG = ${resolvePinMacro(board, p.usLeftTrig)};
const uint8_t PIN_US_L_ECHO = ${resolvePinMacro(board, p.usLeftEcho)};
const uint8_t PIN_US_R_TRIG = ${resolvePinMacro(board, p.usRightTrig)};
const uint8_t PIN_US_R_ECHO = ${resolvePinMacro(board, p.usRightEcho)};
#endif
const int8_t  PIN_I2C_SDA = ${resolvePinMacro(board, p.imuSda)};
const int8_t  PIN_I2C_SCL = ${resolvePinMacro(board, p.imuScl)};

// --- PROVISIONAL ROBOT & SAFETY PARAMETERS ---
// ENCODER MODE: Single-channel RISING ISR only (NOT quadrature A/B; direction not decoded).
// PPR must be calibrated at the wheel shaft (post-gearbox): CM_PER_TICK = (2 * pi * WHEEL_R_CM) / PPR.
const float WHEEL_R_CM    = ${Number(params.rr).toFixed(2)}f;
const float CM_PER_TICK   = (2.0f * 3.1415926f * WHEEL_R_CM) / ${params.ppr}.0f;
const float STOP_OBS_CM   = ${safety.obstacleStopCm ?? 10}.0f;
float gStopObsCm = STOP_OBS_CM; // Hard halt during the final straight stage
const float BACKUP_TRIGGER_CM_DEFAULT = ${safety.backupTriggerCm ?? 5}.0f;
float gBackupTriggerCm = BACKUP_TRIGGER_CM_DEFAULT; // Live-tunable via MQTT SET_BACKUP_TRIGGER
const float BACKUP_DISTANCE_CM_DEFAULT = ${safety.backupDistanceCm ?? 2}.0f;
float gBackupTargetCm = BACKUP_DISTANCE_CM_DEFAULT; // Requested reverse travel before clearance may complete
const float FRONT_TURN_CM = 14.0f;  // Primary front-wall trigger distance before turning (cm)
const float OPEN_SIDE_CM  = 25.0f;  // Side ultrasonic opening threshold for turn-assist (cm)
const float SIDE_ASSIST_MAX_CM = 18.0f; // Max extra distance to wait for ultrasonic trigger (cm)
const int16_t MIN_PWM     = ${safety.minPwm ?? 90};
const int16_t MAX_PWM     = ${safety.maxPwm ?? 200};
const uint32_t COMM_TO_MS = ${Math.max(5000, Number(safety.commTimeoutMs) || 5000)}UL;
const uint32_t HOST_CMD_TO_MS = ${Math.max(30000, (Number(safety.commTimeoutMs) || 5000) * 3)}UL;
const uint32_t BAUD_RATE  = ${safety.baudRate ?? 115200}UL;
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

// --- PLATFORM ADAPTER: ESPRESSIF ARDUINO-ESP32 3.x (${board.mcu}) ---
// HAL_ISR_ATTR is defined with the includes for Arduino auto-prototypes.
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
Waypoint2D gWaypoints[MAX_WAYPOINTS] = { ${wpEntries} };
uint8_t gNumWaypoints = ${Math.min(waypointCount, 48)};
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

const float START_X_CM = ${startX}f;
const float START_Y_CM = ${startY}f;
const float START_YAW_DEG = ${startYaw}.0f;

// --- ENCODER ISRs ---
volatile int32_t gTicksL = 0;
volatile int32_t gTicksR = 0;
void HAL_ISR_ATTR isrEncLeft()  { gTicksL++; }
void HAL_ISR_ATTR isrEncRight() { gTicksR++; }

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
uint8_t gStageIndex = 0;
bool gStageAdvancePending = false;
bool gPostBackupProbe = false; // True while checking clearance after a reverse recovery.
bool gFrontHaltPending = false; // Forward stage ended at the ultrasonic halt threshold; waiting for turn clearance.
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

// --- MQTT OVER TLS CLIENT & OTA STATE ---
WiFiClientSecure gTlsClient;
PubSubClient gMqtt(gTlsClient);
char gTopicCmd[64], gTopicTel[64], gTopicStatus[64], gTopicAck[64], gTopicEvent[64];
bool gOtaReady = false;
bool gOtaWarned = false;

float wrapDeg(float a) { while (a > 180.0f) a -= 360.0f; while (a <= -180.0f) a += 360.0f; return a; }

void publishEvent(const char* kind, const char* detail) {
  if (!gMqtt.connected()) return;
  char buf[320];
  snprintf(buf, sizeof(buf), "{\\"v\\":\\"%s\\",\\"event\\":\\"%s\\",\\"detail\\":\\"%s\\",\\"tMs\\":%lu}",
           MQTT_PROTO_VER, kind, detail, (unsigned long)millis());
  gMqtt.publish(gTopicEvent, buf, false);
}

void publishAck(const char* cmdId, const char* cmd, bool ok, const char* code, const char* msg) {
  if (!gMqtt.connected()) return;
  char buf[384];
  snprintf(buf, sizeof(buf),
           "{\\"v\\":\\"%s\\",\\"cmdId\\":\\"%s\\",\\"cmd\\":\\"%s\\",\\"ok\\":%s,\\"code\\":\\"%s\\",\\"message\\":\\"%s\\",\\"ts\\":%lu}",
           MQTT_PROTO_VER, cmdId, cmd, ok ? "true" : "false", code, msg, (unsigned long)millis());
  gMqtt.publish(gTopicAck, buf, false);
}

void publishStatus(bool online, const char* reason) {
  if (!gMqtt.connected()) return;
  char buf[256];
  snprintf(buf, sizeof(buf),
           "{\\"v\\":\\"%s\\",\\"online\\":%s,\\"state\\":\\"%s\\",\\"mcu\\":\\"%s\\",\\"board\\":\\"%s\\",\\"fwVersion\\":\\"%s\\",\\"dataSource\\":\\"mqtt_hardware\\",\\"reason\\":\\"%s\\",\\"ts\\":%lu}",
           MQTT_PROTO_VER, online ? "true" : "false", online ? "online" : "offline",
           TARGET_MCU, TARGET_BOARD, FW_VERSION, reason, (unsigned long)millis());
  gMqtt.publish(gTopicStatus, buf, true);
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

bool extractJsonStr(const char* json, const char* key, char* out, size_t sz) {
  char pat[32]; snprintf(pat, sizeof(pat), "\\"%s\\":\\"", key);
  const char* p = strstr(json, pat);
  if (!p) return false;
  p += strlen(pat);
  size_t i = 0;
  while (*p && *p != '"' && i + 1 < sz) out[i++] = *p++;
  out[i] = '\\0';
  return (*p == '"');
}

bool extractJsonLong(const char* json, const char* key, long& out) {
  char pat[32]; snprintf(pat, sizeof(pat), "\\"%s\\":", key);
  const char* p = strstr(json, pat);
  if (!p) return false;
  p += strlen(pat);
  while (*p == ' ') p++;
  if (!(*p == '-' || (*p >= '0' && *p <= '9'))) return false;
  out = strtol(p, nullptr, 10);
  return true;
}

bool extractJsonInt64(const char* json, const char* key, int64_t& out) {
  char pat[32]; snprintf(pat, sizeof(pat), "\\"%s\\":", key);
  const char* p = strstr(json, pat);
  if (!p) return false;
  p += strlen(pat);
  while (*p == ' ') p++;
  if (!(*p == '-' || (*p >= '0' && *p <= '9'))) return false;
  out = strtoll(p, nullptr, 10);
  return true;
}

bool extractJsonFloat(const char* json, const char* key, float& out) {
  char pat[32]; snprintf(pat, sizeof(pat), "\\"%s\\":", key);
  const char* p = strstr(json, pat);
  if (!p) return false;
  p += strlen(pat);
  while (*p == ' ') p++;
  if (!(*p == '-' || *p == '.' || (*p >= '0' && *p <= '9'))) return false;
  out = strtof(p, nullptr);
  return true;
}

long computeMissionChecksum(const Waypoint2D* wps, uint8_t count) {
  long sum = 0;
  for (uint8_t i = 0; i < count; i++) {
    long x10 = lroundf(wps[i].xCm * 10.0f);
    long y10 = lroundf(wps[i].yCm * 10.0f);
    sum = (sum + (long)(i + 1) * 31L + x10 * 7L + y10 * 13L) % 65535L;
  }
  return sum < 0 ? -sum : sum;
}

void clearStagingMission() {
  gStagingCount = 0;
  gStagingExpected = 0;
  gStagingExpectedChunks = 0;
  gStagingNextChunk = 0;
  gStagingMissionId[0] = '\\0';
}

bool validateCommandFreshness(int64_t issuedAtMs, long ttlMs) {
  if (issuedAtMs <= 0) return false;
  time_t nowSec = time(nullptr);
  if (nowSec >= 1700000000L) {
    int64_t nowEpochMs = (int64_t)nowSec * 1000LL;
    int64_t ageMs = nowEpochMs - issuedAtMs;
    if (ageMs > (int64_t)ttlMs || ageMs < -5000LL) return false;
    return true;
  }
  int64_t localMs = (int64_t)millis();
  if (!gHostClockAnchored) {
    gHostEpochOffsetMs = issuedAtMs - localMs;
    gHostClockAnchored = true;
    gLastIssuedAtMs = issuedAtMs;
    return true;
  }
  int64_t estNowMs = localMs + gHostEpochOffsetMs;
  int64_t ageMs = estNowMs - issuedAtMs;
  if (ageMs > (int64_t)ttlMs + 1500LL) return false;
  if (issuedAtMs + (int64_t)ttlMs < gLastIssuedAtMs) return false;
  if (ageMs < 0) {
    gHostEpochOffsetMs = issuedAtMs - localMs;
  }
  if (issuedAtMs > gLastIssuedAtMs) gLastIssuedAtMs = issuedAtMs;
  return true;
}

bool isDuplicateCmdId(const char* id) {
  for (uint8_t i = 0; i < gSeenCount; i++) {
    if (strcmp(gSeenIds[i], id) == 0) return true;
  }
  return false;
}

void recordCmdId(const char* id) {
  strncpy(gSeenIds[gSeenHead], id, 31);
  gSeenIds[gSeenHead][31] = '\\0';
  gSeenHead = (gSeenHead + 1) % 16;
  if (gSeenCount < 16) gSeenCount++;
}

void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  if (strcmp(topic, gTopicCmd) != 0) return;
  if (length == 0 || length >= 512) { publishAck("unknown", "REJECTED", false, "PAYLOAD_SIZE", "Invalid payload size"); return; }

  char msg[512];
  memcpy(msg, payload, length);
  msg[length] = '\\0';

  char ver[12] = "", cmdId[32] = "", cmd[24] = "";
  long seq = 0, ttlMs = 0;
  int64_t issuedAtMs = 0;
  if (!extractJsonStr(msg, "v", ver, sizeof(ver)) || strcmp(ver, MQTT_PROTO_VER) != 0) {
    publishAck("unknown", "REJECTED", false, "UNSUPPORTED_VERSION", "Unsupported protocol version"); return;
  }
  if (!extractJsonStr(msg, "cmdId", cmdId, sizeof(cmdId)) || !extractJsonStr(msg, "cmd", cmd, sizeof(cmd))) {
    publishAck("unknown", "REJECTED", false, "MALFORMED_PAYLOAD", "Missing cmdId or cmd"); return;
  }
  if (isDuplicateCmdId(cmdId)) {
    publishAck(cmdId, cmd, false, "DUPLICATE_COMMAND", "Duplicate cmdId rejected"); return;
  }
  if (!extractJsonLong(msg, "seq", seq) || seq <= 0 || seq <= gLastSeq) {
    Serial.print(F("[MQTT REJECT] INVALID_SEQUENCE seq=")); Serial.print(seq);
    Serial.print(F(" last=")); Serial.println(gLastSeq);
    publishAck(cmdId, cmd, false, "INVALID_SEQUENCE", "Non-monotonic sequence"); return;
  }
  if (!extractJsonInt64(msg, "issuedAt", issuedAtMs) || !extractJsonLong(msg, "ttlMs", ttlMs) || ttlMs < 250 || ttlMs > 60000) {
    publishAck(cmdId, cmd, false, "INVALID_TIMING", "Invalid issuedAt or ttlMs"); return;
  }
  if (!validateCommandFreshness(issuedAtMs, ttlMs)) {
    Serial.println(F("[MQTT REJECT] EXPIRED_COMMAND"));
    publishAck(cmdId, cmd, false, "EXPIRED_COMMAND", "Stale or expired command rejected"); return;
  }

  gLastSeq = seq;
  recordCmdId(cmdId);
  gLastHostMs = millis();
  Serial.print(F("[MQTT RX] ")); Serial.println(cmd);

  if (strcmp(cmd, "ID") == 0) {
    publishStatus(true, "id_request");
    publishAck(cmdId, cmd, true, "OK", TARGET_MCU "/" TARGET_BOARD);
  } else if (strcmp(cmd, "PING") == 0) {
    publishAck(cmdId, cmd, true, "PONG", "alive");
  } else if (strcmp(cmd, "E-STOP") == 0 || strcmp(cmd, "STOP") == 0) {
    safeStop(FAULT_ESTOP);
    publishAck(cmdId, cmd, true, "ESTOP_ACTIVE", "Motors halted immediately");
  } else if (strcmp(cmd, "DISARM") == 0) {
    safeStop(FAULT_NONE);
    publishAck(cmdId, cmd, true, "DISARMED", "Motors disarmed");
  } else if (strcmp(cmd, "CLEAR_FAULT") == 0) {
    gFault = FAULT_NONE; safeStop(FAULT_NONE);
    publishAck(cmdId, cmd, true, "FAULT_CLEARED", "Fault cleared; disarmed");
  } else if (strcmp(cmd, "ARM") == 0) {
    if (gFault == FAULT_NONE) {
      gArmed = true; gState = NAV_ARMED_IDLE;
#if HAS_MOTOR_STBY
      hal::writeDigital(PIN_MOTOR_STBY, true);
#endif
      publishAck(cmdId, cmd, true, "ARMED", gImuOk ? "Armed idle" : "Armed (IMU offline: manual only)");
    } else {
      publishAck(cmdId, cmd, false, "SAFETY_CHECK_FAILED", "Clear active fault before ARM");
    }
  } else if (strcmp(cmd, "GO") == 0) {
    if (gArmed && gFault == FAULT_NONE && gImuOk && gNumWaypoints > 0) {
      gPosX = START_X_CM; gPosY = START_Y_CM;
      gOdoPrevL = hal::readAtomicInt32(&gTicksL);
      gOdoPrevR = hal::readAtomicInt32(&gTicksR);
      gWpIdx = 0; gStageIndex = 1; gStageAdvancePending = false; gPostBackupProbe = false; gFrontHaltPending = false;
      gObsHits = 0; gBackupHits = 0; gFrontTurnHits = 0; gBackupClearHits = 0;
      beginWp(0);
      publishAck(cmdId, cmd, true, "NAV_STARTED", "Local nav started");
    }
    else { publishAck(cmdId, cmd, false, "NOT_ARMED", "Requires ARMED state, healthy IMU, and valid mission"); }
  } else if (strcmp(cmd, "CALIBRATE_IMU") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_MANUAL) {
      publishAck(cmdId, cmd, false, "ROBOT_MOVING", "Stop robot before IMU calibration");
      return;
    }
    setMotors(0, 0);
    gLastLPwm = 0; gLastRPwm = 0;
    long reqYaw = (long)START_YAW_DEG;
    float resetYaw = extractJsonLong(msg, "targetYawDeg", reqYaw) ? (float)reqYaw : START_YAW_DEG;
    if (recalibrateImu(resetYaw)) {
      char calMsg[64];
      snprintf(calMsg, sizeof(calMsg), "IMU calibrated, yaw=%.1f deg", gYawDeg);
      publishAck(cmdId, cmd, true, "IMU_CALIBRATED", calMsg);
      publishEvent("IMU_CALIBRATED", calMsg);
    } else {
      publishAck(cmdId, cmd, false, "IMU_CAL_FAILED", "MPU6050 did not respond during calibration");
    }
  } else if (strcmp(cmd, "RESET_ENC") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_MANUAL) {
      publishAck(cmdId, cmd, false, "ROBOT_MOVING", "Stop robot before resetting encoders");
      return;
    }
    portENTER_CRITICAL(&hal::gEncMux);
    gTicksL = 0;
    gTicksR = 0;
    portEXIT_CRITICAL(&hal::gEncMux);
    gSegStartL = 0;
    gSegStartR = 0;
    gOdoPrevL = 0;
    gOdoPrevR = 0;
    publishAck(cmdId, cmd, true, "ENC_RESET", "Encoder ticks reset to 0");
  } else if (strcmp(cmd, "SET_SPEED") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_MANUAL) {
      publishAck(cmdId, cmd, false, "ROBOT_MOVING", "Stop robot before changing straight speed");
      return;
    }
    float spd = 0.0f;
    if (!extractJsonFloat(msg, "cmPerSec", spd) || !isfinite(spd) || spd < 5.0f || spd > 120.0f) {
      publishAck(cmdId, cmd, false, "INVALID_SPEED", "cmPerSec must be in [5, 120]");
      return;
    }
    gStraightCmPerSec = spd;
    char spdMsg[64];
    snprintf(spdMsg, sizeof(spdMsg), "Straight speed set to %.1f cm/s", gStraightCmPerSec);
    Serial.println(spdMsg);
    publishAck(cmdId, cmd, true, "SPEED_OK", spdMsg);
  } else if (strcmp(cmd, "SET_OBSTACLE_STOP") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_BACKUP || gState == NAV_MANUAL) {
      publishAck(cmdId, cmd, false, "ROBOT_MOVING", "Stop robot before changing ultrasonic halt distance");
      return;
    }
    float stopCm = 0.0f;
    if (!extractJsonFloat(msg, "stopCm", stopCm) || !isfinite(stopCm) || stopCm < 1.0f || stopCm > 50.0f || fabsf(stopCm * 2.0f - roundf(stopCm * 2.0f)) > 0.001f) {
      publishAck(cmdId, cmd, false, "INVALID_OBSTACLE_STOP", "stopCm must be in [1, 50]");
      return;
    }
    gStopObsCm = stopCm;
    char stopMsg[72];
    snprintf(stopMsg, sizeof(stopMsg), "Front ultrasonic halt distance set to %.1f cm", gStopObsCm);
    Serial.println(stopMsg);
    publishAck(cmdId, cmd, true, "OBSTACLE_STOP_OK", stopMsg);
  } else if (strcmp(cmd, "SET_BACKUP_TRIGGER") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_BACKUP || gState == NAV_MANUAL) {
      publishAck(cmdId, cmd, false, "ROBOT_MOVING", "Stop robot before changing reverse trigger distance");
      return;
    }
    float backupCm = 0.0f;
    if (!extractJsonFloat(msg, "backupCm", backupCm) || !isfinite(backupCm) || backupCm < 1.0f || backupCm > 30.0f || fabsf(backupCm * 2.0f - roundf(backupCm * 2.0f)) > 0.001f) {
      publishAck(cmdId, cmd, false, "INVALID_BACKUP_TRIGGER", "backupCm must be in [1, 30]");
      return;
    }
    gBackupTriggerCm = backupCm;
    char backupMsg[72];
    snprintf(backupMsg, sizeof(backupMsg), "Reverse trigger set to %.1f cm", gBackupTriggerCm);
    Serial.println(backupMsg);
    publishAck(cmdId, cmd, true, "BACKUP_TRIGGER_OK", backupMsg);
  } else if (strcmp(cmd, "SET_BACKUP_DISTANCE") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_BACKUP || gState == NAV_MANUAL) {
      publishAck(cmdId, cmd, false, "ROBOT_MOVING", "Stop robot before changing reverse travel distance");
      return;
    }
    float distanceCm = 0.0f;
    if (!extractJsonFloat(msg, "distanceCm", distanceCm) || !isfinite(distanceCm) || distanceCm < 2.0f || distanceCm > 18.0f || fabsf(distanceCm * 2.0f - roundf(distanceCm * 2.0f)) > 0.001f) {
      publishAck(cmdId, cmd, false, "INVALID_BACKUP_DISTANCE", "distanceCm must be in [2, 18]");
      return;
    }
    gBackupTargetCm = distanceCm;
    char distanceMsg[72];
    snprintf(distanceMsg, sizeof(distanceMsg), "Reverse travel target set to %.1f cm", gBackupTargetCm);
    Serial.println(distanceMsg);
    publishAck(cmdId, cmd, true, "BACKUP_DISTANCE_OK", distanceMsg);
  } else if (strcmp(cmd, "SET_TUNING") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_MANUAL) {
      publishAck(cmdId, cmd, false, "ROBOT_MOVING", "Stop robot before updating motor tuning");
      return;
    }
    long k = 0, cr = 0, tMin = 0, tMax = 0;
    float tSc = 0.0f;
    if (!extractJsonLong(msg, "kickPwm", k) || !extractJsonLong(msg, "cruisePwm", cr) ||
        !extractJsonFloat(msg, "turnScale", tSc) || !extractJsonLong(msg, "turnMinPwm", tMin) ||
        !extractJsonLong(msg, "turnMaxPwm", tMax)) {
      publishAck(cmdId, cmd, false, "MISSING_ARGUMENTS", "Missing tuning fields");
      return;
    }
    if (k < 0 || k > 255 || cr < 0 || cr > 255 || tMin < 0 || tMin > 255 || tMax < 0 || tMax > 255 || tMax < tMin ||
        !isfinite(tSc) || tSc < 0.1f || tSc > 1.5f) {
      publishAck(cmdId, cmd, false, "INVALID_TUNING", "Tuning values out of range");
      return;
    }
    gKickPwm = (int16_t)k;
    gCruisePwm = (int16_t)cr;
    gTurnScale = tSc;
    gTurnMinPwm = (int16_t)tMin;
    gTurnMaxPwm = (int16_t)tMax;
    char tMsg[80];
    snprintf(tMsg, sizeof(tMsg), "kick=%d cruise=%d scale=%.2f turn=%d-%d", gKickPwm, gCruisePwm, gTurnScale, gTurnMinPwm, gTurnMaxPwm);
    Serial.println(tMsg);
    publishAck(cmdId, cmd, true, "TUNING_OK", tMsg);
  } else if (strcmp(cmd, "SAVE_PRESET") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_BACKUP || gState == NAV_MANUAL) {
      publishAck(cmdId, cmd, false, "ROBOT_MOVING", "Stop robot before saving preset to NVS");
      return;
    }
    if (savePresetToNvs()) {
      Serial.println(F("[NVS] Preset saved permanently"));
      publishAck(cmdId, cmd, true, "PRESET_SAVED", "Preset saved permanently to ESP32 Flash");
      publishEvent("PRESET_SAVED", "Tuning preset stored in ESP32 NVS");
    } else {
      publishAck(cmdId, cmd, false, "NVS_ERROR", "Failed to open ESP32 NVS namespace");
    }
  } else if (strcmp(cmd, "PLAN_ONBOARD") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_BACKUP || gState == NAV_MANUAL) {
      publishAck(cmdId, cmd, false, "ROBOT_MOVING", "Stop robot before running onboard A*");
      return;
    }
    char goalStr[8] = "g1";
    extractJsonStr(msg, "goal", goalStr, sizeof(goalStr));
    bool isGoal2 = (strcmp(goalStr, "g2") == 0 || strcmp(goalStr, "G2") == 0);
    char summary[200];
    if (runOnboardAstarMqtt(isGoal2, summary, sizeof(summary))) {
      Serial.print(F("[ONBOARD A*] ")); Serial.println(summary);
      publishEvent("ONBOARD_PLAN", summary);
      publishAck(cmdId, cmd, true, "ONBOARD_PLAN_OK", summary);
    } else {
      publishAck(cmdId, cmd, false, "PLAN_FAILED", summary);
    }
  } else if (strcmp(cmd, "QUEUE_POSE_CORRECTION") == 0) {
    if (gState != NAV_TURNING) {
      publishAck(cmdId, cmd, false, "NOT_TURNING", "Pose correction is accepted only during a navigation pivot");
      return;
    }
    if (gPoseCorrectionPending) {
      publishAck(cmdId, cmd, false, "CORRECTION_PENDING", "A pose correction is already queued for this turn");
      return;
    }
    float dx = 0.0f, dy = 0.0f;
    if (!extractJsonFloat(msg, "dxCm", dx) || !extractJsonFloat(msg, "dyCm", dy) ||
        !isfinite(dx) || !isfinite(dy) || hypotf(dx, dy) < 0.5f || hypotf(dx, dy) > 8.0f) {
      publishAck(cmdId, cmd, false, "INVALID_CORRECTION", "Pose correction delta magnitude must be in (0.5, 8] cm");
      return;
    }
    gPoseCorrectionDx = dx;
    gPoseCorrectionDy = dy;
    gPoseCorrectionPending = true;
    publishAck(cmdId, cmd, true, "CORRECTION_QUEUED", "Pose correction queued for the next straight segment");
  } else if (strcmp(cmd, "SET_POSE") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_MANUAL) {
      publishAck(cmdId, cmd, false, "ROBOT_MOVING", "Stop robot before syncing pose");
      return;
    }
    float px = 0.0f, py = 0.0f;
    if (!extractJsonFloat(msg, "xCm", px) || !extractJsonFloat(msg, "yCm", py) ||
        !isfinite(px) || !isfinite(py) || px < 0.0f || px > 122.0f || py < 0.0f || py > 122.0f) {
      publishAck(cmdId, cmd, false, "INVALID_POSE", "xCm and yCm must be in [0, 122]");
      return;
    }
    gPosX = px;
    gPosY = py;
    gOdoPrevL = hal::readAtomicInt32(&gTicksL);
    gOdoPrevR = hal::readAtomicInt32(&gTicksR);
    char pMsg[64];
    snprintf(pMsg, sizeof(pMsg), "Pose set to (%.1f, %.1f) cm", gPosX, gPosY);
    Serial.println(pMsg);
    publishAck(cmdId, cmd, true, "POSE_OK", pMsg);
  } else if (strcmp(cmd, "MANUAL") == 0) {
    if (!gArmed || gFault != FAULT_NONE) {
      publishAck(cmdId, cmd, false, "NOT_ARMED", "ARM robot before manual drive");
      return;
    }
    long lPwm = 0, rPwm = 0, durMs = 800;
    if (!extractJsonLong(msg, "lPwm", lPwm) || !extractJsonLong(msg, "rPwm", rPwm)) {
      publishAck(cmdId, cmd, false, "MISSING_ARGUMENTS", "Missing lPwm or rPwm");
      return;
    }
    extractJsonLong(msg, "durationMs", durMs);
    if (durMs < 100) durMs = 100;
    if (durMs > 2500) durMs = 2500;
    gLastLPwm = (int16_t)constrain(lPwm, -255, 255);
    gLastRPwm = (int16_t)constrain(rPwm, -255, 255);
    Serial.print(F("[MANUAL] L=")); Serial.print(gLastLPwm);
    Serial.print(F(" R=")); Serial.print(gLastRPwm);
    Serial.print(F(" dur=")); Serial.println(durMs);
    if (gLastLPwm == 0 && gLastRPwm == 0) {
      gManualTargetL = 0; gManualTargetR = 0;
      gManualKickUntilMs = 0;
      setMotors(0, 0);
      gState = NAV_ARMED_IDLE;
      gManualUntilMs = 0;
    } else {
      gManualTargetL = gLastLPwm;
      gManualTargetR = gLastRPwm;
      uint32_t nowK = millis();
      // Breakaway kickstart at gKickPwm when launching from rest below gKickPwm
      if ((abs(gManualTargetL) < gKickPwm || abs(gManualTargetR) < gKickPwm)) {
        gManualKickUntilMs = nowK + KICK_MS;
        int16_t kL = (gManualTargetL == 0) ? 0 : (gManualTargetL > 0 ? gKickPwm : -gKickPwm);
        int16_t kR = (gManualTargetR == 0) ? 0 : (gManualTargetR > 0 ? gKickPwm : -gKickPwm);
        setMotors(kL, kR);
      } else {
        gManualKickUntilMs = 0;
        setMotors(gManualTargetL, gManualTargetR);
      }
      gState = NAV_MANUAL;
      gManualUntilMs = nowK + (uint32_t)durMs;
    }
    publishAck(cmdId, cmd, true, "MANUAL_OK", "Manual drive active");
  } else if (strcmp(cmd, "MISSION_BEGIN") == 0) {
    if (gState == NAV_MOVING || gState == NAV_TURNING || gState == NAV_MANUAL) {
      publishAck(cmdId, cmd, false, "MISSION_ACTIVE", "Cannot overwrite active mission while moving");
      return;
    }
    char reqMissionId[32] = "";
    long totalWp = 0, totalChunks = 0;
    if (!extractJsonStr(msg, "missionId", reqMissionId, sizeof(reqMissionId)) || reqMissionId[0] == '\\0' ||
        !extractJsonLong(msg, "totalWaypoints", totalWp) || totalWp < 1 || totalWp > MAX_WAYPOINTS ||
        !extractJsonLong(msg, "totalChunks", totalChunks) || totalChunks < 1 || totalChunks > MAX_WAYPOINTS) {
      publishAck(cmdId, cmd, false, "MISSING_ARGUMENTS", "Invalid missionId, totalWaypoints, or totalChunks");
      return;
    }
    clearStagingMission();
    strncpy(gStagingMissionId, reqMissionId, sizeof(gStagingMissionId) - 1);
    gStagingMissionId[sizeof(gStagingMissionId) - 1] = '\\0';
    gStagingExpected = (uint8_t)totalWp;
    gStagingExpectedChunks = (uint8_t)totalChunks;
    gStagingNextChunk = 0;
    publishAck(cmdId, cmd, true, "MISSION_READY", gStagingMissionId);
  } else if (strcmp(cmd, "MISSION_CHUNK") == 0) {
    if (gStagingExpected == 0 || gStagingMissionId[0] == '\\0') {
      publishAck(cmdId, cmd, false, "NO_STAGING_MISSION", "Call MISSION_BEGIN first");
      return;
    }
    char chunkMissionId[32] = "";
    long chunkIdx = -1;
    if (!extractJsonStr(msg, "missionId", chunkMissionId, sizeof(chunkMissionId)) || strcmp(chunkMissionId, gStagingMissionId) != 0) {
      publishAck(cmdId, cmd, false, "MISSION_ID_MISMATCH", "Chunk missionId does not match staging mission");
      return;
    }
    if (!extractJsonLong(msg, "chunkIndex", chunkIdx) || chunkIdx != (long)gStagingNextChunk || chunkIdx >= (long)gStagingExpectedChunks) {
      publishAck(cmdId, cmd, false, "INVALID_CHUNK_ORDER", "Unexpected chunkIndex order");
      return;
    }
    const char* arr = strstr(msg, "\\"waypoints\\":[");
    if (!arr) { publishAck(cmdId, cmd, false, "MISSING_ARGUMENTS", "Missing waypoints array"); return; }
    arr = strchr(arr, '[');
    Waypoint2D tempWps[MAX_WAYPOINTS_PER_CHUNK];
    uint8_t parsedInChunk = 0;
    while (arr) {
      const char* pair = strchr(arr + 1, '[');
      if (!pair) break;
      float wx = 0.0f, wy = 0.0f;
      if (sscanf(pair, "[%f,%f]", &wx, &wy) != 2 || !isfinite(wx) || !isfinite(wy)) {
        publishAck(cmdId, cmd, false, "MALFORMED_WAYPOINT", "Invalid waypoint coordinate");
        return;
      }
      if (parsedInChunk >= MAX_WAYPOINTS_PER_CHUNK) {
        publishAck(cmdId, cmd, false, "CHUNK_TOO_LARGE", "Chunk exceeds max waypoints per chunk");
        return;
      }
      tempWps[parsedInChunk++] = {wx, wy};
      arr = strchr(pair, ']');
    }
    if (parsedInChunk == 0 || (uint16_t)gStagingCount + parsedInChunk > gStagingExpected) {
      publishAck(cmdId, cmd, false, "WAYPOINT_COUNT_MISMATCH", "Chunk waypoint count out of bounds");
      return;
    }
    for (uint8_t i = 0; i < parsedInChunk; i++) {
      gStagingWaypoints[gStagingCount++] = tempWps[i];
    }
    gStagingNextChunk++;
    publishAck(cmdId, cmd, true, "CHUNK_OK", "Waypoints buffered");
  } else if (strcmp(cmd, "MISSION_COMMIT") == 0) {
    if (gStagingExpected == 0 || gStagingMissionId[0] == '\\0') {
      publishAck(cmdId, cmd, false, "NO_STAGING_MISSION", "No staged mission to commit");
      return;
    }
    char commitMissionId[32] = "";
    long expectedChecksum = -1;
    if (!extractJsonStr(msg, "missionId", commitMissionId, sizeof(commitMissionId)) || strcmp(commitMissionId, gStagingMissionId) != 0) {
      publishAck(cmdId, cmd, false, "MISSION_ID_MISMATCH", "Commit missionId mismatch");
      return;
    }
    if (gStagingNextChunk != gStagingExpectedChunks || gStagingCount != gStagingExpected) {
      publishAck(cmdId, cmd, false, "INCOMPLETE_MISSION", "Missing chunks or waypoint count mismatch");
      return;
    }
    if (!extractJsonLong(msg, "checksum", expectedChecksum)) {
      publishAck(cmdId, cmd, false, "MISSING_ARGUMENTS", "Missing mission checksum");
      return;
    }
    long actualChecksum = computeMissionChecksum(gStagingWaypoints, gStagingCount);
    if (actualChecksum != expectedChecksum) {
      clearStagingMission();
      publishAck(cmdId, cmd, false, "CHECKSUM_MISMATCH", "Mission checksum verification failed");
      return;
    }
    for (uint8_t i = 0; i < gStagingCount; i++) gWaypoints[i] = gStagingWaypoints[i];
    gNumWaypoints = gStagingCount;
    strncpy(gActiveMissionId, gStagingMissionId, sizeof(gActiveMissionId) - 1);
    gActiveMissionId[sizeof(gActiveMissionId) - 1] = '\\0';
    clearStagingMission();
    publishAck(cmdId, cmd, true, "MISSION_COMMITTED", gActiveMissionId);
  } else {
    publishAck(cmdId, cmd, false, "UNKNOWN_COMMAND", "Unsupported command");
  }
}

void ensureOtaReady() {
  if (gOtaReady || WiFi.status() != WL_CONNECTED) return;
#ifdef ASTAR_OTA_PASSWORD
  char host[40];
  snprintf(host, sizeof(host), "astar-robot-%s", ASTAR_ROBOT_ID);
  ArduinoOTA.setHostname(host);
  ArduinoOTA.setPassword(ASTAR_OTA_PASSWORD);
  ArduinoOTA.onStart([]() {
    safeStop(FAULT_NONE);
    Serial.println(F("[OTA] Start (motors disarmed)"));
  });
  ArduinoOTA.onEnd([]() {
    Serial.println(F("\\n[OTA] Complete, rebooting..."));
  });
  ArduinoOTA.onError([](ota_error_t error) {
    safeStop(FAULT_NONE);
    Serial.print(F("[OTA] Error code="));
    Serial.println((uint8_t)error);
  });
  ArduinoOTA.begin();
  gOtaReady = true;
  Serial.print(F("[OTA] Ready: ")); Serial.print(host);
  Serial.print(F(" @ ")); Serial.println(WiFi.localIP());
#else
  if (!gOtaWarned) {
    gOtaWarned = true;
    Serial.println(F("[OTA] Disabled: define ASTAR_OTA_PASSWORD in astar_secrets.h to enable wireless upload."));
  }
#endif
}

void ensureConnectivity(uint32_t nowMs) {
  if (WiFi.status() != WL_CONNECTED) {
    if (gArmed) safeStop(FAULT_MQTT_LOST);
    return;
  }
  ensureOtaReady();
  if (gMqtt.connected()) {
    gMqttLostAtMs = 0;
    return;
  }
  if (gArmed) {
    if (gMqttLostAtMs == 0) gMqttLostAtMs = nowMs;
    if (nowMs - gMqttLostAtMs >= COMM_TO_MS) safeStop(FAULT_MQTT_LOST);
  }
  if (nowMs - gLastMqttTryMs < 3000UL) return;
  gLastMqttTryMs = nowMs;

  char clientId[48];
  snprintf(clientId, sizeof(clientId), "astar_esp32_%s_%04X", ASTAR_ROBOT_ID, (uint16_t)(ESP.getEfuseMac() & 0xFFFF));
  const char* lwtPayload = "{\\"v\\":\\"1.0\\",\\"online\\":false,\\"state\\":\\"offline\\",\\"reason\\":\\"lwt\\"}";

  // Connect with username/password + retained LWT; NEVER auto-ARM or resume movement on reconnect!
  if (gMqtt.connect(clientId, ASTAR_MQTT_USERNAME, ASTAR_MQTT_PASSWORD, gTopicStatus, 1, true, lwtPayload)) {
    gLastSeq = 0; // Reset monotonic session window on clean reconnect
    gHostClockAnchored = false;
    gLastIssuedAtMs = 0;
    clearStagingMission();
    gMqtt.subscribe(gTopicCmd, 1);
    publishStatus(true, "mqtt_connected");
    Serial.println(F("[MQTT] Connected to EMQX Cloud"));
  } else {
    Serial.print(F("[MQTT] Connect failed rc="));
    Serial.println(gMqtt.state());
  }
}

void pollLocalSerialEstop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\\r') continue;
    if (c == '\\n') {
      gSerialRx[gSerialRxLen] = '\\0';
      if (strcmp(gSerialRx, "STOP") == 0 || strcmp(gSerialRx, "E-STOP") == 0) { safeStop(FAULT_ESTOP); Serial.println(F("V1,ACK,STOP")); }
      else if (strcmp(gSerialRx, "DISARM") == 0) { safeStop(FAULT_NONE); Serial.println(F("V1,ACK,DISARM")); }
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
    float halt = gPrefs.getFloat("halt", STOP_OBS_CM);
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

bool runOnboardAstarMqtt(bool isGoal2, char* outSummary, size_t outSize) {
  const uint8_t CELL_CM = 2;
  const uint8_t GRID_N = 61;
  const uint16_t CELLS = GRID_N * GRID_N;      // 3,721
  const uint16_t STATES = CELLS * 4;           // 14,884
  const uint16_t HEAP_CAP = 2048;
  const uint16_t INF16 = 0xFFFF;
  const int8_t DX[4] = { 1, 0, -1, 0 };
  const int8_t DY[4] = { 0, 1, 0, -1 };
  struct OnbWall { float x1, y1, x2, y2; };
  const OnbWall walls[4] = {
    {  0.0f, 90.0f,  32.0f, 90.0f },
    { 30.0f, 67.0f,  92.0f, 67.0f },
    { 30.0f, 35.0f,  30.0f, 67.0f },
    { 90.0f, 32.0f, 122.0f, 32.0f }
  };
  struct OnbHeap { uint16_t f; uint16_t k; };

  uint32_t t0 = millis();
  // Compact bitsets + uint16_t tables (~70 KB peak vs ~177 KB previously) so A* fits alongside Wi-Fi+TLS!
  const uint16_t cellBytes = (uint16_t)((CELLS + 7) >> 3);
  const uint16_t closedBytes = (uint16_t)((STATES + 7) >> 3);
  uint8_t* wall    = (uint8_t*)calloc(cellBytes, 1);
  uint8_t* blocked = (uint8_t*)calloc(cellBytes, 1);
  uint8_t* closed  = (uint8_t*)calloc(closedBytes, 1);
  uint16_t* gScore = (uint16_t*)malloc(sizeof(uint16_t) * STATES);
  uint16_t* parent = (uint16_t*)malloc(sizeof(uint16_t) * STATES);
  OnbHeap* heap    = (OnbHeap*)malloc(sizeof(OnbHeap) * HEAP_CAP);
  if (!wall || !blocked || !closed || !gScore || !parent || !heap) {
    uint32_t freeH = ESP.getFreeHeap();
    free(wall); free(blocked); free(closed); free(gScore); free(parent); free(heap);
    snprintf(outSummary, outSize, "OUT_OF_HEAP free=%luB maxBlk=%luB",
             (unsigned long)freeH, (unsigned long)ESP.getMaxAllocHeap());
    return false;
  }

  auto getBit = [](const uint8_t* arr, uint16_t idx) -> bool { return (arr[idx >> 3] & (1U << (idx & 7))) != 0; };
  auto setBit = [](uint8_t* arr, uint16_t idx) { arr[idx >> 3] |= (uint8_t)(1U << (idx & 7)); };

  for (uint8_t s = 0; s < 4; s++) {
    for (int j = 0; j < GRID_N; j++) {
      float Y = ((float)j + 0.5f) * 2.0f;
      if (Y < walls[s].y1 - 1.0f || Y >= walls[s].y2 + 1.0f) continue;
      for (int i = 0; i < GRID_N; i++) {
        float X = ((float)i + 0.5f) * 2.0f;
        if (X >= walls[s].x1 - 1.0f && X < walls[s].x2 + 1.0f) setBit(wall, (uint16_t)(j * GRID_N + i));
      }
    }
  }
  const float safetyR = hypotf(16.5f, 15.5f) * 0.5f + 1.0f;
  const float R = safetyR / (float)CELL_CM;
  const int K = (int)ceilf(R) + 1;
  const float lim = R + 0.5f;
  for (int j = 0; j < GRID_N; j++) {
    float Y = ((float)j + 0.5f) * 2.0f;
    for (int i = 0; i < GRID_N; i++) {
      float X = ((float)i + 0.5f) * 2.0f;
      if (fminf(fminf(X, Y), fminf(122.0f - X, 122.0f - Y)) < safetyR) setBit(blocked, (uint16_t)(j * GRID_N + i));
      if (getBit(wall, (uint16_t)(j * GRID_N + i))) {
        for (int b = -K; b <= K; b++) {
          int v = j + b; if (v < 0 || v >= GRID_N) continue;
          for (int a = -K; a <= K; a++) {
            int u = i + a; if (u < 0 || u >= GRID_N) continue;
            if (hypotf((float)a, (float)b) <= lim) setBit(blocked, (uint16_t)(v * GRID_N + u));
          }
        }
      }
    }
  }

  int sx = 54, sy = 7; // Start (108, 15) -> cell (54, 7)
  int gx = isGoal2 ? 53 : 8;
  int gy = 53;         // Goal 1 (16, 106) / Goal 2 (106, 106)
  if (getBit(blocked, (uint16_t)(sy * GRID_N + sx)) || getBit(blocked, (uint16_t)(gy * GRID_N + gx))) {
    bool sb = getBit(blocked, (uint16_t)(sy * GRID_N + sx));
    free(wall); free(blocked); free(closed); free(gScore); free(parent); free(heap);
    snprintf(outSummary, outSize, "%s", sb ? "START_BLOCKED" : "GOAL_BLOCKED");
    return false;
  }

  memset(gScore, 0xFF, sizeof(uint16_t) * STATES);
  memset(parent, 0xFF, sizeof(uint16_t) * STATES);
  uint16_t hLen = 0;
  auto pushH = [&](uint16_t f, uint16_t k) {
    if (hLen >= HEAP_CAP) return;
    uint16_t i = hLen++;
    heap[i] = { f, k };
    while (i > 0) {
      uint16_t p = (i - 1) >> 1;
      if (heap[p].f <= heap[i].f) break;
      OnbHeap t = heap[p]; heap[p] = heap[i]; heap[i] = t; i = p;
    }
  };
  auto popH = [&]() -> OnbHeap {
    OnbHeap top = heap[0];
    OnbHeap last = heap[--hLen];
    if (hLen > 0) {
      heap[0] = last;
      uint16_t i = 0;
      for (;;) {
        uint16_t m = i, a = (uint16_t)(2 * i + 1), b = (uint16_t)(a + 1);
        if (a < hLen && heap[a].f < heap[m].f) m = a;
        if (b < hLen && heap[b].f < heap[m].f) m = b;
        if (m == i) break;
        OnbHeap t = heap[m]; heap[m] = heap[i]; heap[i] = t; i = m;
      }
    }
    return top;
  };

  uint16_t k0 = (uint16_t)((sy * GRID_N + sx) * 4 + 2); // Heading 2 = Barat (180 deg)
  gScore[k0] = 0;
  pushH((uint16_t)(abs(sx - gx) + abs(sy - gy)), k0);

  uint16_t endSt = INF16;
  uint16_t expanded = 0;
  while (hLen > 0) {
    OnbHeap cur = popH();
    uint16_t k = cur.k;
    if (getBit(closed, k)) continue;
    setBit(closed, k);
    expanded++;
    uint8_t d = (uint8_t)(k & 3);
    uint16_t c = (uint16_t)(k >> 2);
    int x = (int)(c % GRID_N), y = (int)(c / GRID_N);
    if (x == gx && y == gy) { endSt = k; break; }
    uint16_t curG = gScore[k];
    for (uint8_t nd = 0; nd < 4; nd++) {
      int nx = x + DX[nd], ny = y + DY[nd];
      if (nx < 0 || ny < 0 || nx >= GRID_N || ny >= GRID_N) continue;
      if (getBit(blocked, (uint16_t)(ny * GRID_N + nx))) continue;
      uint8_t dd = (uint8_t)((nd - d + 4) % 4);
      uint16_t turnCost = dd ? (uint16_t)(3 * (dd == 2 ? 2 : 1)) : 0;
      uint16_t nk = (uint16_t)((ny * GRID_N + nx) * 4 + nd);
      uint16_t nc = (uint16_t)(curG + 1 + turnCost);
      if (nc < gScore[nk]) {
        gScore[nk] = nc;
        parent[nk] = k;
        pushH((uint16_t)(nc + abs(nx - gx) + abs(ny - gy)), nk);
      }
    }
  }

  uint32_t elapsedMs = millis() - t0;
  if (endSt == INF16) {
    free(wall); free(blocked); free(closed); free(gScore); free(parent); free(heap);
    snprintf(outSummary, outSize, "NO_PATH_FOUND expanded=%u t=%lums", (unsigned)expanded, (unsigned long)elapsedMs);
    return false;
  }

  uint16_t pLen = 0;
  for (uint16_t k = endSt; k != INF16; k = parent[k]) pLen++;
  uint16_t* rev = (uint16_t*)malloc(sizeof(uint16_t) * pLen);
  if (!rev) {
    free(wall); free(blocked); free(closed); free(gScore); free(parent); free(heap);
    snprintf(outSummary, outSize, "OUT_OF_HEAP_REV pLen=%u", (unsigned)pLen);
    return false;
  }
  uint16_t idx = pLen;
  for (uint16_t k = endSt; k != INF16; k = parent[k]) rev[--idx] = k;

  uint8_t wpCount = 0;
  float prevX = START_X_CM, prevY = START_Y_CM, totalDist = 0.0f;
  char pathBuf[112] = "";
  size_t pathPos = 0;
  for (uint16_t i = 1; i < pLen; i++) {
    uint8_t curD = (uint8_t)(rev[i] & 3);
    if (i == pLen - 1 || curD != (uint8_t)(rev[i + 1] & 3)) {
      if (wpCount >= MAX_WAYPOINTS) break;
      float wx = ((float)((rev[i] >> 2) % GRID_N) + 0.5f) * 2.0f;
      float wy = ((float)((rev[i] >> 2) / GRID_N) + 0.5f) * 2.0f;
      gWaypoints[wpCount].xCm = wx;
      gWaypoints[wpCount].yCm = wy;
      totalDist += hypotf(wx - prevX, wy - prevY);
      prevX = wx; prevY = wy;
      if (pathPos + 14 < sizeof(pathBuf)) {
        pathPos += (size_t)snprintf(pathBuf + pathPos, sizeof(pathBuf) - pathPos,
                                    "%s(%.0f,%.0f)", wpCount ? "->" : "", wx, wy);
      }
      wpCount++;
    }
  }

  free(rev); free(wall); free(blocked); free(closed); free(gScore); free(parent); free(heap);
  if (wpCount == 0) {
    snprintf(outSummary, outSize, "EMPTY_PATH");
    return false;
  }

  gNumWaypoints = wpCount;
  gWpIdx = 0;
  gStageIndex = 0;
  strncpy(gActiveMissionId, isGoal2 ? "onboard-g2" : "onboard-g1", sizeof(gActiveMissionId) - 1);
  gActiveMissionId[sizeof(gActiveMissionId) - 1] = '\\0';
  snprintf(outSummary, outSize, "goal=%s wps=%u dist=%.1fcm exp=%u t=%lums path=%s",
           isGoal2 ? "G2" : "G1", (unsigned)wpCount, totalDist, (unsigned)expanded,
           (unsigned long)elapsedMs, pathBuf);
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

  snprintf(gTopicCmd,    sizeof(gTopicCmd),    "astar/robot/%s/cmd",       ASTAR_ROBOT_ID);
  snprintf(gTopicTel,    sizeof(gTopicTel),    "astar/robot/%s/telemetry", ASTAR_ROBOT_ID);
  snprintf(gTopicStatus, sizeof(gTopicStatus), "astar/robot/%s/status",    ASTAR_ROBOT_ID);
  snprintf(gTopicAck,    sizeof(gTopicAck),    "astar/robot/%s/ack",       ASTAR_ROBOT_ID);
  snprintf(gTopicEvent,  sizeof(gTopicEvent),  "astar/robot/%s/event",     ASTAR_ROBOT_ID);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(ASTAR_WIFI_SSID, ASTAR_WIFI_PASSWORD);
  Serial.print(F("[WIFI] Connecting to SSID: ")); Serial.println(ASTAR_WIFI_SSID);

  // TLS CA Verification using verified DigiCert Global Root G2 (NEVER setInsecure)
  gTlsClient.setCACert(ASTAR_EMQX_CA_CERT);
  gMqtt.setServer(ASTAR_MQTT_HOST, ASTAR_MQTT_PORT);
  gMqtt.setBufferSize(1024);
  gMqtt.setKeepAlive(20);
  gMqtt.setCallback(onMqttMessage);
}

void loop() {
  uint32_t nowMs = millis();
  pollLocalSerialEstop();
  ensureConnectivity(nowMs);
  // Only service wireless OTA while robot is strictly DISARMED
  if (gOtaReady && !gArmed) ArduinoOTA.handle();
  if (gMqtt.connected()) gMqtt.loop();
  nowMs = millis(); // Refresh after MQTT callback so nowMs >= gLastHostMs (prevents uint32 underflow)

  updateImu();
  updateOdometry(nowMs);
  updateUltrasonic(nowMs);

  // Manual WASD pulse drive (auto-stops after durationMs for safety)
  if (gArmed && gState == NAV_MANUAL) {
    if (HOST_CMD_TO_MS > 0 && gLastHostMs > 0 && nowMs >= gLastHostMs && (nowMs - gLastHostMs) > HOST_CMD_TO_MS) {
      safeStop(FAULT_COMM_TIMEOUT);
    } else if (gLastLPwm > 0 && gLastRPwm > 0 && gObsHits >= 2) {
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

  // Local navigation & safety loop — internet latency is NEVER in the motor feedback loop
  if (gArmed && (gState == NAV_TURNING || gState == NAV_MOVING || gState == NAV_BACKUP)) {
    if (!gImuOk) { safeStop(FAULT_IMU); }
    else if (HOST_CMD_TO_MS > 0 && gLastHostMs > 0 && nowMs >= gLastHostMs && (nowMs - gLastHostMs) > HOST_CMD_TO_MS) { safeStop(FAULT_COMM_TIMEOUT); }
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
      } else if (ultrasonicFresh(gFrontRange.valid, gFrontRange.sampleCount, gFrontRange.lastReadMs, nowMs) &&
                 gBackupHits >= 2 && gFrontRange.rawCm <= gBackupTriggerCm) {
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
        if (gWpIdx >= gNumWaypoints) { gStageIndex = gNumWaypoints; gStageAdvancePending = false; setMotors(0, 0); gLastLPwm = 0; gLastRPwm = 0; gArmed = false; gState = NAV_GOAL_REACHED; publishEvent("GOAL_REACHED", gActiveMissionId); }
        else { gStageAdvancePending = true; beginWp(gWpIdx); }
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

  if (gMqtt.connected() && (nowMs - gLastTelMs >= 250UL)) {
    gLastTelMs = nowMs;
    char tel[1024];
    int32_t encL = hal::readAtomicInt32(&gTicksL);
    int32_t encR = hal::readAtomicInt32(&gTicksR);
#if HAS_TRIPLE_ULTRASONIC
    int telLen = snprintf(tel, sizeof(tel),
             "{\\"v\\":\\"%s\\",\\"tMs\\":%lu,\\"mcu\\":\\"%s\\",\\"board\\":\\"%s\\",\\"fwVersion\\":\\"%s\\",\\"xCm\\":%.1f,\\"yCm\\":%.1f,\\"yawDeg\\":%.1f,\\"leftCm\\":%.1f,\\"frontCm\\":%.1f,\\"obstacleStopCm\\":%.1f,\\"obstacleBackupTriggerCm\\":%.1f,\\"obstacleBackupDistanceCm\\":%.1f,\\"backupDistanceCm\\":%.1f,\\"stageIndex\\":%u,\\"stageCount\\":%u,\\"postBackupProbe\\":%s,\\"rightCm\\":%.1f,\\"lPwm\\":%d,\\"rPwm\\":%d,\\"encLeftTicks\\":%ld,\\"encRightTicks\\":%ld,\\"imuOk\\":%s,\\"navState\\":\\"%s\\",\\"armed\\":%s,\\"fault\\":\\"%s\\",\\"missionId\\":\\"%s\\",\\"dataSource\\":\\"mqtt_hardware\\"}",
             MQTT_PROTO_VER, (unsigned long)nowMs, TARGET_MCU, TARGET_BOARD, FW_VERSION,
             gPosX, gPosY, gYawDeg, gLeftCm, gFrontCm, gStopObsCm, gBackupTriggerCm, gBackupTargetCm, gBackupDistanceCm, (unsigned)gStageIndex, (unsigned)gNumWaypoints, gPostBackupProbe ? "true" : "false", gRightCm, gLastLPwm, gLastRPwm, (long)encL, (long)encR,
             gImuOk ? "true" : "false", navStateName(gState), gArmed ? "true" : "false",
             faultName(gFault), gActiveMissionId);
#else
    int telLen = snprintf(tel, sizeof(tel),
             "{\\"v\\":\\"%s\\",\\"tMs\\":%lu,\\"mcu\\":\\"%s\\",\\"board\\":\\"%s\\",\\"fwVersion\\":\\"%s\\",\\"xCm\\":%.1f,\\"yCm\\":%.1f,\\"yawDeg\\":%.1f,\\"frontCm\\":%.1f,\\"obstacleStopCm\\":%.1f,\\"obstacleBackupTriggerCm\\":%.1f,\\"obstacleBackupDistanceCm\\":%.1f,\\"backupDistanceCm\\":%.1f,\\"stageIndex\\":%u,\\"stageCount\\":%u,\\"postBackupProbe\\":%s,\\"lPwm\\":%d,\\"rPwm\\":%d,\\"encLeftTicks\\":%ld,\\"encRightTicks\\":%ld,\\"imuOk\\":%s,\\"navState\\":\\"%s\\",\\"armed\\":%s,\\"fault\\":\\"%s\\",\\"missionId\\":\\"%s\\",\\"dataSource\\":\\"mqtt_hardware\\"}",
             MQTT_PROTO_VER, (unsigned long)nowMs, TARGET_MCU, TARGET_BOARD, FW_VERSION,
             gPosX, gPosY, gYawDeg, gFrontCm, gStopObsCm, gBackupTriggerCm, gBackupTargetCm, gBackupDistanceCm, (unsigned)gStageIndex, (unsigned)gNumWaypoints, gPostBackupProbe ? "true" : "false", gLastLPwm, gLastRPwm, (long)encL, (long)encR,
             gImuOk ? "true" : "false", navStateName(gState), gArmed ? "true" : "false",
             faultName(gFault), gActiveMissionId);
#endif
    if (telLen > 0 && (size_t)telLen < sizeof(tel)) {
      gMqtt.publish(gTopicTel, tel, false);
    } else {
      Serial.printf("[MQTT] Telemetry JSON overflow: required=%d capacity=%u\n", telLen, (unsigned)sizeof(tel));
    }
  }
}
`;

  const fqbn = hwConfig.fqbn || board.fqbn;
  const filename = `astar_robot_${board.id.replace(/[^a-z0-9_-]/gi, '_')}_mqtt.ino`;

  return {
    ok: true,
    blocked: false,
    validation,
    filename,
    boardId: board.id,
    fqbn,
    family: family.name,
    transport: 'mqtt_tls',
    libraries: validation.libraries,
    buildInstructions: [
      `Board: ${board.name} (FQBN: ${fqbn})`,
      `Core: ${family.corePackage} (${board.framework}) | Required Library: PubSubClient (>= 2.8)`,
      `Secrets: Copy firmware/config/astar_secrets.example.h -> astar_secrets.h in the sketch folder and enter local Wi-Fi, EMQX, and OTA credentials.`,
      `Wireless OTA: Define ASTAR_OTA_PASSWORD in astar_secrets.h. Upload once via USB; subsequent uploads work over local Wi-Fi (Network Port astar-robot-<id>) while DISARMED.`,
      `TLS CA: Uses DigiCert Global Root G2 (firmware/certs/emqxsl-ca.crt). Never uses setInsecure().`,
      `Compile check: arduino-cli compile --fqbn ${fqbn} <folder_sketch>`,
      `Safety: Motors DISABLED on boot. USB Serial STOP/DISARM remains active even if Wi-Fi/MQTT disconnects.`
    ],
    code
  };
}
