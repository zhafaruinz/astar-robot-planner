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
const float STOP_OBS_CM   = ${safety.obstacleStopCm ?? 10}.0f;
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
#include <math.h>
#include <string.h>
#include <time.h>
#include "astar_secrets.h"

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
const int16_t  KICK_PWM         = 100;   // Breakaway pulse PWM to overcome static deadband
const uint32_t KICK_MS          = 60UL;  // Breakaway pulse duration from standstill
const int16_t  DRIVE_CRUISE_PWM = 85;    // Straight cruise PWM after kickstart (slow & safe)
const float    STRAIGHT_CM_PER_SEC = 28.0f; // Default measured: 7 cm per 250 ms at PWM 85
float          gStraightCmPerSec   = STRAIGHT_CM_PER_SEC; // Live-tunable via MQTT SET_SPEED
const float TURN_SCALE      = 0.50f;  // Linear turn PWM ratio relative to cruise PWM
const float TURN_SLOW_DEG   = 22.0f;  // Enter pulse-and-coast braking zone below this error (deg)
const float TURN_TOL_DEG    = 5.0f;   // Stop turning cleanly inside this tolerance (deg)
const int16_t TURN_MIN_PWM  = 75;     // Sustaining PWM after breakaway
const int16_t TURN_MAX_PWM  = 98;
// Runtime motor & turn tuning (live-tunable via MQTT SET_TUNING without re-flashing)
int16_t gKickPwm    = KICK_PWM;
int16_t gCruisePwm  = DRIVE_CRUISE_PWM;
float   gTurnScale  = TURN_SCALE;
int16_t gTurnMinPwm = TURN_MIN_PWM;
int16_t gTurnMaxPwm = TURN_MAX_PWM;
const uint32_t TURN_PULSE_ON_MS  = 28UL;
const uint32_t TURN_PULSE_OFF_MS = 70UL;
const uint32_t TURN_SETTLE_MS    = 120UL;
uint32_t gTurnPulseMs = 0;
bool gTurnPulseActive = false;
uint32_t gTurnSettleMs = 0;
uint32_t gTurnStallMs = 0;
float    gTurnBestErr = 180.0f;
int16_t  gTurnStallBoost = 0;
uint32_t gMoveKickUntilMs = 0;
uint32_t gMoveStartMs = 0;
uint32_t gBackupStartMs = 0;
const float    BACKUP_CLEAR_CM = 15.0f; // Reverse until front wall clears this distance (cm)
const uint32_t BACKUP_MAX_MS   = 350UL; // Max reverse recovery duration (ms)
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
#define HAL_ISR_ATTR IRAM_ATTR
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

// --- ULTRASONIC DRIVER (ROUND-ROBIN ANTI-CROSSTALK) ---
uint32_t gLastUsMs = 0;
float gLeftCm = 999.0f, gFrontCm = 999.0f, gRightCm = 999.0f;
uint8_t gObsHits = 0;
uint8_t gFrontTurnHits = 0;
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
  if (nowMs - gLastUsMs < 50UL) return; // 50ms per sensor prevents acoustic crosstalk
  gLastUsMs = nowMs;
  if (gUsSlot == 0) {
    gLeftCm = readUltrasonicPin(PIN_US_L_TRIG, PIN_US_L_ECHO);
  } else if (gUsSlot == 1) {
    gFrontCm = readUltrasonicPin(PIN_US_TRIG, PIN_US_ECHO);
    if (gFrontCm < STOP_OBS_CM) { if (gObsHits < 5) gObsHits++; } else { gObsHits = 0; }
    if (gFrontCm > 0.5f && gFrontCm <= FRONT_TURN_CM) { if (gFrontTurnHits < 5) gFrontTurnHits++; } else { gFrontTurnHits = 0; }
  } else {
    gRightCm = readUltrasonicPin(PIN_US_R_TRIG, PIN_US_R_ECHO);
  }
  gUsSlot = (gUsSlot + 1) % 3;
#else
  if (nowMs - gLastUsMs < 60UL) return;
  gLastUsMs = nowMs;
  gFrontCm = readUltrasonicPin(PIN_US_TRIG, PIN_US_ECHO);
  if (gFrontCm < STOP_OBS_CM) { if (gObsHits < 5) gObsHits++; } else { gObsHits = 0; }
  if (gFrontCm > 0.5f && gFrontCm <= FRONT_TURN_CM) { if (gFrontTurnHits < 5) gFrontTurnHits++; } else { gFrontTurnHits = 0; }
#endif
}

// --- NAVIGATION & SAFETY STATE ---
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
  if (gState == NAV_MOVING) {
    float ds = gStraightCmPerSec * dtSec;
    float rad = gYawDeg * 0.01745329f;
    gPosX += ds * cosf(rad);
    gPosY += ds * sinf(rad);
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
  char buf[192];
  snprintf(buf, sizeof(buf), "{\\"v\\":\\"%s\\",\\"event\\":\\"%s\\",\\"detail\\":\\"%s\\",\\"tMs\\":%lu}",
           MQTT_PROTO_VER, kind, detail, (unsigned long)millis());
  gMqtt.publish(gTopicEvent, buf, false);
}

void publishAck(const char* cmdId, const char* cmd, bool ok, const char* code, const char* msg) {
  if (!gMqtt.connected()) return;
  char buf[256];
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
  gArmed = false;
  if (f != FAULT_NONE) { gFault = f; gState = NAV_FAULT_STOP; publishEvent("SAFETY_STOP", faultName(f)); }
  else { gState = NAV_DISARMED; }
}

void beginWp(uint8_t idx) {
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
      gWpIdx = 0; beginWp(0);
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
      if (gFrontCm >= BACKUP_CLEAR_CM || (nowMs - gBackupStartMs) >= BACKUP_MAX_MS) {
        setMotors(0, 0);
        gLastLPwm = 0; gLastRPwm = 0;
        gObsHits = 0;
        gFrontTurnHits = 0;
        gWpIdx++;
        publishEvent("FRONT_WALL_TURN", gActiveMissionId);
        beginWp(gWpIdx);
      } else {
        int16_t rev = -gCruisePwm;
        gLastLPwm = rev; gLastRPwm = rev;
        setMotors(gLastLPwm, gLastRPwm);
      }
    }
    else if (gObsHits >= 2) {
      // During NAV_MOVING with a next turn, reverse briefly (NAV_BACKUP) to clear the wall & update odometry before turning
      if (gState == NAV_MOVING && (gWpIdx + 1) < gNumWaypoints && (nowMs - gMoveStartMs) > 250UL) {
        gBackupStartMs = nowMs;
        gState = NAV_BACKUP;
        int16_t rev = -gCruisePwm;
        gLastLPwm = rev; gLastRPwm = rev;
        setMotors(gLastLPwm, gLastRPwm);
        publishEvent("FRONT_WALL_BACKUP", gActiveMissionId);
      } else {
        safeStop(FAULT_OBSTACLE);
      }
    }
    else if (gState == NAV_TURNING) {
      float err = wrapDeg(gTargetYaw - gYawDeg);
      if (fabsf(err) <= TURN_TOL_DEG) {
        setMotors(0, 0);
        gLastLPwm = 0; gLastRPwm = 0;
        gTurnPulseActive = false;
        gTurnStallBoost = 0;
        gTurnBestErr = 180.0f;
        gTurnStallMs = nowMs;
        if (gTurnSettleMs == 0) gTurnSettleMs = nowMs;
        if (nowMs - gTurnSettleMs >= TURN_SETTLE_MS) {
          gTurnSettleMs = 0;
          gSegStartL = hal::readAtomicInt32(&gTicksL);
          gSegStartR = hal::readAtomicInt32(&gTicksR);
          resetStraightPid();
          gMoveStartMs = nowMs;
          gMoveKickUntilMs = nowMs + KICK_MS;
          gState = NAV_MOVING;
        }
      } else {
        gTurnSettleMs = 0;
        int8_t dir = (err > 0.0f) ? 1 : -1;
        float absErr = fabsf(err);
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
          // Near target: pulse-and-coast with anti-stall boost (breaks stiction on undershoot)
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
    } else if (gState == NAV_MOVING) {
#if USE_TIME_BASED_NAV
      float tr = ((float)(nowMs - gMoveStartMs) * 0.001f) * gStraightCmPerSec;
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
      if (hasNextWp) {
        // Ultrasonic-prioritized turn trigger: A* provides turn direction; sensors decide WHEN to turn.
        bool frontWallClose = (gFrontTurnHits >= 2 && tr >= gSegDist * 0.35f);
        if (frontWallClose) {
          turnReady = true;
        } else if (tr >= gSegDist && tr < (gSegDist + SIDE_ASSIST_MAX_CM)) {
          // If a front wall is visibly ahead (<= 40 cm), hold straight until reaching corner distance (<= FRONT_TURN_CM + 4)
          bool waitingForFrontWall = (gFrontCm > (FRONT_TURN_CM + 4.0f) && gFrontCm <= 40.0f);
          if (!waitingForFrontWall) {
            turnReady = true;
#if HAS_TRIPLE_ULTRASONIC
            Waypoint2D curWp = gWaypoints[gWpIdx];
            Waypoint2D nxtWp = gWaypoints[gWpIdx + 1];
            float nextYaw = wrapDeg(atan2f(nxtWp.yCm - curWp.yCm, nxtWp.xCm - curWp.xCm) * 57.2957795f);
            float dTurn = wrapDeg(nextYaw - gTargetYaw);
            if (dTurn > 45.0f && gLeftCm < OPEN_SIDE_CM) {
              turnReady = false; // Next turn is LEFT, wait until left corridor opens
            } else if (dTurn < -45.0f && gRightCm < OPEN_SIDE_CM) {
              turnReady = false; // Next turn is RIGHT, wait until right corridor opens
            }
#endif
          }
        } else if (tr >= (gSegDist + SIDE_ASSIST_MAX_CM)) {
          turnReady = true; // Safety fallback if sensors timeout (e.g. angled wall reading 999 cm)
        }
      } else {
        turnReady = (tr >= gSegDist); // Final segment: stop at Goal
      }
      if (turnReady) {
        // Keep continuous odometry pose (do not snap) so LIVE tracker shows real drift
        gWpIdx++;
        if (gWpIdx >= gNumWaypoints) { setMotors(0, 0); gLastLPwm = 0; gLastRPwm = 0; gArmed = false; gState = NAV_GOAL_REACHED; publishEvent("GOAL_REACHED", gActiveMissionId); }
        else { beginWp(gWpIdx); }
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
        float uWall = 0.0f;
#if HAS_TRIPLE_ULTRASONIC
        bool lValid = (gLeftCm > 1.0f && gLeftCm < WALL_MAX_CM);
        bool rValid = (gRightCm > 1.0f && gRightCm < WALL_MAX_CM);
        if (lValid && rValid) {
          // Left farther than Right => closer to right wall => steer LEFT (+corr)
          uWall = constrain(KP_WALL * (gLeftCm - gRightCm), -25.0f, 25.0f);
        } else if (rValid && gRightCm < WALL_REPEL_CM) {
          uWall = constrain(KP_WALL * 1.5f * (WALL_REPEL_CM - gRightCm), 0.0f, 25.0f);
        } else if (lValid && gLeftCm < WALL_REPEL_CM) {
          uWall = -constrain(KP_WALL * 1.5f * (WALL_REPEL_CM - gLeftCm), 0.0f, 25.0f);
        }
#endif
        float yawBlend = (uWall != 0.0f) ? (0.45f * uYaw) : uYaw;
        int16_t corr = (int16_t)constrain(uWall + yawBlend + uEnc, -60.0f, 60.0f);
        int16_t base = ((long)(nowMs - gMoveKickUntilMs) < 0) ? gKickPwm : gCruisePwm;
        gLastLPwm = constrain(base - corr, -MAX_PWM, MAX_PWM);
        gLastRPwm = constrain(base + corr, -MAX_PWM, MAX_PWM);
        setMotors(gLastLPwm, gLastRPwm);
      }
    }
  }

  if (gMqtt.connected() && (nowMs - gLastTelMs >= 250UL)) {
    gLastTelMs = nowMs;
    char tel[448];
    int32_t encL = hal::readAtomicInt32(&gTicksL);
    int32_t encR = hal::readAtomicInt32(&gTicksR);
#if HAS_TRIPLE_ULTRASONIC
    snprintf(tel, sizeof(tel),
             "{\\"v\\":\\"%s\\",\\"tMs\\":%lu,\\"mcu\\":\\"%s\\",\\"board\\":\\"%s\\",\\"fwVersion\\":\\"%s\\",\\"xCm\\":%.1f,\\"yCm\\":%.1f,\\"yawDeg\\":%.1f,\\"leftCm\\":%.1f,\\"frontCm\\":%.1f,\\"rightCm\\":%.1f,\\"lPwm\\":%d,\\"rPwm\\":%d,\\"encLeftTicks\\":%ld,\\"encRightTicks\\":%ld,\\"imuOk\\":%s,\\"navState\\":\\"%s\\",\\"armed\\":%s,\\"fault\\":\\"%s\\",\\"missionId\\":\\"%s\\",\\"dataSource\\":\\"mqtt_hardware\\"}",
             MQTT_PROTO_VER, (unsigned long)nowMs, TARGET_MCU, TARGET_BOARD, FW_VERSION,
             gPosX, gPosY, gYawDeg, gLeftCm, gFrontCm, gRightCm, gLastLPwm, gLastRPwm, (long)encL, (long)encR,
             gImuOk ? "true" : "false", navStateName(gState), gArmed ? "true" : "false",
             faultName(gFault), gActiveMissionId);
#else
    snprintf(tel, sizeof(tel),
             "{\\"v\\":\\"%s\\",\\"tMs\\":%lu,\\"mcu\\":\\"%s\\",\\"board\\":\\"%s\\",\\"fwVersion\\":\\"%s\\",\\"xCm\\":%.1f,\\"yCm\\":%.1f,\\"yawDeg\\":%.1f,\\"frontCm\\":%.1f,\\"lPwm\\":%d,\\"rPwm\\":%d,\\"encLeftTicks\\":%ld,\\"encRightTicks\\":%ld,\\"imuOk\\":%s,\\"navState\\":\\"%s\\",\\"armed\\":%s,\\"fault\\":\\"%s\\",\\"missionId\\":\\"%s\\",\\"dataSource\\":\\"mqtt_hardware\\"}",
             MQTT_PROTO_VER, (unsigned long)nowMs, TARGET_MCU, TARGET_BOARD, FW_VERSION,
             gPosX, gPosY, gYawDeg, gFrontCm, gLastLPwm, gLastRPwm, (long)encL, (long)encR,
             gImuOk ? "true" : "false", navStateName(gState), gArmed ? "true" : "false",
             faultName(gFault), gActiveMissionId);
#endif
    gMqtt.publish(gTopicTel, tel, false);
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
