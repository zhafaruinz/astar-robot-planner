// ============================================================================
// SKETCH UJI MOTOR L293D SEKUENSIAL OTOMATIS + FEEDBACK SERIAL — ESP32
// ============================================================================
// Tanpa perlu mengetik input di Serial Monitor (115200 baud).
// Menampilkan status detail tiap roda (KIRI & KANAN):
//   - Arah: MAJU / MUNDUR / MATI (STOP)
//   - Nilai PWM (0..255) & logika pin IN1/IN2 (Kiri) dan IN3/IN4 (Kanan)
//   - Countdown detik berjalan selama setiap langkah aktif
// ============================================================================
#include <Arduino.h>

// --- PIN MOTOR (Sesuai sketch utama ESP32 Anda) ---
const uint8_t PIN_ML_PWM = 25; // ENA (Motor Kiri)
const uint8_t PIN_ML_IN1 = 26; // IN1
const uint8_t PIN_ML_IN2 = 27; // IN2

const uint8_t PIN_MR_PWM = 14; // ENB (Motor Kanan)
const uint8_t PIN_MR_IN1 = 32; // IN3
const uint8_t PIN_MR_IN2 = 33; // IN4

const uint32_t PWM_FREQ_HZ = 1000; // 1 kHz (aman untuk L293D bipolar)
const int16_t  DRIVE_PWM   = 180;  // 0..255 (~70% duty cycle)
const int16_t  TURN_PWM    = 160;

struct MotionStep {
  const char* label;
  int16_t lPwm;
  int16_t rPwm;
  uint32_t durationMs;
};

const MotionStep SEQUENCE[] = {
  // Uji per roda dulu agar mudah cek kabel/arah kiri vs kanan
  { "KIRI SAJA MAJU",    DRIVE_PWM,   0,          2500 },
  { "STOP JEDA",         0,           0,          1000 },
  { "KIRI SAJA MUNDUR", -DRIVE_PWM,   0,          2500 },
  { "STOP JEDA",         0,           0,          1000 },
  { "KANAN SAJA MAJU",   0,           DRIVE_PWM,  2500 },
  { "STOP JEDA",         0,           0,          1000 },
  { "KANAN SAJA MUNDUR", 0,          -DRIVE_PWM,  2500 },
  { "STOP JEDA",         0,           0,          1000 },
  // Uji kedua roda bersamaan
  { "MAJU BERSAMA",      DRIVE_PWM,   DRIVE_PWM,  3000 },
  { "STOP JEDA",         0,           0,          1000 },
  { "MUNDUR BERSAMA",   -DRIVE_PWM,  -DRIVE_PWM,  3000 },
  { "STOP JEDA",         0,           0,          1000 },
  { "PUTAR KIRI",       -TURN_PWM,    TURN_PWM,   3000 },
  { "STOP JEDA",         0,           0,          1000 },
  { "PUTAR KANAN",       TURN_PWM,   -TURN_PWM,   3000 },
  { "STOP JEDA",         0,           0,          1000 }
};

const uint8_t NUM_STEPS = sizeof(SEQUENCE) / sizeof(SEQUENCE[0]);
uint8_t gStepIdx = 0;
uint32_t gStepStartedMs = 0;
uint32_t gLastStatusPrintMs = 0;

const char* wheelStateText(int16_t cmd) {
  if (cmd > 0) return "NYALA - MAJU  ";
  if (cmd < 0) return "NYALA - MUNDUR";
  return "MATI  - STOP  ";
}

void printWheelFeedback(const char* name, int16_t cmd, const char* inA, const char* inB) {
  uint8_t mag = (uint8_t)abs(constrain(cmd, -255, 255));
  Serial.print(F("  "));
  Serial.print(name);
  Serial.print(F(" : "));
  Serial.print(wheelStateText(cmd));
  Serial.print(F(" | PWM="));
  Serial.print(mag);
  Serial.print(F(" | "));
  Serial.print(inA); Serial.print('='); Serial.print(cmd > 0 ? F("HIGH") : F("LOW "));
  Serial.print(F(" "));
  Serial.print(inB); Serial.print('='); Serial.println(cmd < 0 ? F("HIGH") : F("LOW "));
}

void driveChannel(uint8_t pwmPin, uint8_t in1Pin, uint8_t in2Pin, int16_t cmd) {
  if (cmd > 255) cmd = 255;
  if (cmd < -255) cmd = -255;
  uint8_t mag = (uint8_t)abs(cmd);
  digitalWrite(in1Pin, cmd > 0 ? HIGH : LOW);
  digitalWrite(in2Pin, cmd < 0 ? HIGH : LOW);
  ledcWrite(pwmPin, mag);
}

void applyStep(uint8_t idx) {
  const MotionStep& st = SEQUENCE[idx];
  driveChannel(PIN_ML_PWM, PIN_ML_IN1, PIN_ML_IN2, st.lPwm);
  driveChannel(PIN_MR_PWM, PIN_MR_IN1, PIN_MR_IN2, st.rPwm);
  gStepStartedMs = millis();
  gLastStatusPrintMs = gStepStartedMs;

  Serial.println(F("------------------------------------------------------------"));
  Serial.print(F("[STEP "));
  Serial.print(idx + 1); Serial.print('/'); Serial.print(NUM_STEPS);
  Serial.print(F("] ")); Serial.print(st.label);
  Serial.print(F(" (durasi ")); Serial.print(st.durationMs / 1000.0f, 1); Serial.println(F("s)"));
  printWheelFeedback("RODA KIRI ", st.lPwm, "IN1", "IN2");
  printWheelFeedback("RODA KANAN", st.rPwm, "IN3", "IN4");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(PIN_ML_IN1, OUTPUT);
  pinMode(PIN_ML_IN2, OUTPUT);
  pinMode(PIN_MR_IN1, OUTPUT);
  pinMode(PIN_MR_IN2, OUTPUT);
  digitalWrite(PIN_ML_IN1, LOW);
  digitalWrite(PIN_ML_IN2, LOW);
  digitalWrite(PIN_MR_IN1, LOW);
  digitalWrite(PIN_MR_IN2, LOW);

  ledcAttach(PIN_ML_PWM, PWM_FREQ_HZ, 8);
  ledcAttach(PIN_MR_PWM, PWM_FREQ_HZ, 8);
  ledcWrite(PIN_ML_PWM, 0);
  ledcWrite(PIN_MR_PWM, 0);

  Serial.println();
  Serial.println(F("============================================================"));
  Serial.println(F("=== UJI MOTOR SEKUENSIAL + FEEDBACK RODA (ESP32 + L293D) ==="));
  Serial.println(F("============================================================"));
  Serial.println(F("Pin Kiri  : ENA=25, IN1=26, IN2=27"));
  Serial.println(F("Pin Kanan : ENB=14, IN3=32, IN4=33"));
  Serial.println(F("Jeda aman 2 detik sebelum urutan dimulai..."));
  delay(2000);

  gStepIdx = 0;
  applyStep(gStepIdx);
}

void loop() {
  uint32_t now = millis();
  const MotionStep& st = SEQUENCE[gStepIdx];

  if (now - gStepStartedMs >= st.durationMs) {
    gStepIdx = (gStepIdx + 1) % NUM_STEPS;
    applyStep(gStepIdx);
    return;
  }

  // Cetak status ringkas setiap 1 detik selama step berlangsung
  if (now - gLastStatusPrintMs >= 1000UL) {
    gLastStatusPrintMs = now;
    float elapsed = (now - gStepStartedMs) / 1000.0f;
    Serial.print(F("  ... aktif "));
    Serial.print(elapsed, 1);
    Serial.print(F("s | KIRI: "));
    Serial.print(st.lPwm > 0 ? F("MAJU") : (st.lPwm < 0 ? F("MUNDUR") : F("MATI")));
    Serial.print(F(" | KANAN: "));
    Serial.println(st.rPwm > 0 ? F("MAJU") : (st.rPwm < 0 ? F("MUNDUR") : F("MATI")));
  }
}
