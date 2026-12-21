#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "../../hal/interfaces/hal_interface.h"

#define HAL_ISR_ATTR IRAM_ATTR
#define HAL_PROGMEM

namespace hal {
  inline portMUX_TYPE gEncoderMux = portMUX_INITIALIZER_UNLOCKED;

  inline void initPlatform() {}

  inline void initPwmPin(uint8_t pin, uint32_t freqHz) {
    ledcAttach(pin, freqHz, 8);
    ledcWrite(pin, 0);
  }

  inline void writePwm(uint8_t pin, uint8_t duty8Bit) {
    ledcWrite(pin, duty8Bit);
  }

  inline void initDigitalOut(uint8_t pin) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }

  inline void initDigitalIn(uint8_t pin) {
    pinMode(pin, INPUT);
  }

  inline void writeDigital(uint8_t pin, bool high) {
    digitalWrite(pin, high ? HIGH : LOW);
  }

  inline void initI2C(int8_t sdaPin, int8_t sclPin) {
    if (sdaPin >= 0 && sclPin >= 0) {
      Wire.begin(sdaPin, sclPin);
    } else {
      Wire.begin();
    }
  }

  inline void attachEncoderIsr(uint8_t pin, void (*isr)()) {
    pinMode(pin, INPUT);
    attachInterrupt(digitalPinToInterrupt(pin), isr, RISING);
  }

  inline int32_t readAtomicInt32(volatile int32_t* ptr) {
    portENTER_CRITICAL(&gEncoderMux);
    int32_t val = *ptr;
    portEXIT_CRITICAL(&gEncoderMux);
    return val;
  }

  inline uint32_t nowMs() { return millis(); }
  inline uint32_t nowUs() { return micros(); }

  inline float measureUltrasonicCm(uint8_t trigPin, uint8_t echoPin, uint32_t timeoutUs) {
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);
    unsigned long dur = pulseIn(echoPin, HIGH, timeoutUs);
    return dur ? (dur * 0.0343f * 0.5f) : 999.0f;
  }

  inline Waypoint2D readWaypointFlash(const Waypoint2D* table, uint8_t idx) {
    return table[idx];
  }
}
