#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <avr/pgmspace.h>
#include "../../hal/interfaces/hal_interface.h"

#define HAL_ISR_ATTR
#define HAL_PROGMEM PROGMEM

namespace hal {
  inline void initPlatform() {}

  inline void initPwmPin(uint8_t pin, uint32_t /*freqHz*/) {
    pinMode(pin, OUTPUT);
    analogWrite(pin, 0);
  }

  inline void writePwm(uint8_t pin, uint8_t duty8Bit) {
    analogWrite(pin, duty8Bit);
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

  inline void initI2C(int8_t /*sdaPin*/, int8_t /*sclPin*/) {
    Wire.begin();
  }

  inline void attachEncoderIsr(uint8_t pin, void (*isr)()) {
    pinMode(pin, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(pin), isr, RISING);
  }

  inline int32_t readAtomicInt32(volatile int32_t* ptr) {
    uint8_t sreg = SREG;
    cli();
    int32_t val = *ptr;
    SREG = sreg;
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
    Waypoint2D wp;
    wp.xCm = pgm_read_float(&table[idx].xCm);
    wp.yCm = pgm_read_float(&table[idx].yCm);
    return wp;
  }
}
