#pragma once
#include <stdint.h>

// Generic TRIG/ECHO Ultrasonic Driver with non-blocking sample cadence.

class GenericUltrasonic {
public:
  uint8_t trigPin;
  uint8_t echoPin;
  uint32_t samplePeriodMs;
  uint32_t timeoutUs;
  uint32_t lastSampleMs;
  float lastDistanceCm;

  void init(uint8_t trig, uint8_t echo, uint32_t periodMs = 60, uint32_t timeout = 12000) {
    trigPin = trig;
    echoPin = echo;
    samplePeriodMs = periodMs;
    timeoutUs = timeout;
    lastSampleMs = 0;
    lastDistanceCm = 999.0f;
    hal::initDigitalOut(trigPin);
    hal::initDigitalIn(echoPin);
  }

  float update(uint32_t nowMs) {
    if (nowMs - lastSampleMs >= samplePeriodMs) {
      lastSampleMs = nowMs;
      lastDistanceCm = hal::measureUltrasonicCm(trigPin, echoPin, timeoutUs);
    }
    return lastDistanceCm;
  }
};
