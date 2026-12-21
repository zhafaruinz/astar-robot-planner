#pragma once
#include <stdint.h>
#include "../../core/robot_types.h"

// Pure Hardware Abstraction Layer (HAL) Contract.
// Concrete implementations live in firmware/platforms/avr/ and firmware/platforms/espressif/.

namespace hal {
  void initPlatform();
  void initPwmPin(uint8_t pin, uint32_t freqHz);
  void writePwm(uint8_t pin, uint8_t duty8Bit);
  void initDigitalOut(uint8_t pin);
  void initDigitalIn(uint8_t pin);
  void writeDigital(uint8_t pin, bool high);
  void initI2C(int8_t sdaPin, int8_t sclPin);
  void attachEncoderIsr(uint8_t pin, void (*isr)());
  int32_t readAtomicInt32(volatile int32_t* ptr);
  uint32_t nowMs();
  uint32_t nowUs();
  float measureUltrasonicCm(uint8_t trigPin, uint8_t echoPin, uint32_t timeoutUs);
}
