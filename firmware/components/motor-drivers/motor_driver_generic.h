#pragma once
#include <stdint.h>
#include <stdlib.h>

// Generic Configurable H-Bridge Driver (uses HAL only — zero MCU-specific APIs).
// Supports:
//   DRIVER_MODE_PWM_DIR (3 pins/motor: PWM + IN1 + IN2)
//   DRIVER_MODE_DUAL_PWM (2 pins/motor: IN1 PWM + IN2 PWM)

#define DRIVER_MODE_PWM_DIR 1
#define DRIVER_MODE_DUAL_PWM 2

struct MotorPins {
  uint8_t leftPwm;
  uint8_t leftIn1;
  uint8_t leftIn2;
  uint8_t rightPwm;
  uint8_t rightIn1;
  uint8_t rightIn2;
};

class GenericMotorDriver {
public:
  MotorPins pins;
  uint8_t mode;

  void init(const MotorPins& p, uint8_t driverMode, uint32_t pwmFreqHz) {
    pins = p;
    mode = driverMode;
    if (mode == DRIVER_MODE_PWM_DIR) {
      hal::initPwmPin(pins.leftPwm, pwmFreqHz);
      hal::initDigitalOut(pins.leftIn1);
      hal::initDigitalOut(pins.leftIn2);
      hal::initPwmPin(pins.rightPwm, pwmFreqHz);
      hal::initDigitalOut(pins.rightIn1);
      hal::initDigitalOut(pins.rightIn2);
    } else {
      hal::initPwmPin(pins.leftIn1, pwmFreqHz);
      hal::initPwmPin(pins.leftIn2, pwmFreqHz);
      hal::initPwmPin(pins.rightIn1, pwmFreqHz);
      hal::initPwmPin(pins.rightIn2, pwmFreqHz);
    }
    stop();
  }

  void drive(int16_t leftCmd, int16_t rightCmd) {
    applyChannel(pins.leftPwm, pins.leftIn1, pins.leftIn2, leftCmd);
    applyChannel(pins.rightPwm, pins.rightIn1, pins.rightIn2, rightCmd);
  }

  void stop() {
    drive(0, 0);
  }

private:
  void applyChannel(uint8_t pwmPin, uint8_t in1, uint8_t in2, int16_t cmd) {
    if (cmd > 255) cmd = 255;
    if (cmd < -255) cmd = -255;
    uint8_t mag = (uint8_t)abs(cmd);

    if (mode == DRIVER_MODE_PWM_DIR) {
      hal::writeDigital(in1, cmd > 0);
      hal::writeDigital(in2, cmd < 0);
      hal::writePwm(pwmPin, mag);
    } else {
      hal::writePwm(in1, cmd > 0 ? mag : 0);
      hal::writePwm(in2, cmd < 0 ? mag : 0);
    }
  }
};
