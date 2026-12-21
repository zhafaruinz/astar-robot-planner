#pragma once
#include <Wire.h>
#include <stdint.h>

// MPU6050 I2C Gyro Z Driver with explicit I2C health verification.

class Mpu6050Driver {
public:
  uint8_t addr;
  float gyroBiasDps;
  float yawDeg;
  uint32_t lastUs;
  bool healthy;

  bool init(int8_t sdaPin, int8_t sclPin, uint8_t i2cAddr, float startYawDeg) {
    addr = i2cAddr;
    gyroBiasDps = 0.0f;
    yawDeg = startYawDeg;
    healthy = false;

    hal::initI2C(sdaPin, sclPin);
    Wire.beginTransmission(addr);
    Wire.write(0x6B);
    Wire.write(0x00);
    if (Wire.endTransmission() != 0) {
      return false;
    }

    // Calibrate gyro Z bias while stationary
    float sum = 0.0f;
    uint16_t valid = 0;
    for (uint16_t i = 0; i < 200; i++) {
      float dps = 0.0f;
      if (readGyroZ(dps)) {
        sum += dps;
        valid++;
      }
      delay(2);
    }

    if (valid < 100) {
      return false;
    }

    gyroBiasDps = sum / (float)valid;
    lastUs = hal::nowUs();
    healthy = true;
    return true;
  }

  bool updateYaw() {
    float dps = 0.0f;
    if (!readGyroZ(dps)) {
      healthy = false;
      return false;
    }
    uint32_t now = hal::nowUs();
    float dt = (float)(now - lastUs) * 1e-6f;
    lastUs = now;
    yawDeg += (dps - gyroBiasDps) * dt;
    while (yawDeg > 180.0f) yawDeg -= 360.0f;
    while (yawDeg <= -180.0f) yawDeg += 360.0f;
    healthy = true;
    return true;
  }

private:
  bool readGyroZ(float& outDps) {
    Wire.beginTransmission(addr);
    Wire.write(0x47);
    if (Wire.endTransmission(false) != 0) return false;
    uint8_t n = Wire.requestFrom(addr, (uint8_t)2);
    if (n < 2 || Wire.available() < 2) return false;
    int16_t raw = (int16_t)((Wire.read() << 8) | Wire.read());
    outDps = (float)raw / 131.0f;
    return true;
  }
};
