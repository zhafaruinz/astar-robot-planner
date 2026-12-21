#pragma once
#include <stdint.h>

// Platform-independent Robotics Core data structures (zero AVR/ESP32 APIs).

enum NavState : uint8_t {
  NAV_DISARMED = 0,
  NAV_ARMED_IDLE = 1,
  NAV_TURNING = 2,
  NAV_MOVING = 3,
  NAV_GOAL_REACHED = 4,
  NAV_FAULT_STOP = 5
};

enum SafetyFault : uint8_t {
  FAULT_NONE = 0,
  FAULT_ESTOP = 1,
  FAULT_COMM_TIMEOUT = 2,
  FAULT_OBSTACLE = 3,
  FAULT_IMU = 4
};

struct Pose2D {
  float xCm;
  float yCm;
  float yawDeg;
};

struct Waypoint2D {
  float xCm;
  float yCm;
};

struct MotorCommand {
  int16_t leftPwm;
  int16_t rightPwm;
};
