#pragma once
#include <math.h>
#include "robot_types.h"

// Platform-independent Navigation State Machine & Safety Controller.
// Contains ZERO AVR or ESP32 specific APIs.

struct NavConfig {
  float cmPerTick;
  float stopObstacleCm;
  int16_t minPwm;
  int16_t maxPwm;
  int16_t turnPwm;
  float kpHeading;
  float kpTurn;
  float rampCm;
  uint32_t commTimeoutMs;
};

class NavigationCore {
public:
  Pose2D pose;
  NavState state;
  SafetyFault fault;
  bool armed;
  uint8_t currentWp;
  uint8_t totalWp;
  float segDistCm;
  float segTraveledCm;
  float targetYawDeg;
  int32_t segStartTickL;
  int32_t segStartTickR;
  uint32_t lastHostRxMs;

  void init(float startX, float startY, float startYawDeg, uint8_t wpCount) {
    pose.xCm = startX;
    pose.yCm = startY;
    pose.yawDeg = wrapDeg(startYawDeg);
    state = NAV_DISARMED;
    fault = FAULT_NONE;
    armed = false; // Motors disabled by default on boot
    currentWp = 0;
    totalWp = wpCount;
    segDistCm = 0.0f;
    segTraveledCm = 0.0f;
    targetYawDeg = pose.yawDeg;
    segStartTickL = 0;
    segStartTickR = 0;
    lastHostRxMs = 0;
  }

  static float wrapDeg(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a <= -180.0f) a += 360.0f;
    return a;
  }

  void arm(uint32_t nowMs) {
    if (fault != FAULT_NONE) return;
    armed = true;
    lastHostRxMs = nowMs;
    if (state == NAV_DISARMED) state = NAV_ARMED_IDLE;
  }

  void disarm() {
    armed = false;
    state = NAV_DISARMED;
  }

  void triggerFault(SafetyFault f) {
    fault = f;
    armed = false;
    state = NAV_FAULT_STOP;
  }

  void clearFault() {
    fault = FAULT_NONE;
    armed = false;
    state = NAV_DISARMED;
  }

  void notifyHostHeartbeat(uint32_t nowMs) {
    lastHostRxMs = nowMs;
  }

  bool startMission(const Waypoint2D& firstWp, int32_t tickL, int32_t tickR) {
    if (!armed || fault != FAULT_NONE || totalWp == 0) return false;
    currentWp = 0;
    beginSegment(firstWp, tickL, tickR);
    return true;
  }

  void beginSegment(const Waypoint2D& wp, int32_t tickL, int32_t tickR) {
    float dx = wp.xCm - pose.xCm;
    float dy = wp.yCm - pose.yCm;
    segDistCm = hypotf(dx, dy);
    targetYawDeg = wrapDeg(atan2f(dy, dx) * 57.2957795f);
    segStartTickL = tickL;
    segStartTickR = tickR;
    segTraveledCm = 0.0f;
    state = NAV_TURNING;
  }

  MotorCommand update(
    uint32_t nowMs,
    float yawDeg,
    int32_t tickL,
    int32_t tickR,
    float frontDistCm,
    bool imuHealthy,
    const NavConfig& cfg,
    const Waypoint2D& activeWp,
    bool& wpCompleted
  ) {
    wpCompleted = false;
    pose.yawDeg = wrapDeg(yawDeg);

    if (!armed || state == NAV_DISARMED || state == NAV_ARMED_IDLE || state == NAV_GOAL_REACHED || state == NAV_FAULT_STOP) {
      return {0, 0};
    }

    if (!imuHealthy) {
      triggerFault(FAULT_IMU);
      return {0, 0};
    }

    if (cfg.commTimeoutMs > 0 && lastHostRxMs > 0 && (nowMs - lastHostRxMs) > cfg.commTimeoutMs) {
      triggerFault(FAULT_COMM_TIMEOUT);
      return {0, 0};
    }

    if (frontDistCm > 0.0f && frontDistCm < cfg.stopObstacleCm) {
      triggerFault(FAULT_OBSTACLE);
      return {0, 0};
    }

    if (state == NAV_TURNING) {
      float err = wrapDeg(targetYawDeg - pose.yawDeg);
      if (fabsf(err) < 2.0f) {
        segStartTickL = tickL;
        segStartTickR = tickR;
        state = NAV_MOVING;
        return {0, 0};
      }
      int16_t p = (int16_t)(cfg.kpTurn * err);
      if (p > cfg.turnPwm) p = cfg.turnPwm;
      if (p < -cfg.turnPwm) p = -cfg.turnPwm;
      if (p > 0 && p < cfg.minPwm) p = cfg.minPwm;
      if (p < 0 && p > -cfg.minPwm) p = -cfg.minPwm;
      return {(int16_t)(-p), p};
    }

    if (state == NAV_MOVING) {
      int32_t dL = tickL - segStartTickL;
      int32_t dR = tickR - segStartTickR;
      segTraveledCm = 0.5f * (float)(dL + dR) * cfg.cmPerTick;

      if (segTraveledCm >= segDistCm) {
        pose.xCm = activeWp.xCm;
        pose.yCm = activeWp.yCm;
        wpCompleted = true;
        return {0, 0};
      }

      float rem = segDistCm - segTraveledCm;
      float pf = 1.0f;
      float rampIn = 0.25f + segTraveledCm / cfg.rampCm;
      float rampOut = 0.25f + rem / cfg.rampCm;
      if (rampIn < pf) pf = rampIn;
      if (rampOut < pf) pf = rampOut;

      int16_t base = cfg.minPwm + (int16_t)((cfg.maxPwm - cfg.minPwm) * pf);
      int16_t corr = (int16_t)(cfg.kpHeading * wrapDeg(targetYawDeg - pose.yawDeg));
      int16_t lCmd = base - corr;
      int16_t rCmd = base + corr;
      if (lCmd > cfg.maxPwm) lCmd = cfg.maxPwm;
      if (lCmd < -cfg.maxPwm) lCmd = -cfg.maxPwm;
      if (rCmd > cfg.maxPwm) rCmd = cfg.maxPwm;
      if (rCmd < -cfg.maxPwm) rCmd = -cfg.maxPwm;
      return {lCmd, rCmd};
    }

    return {0, 0};
  }
};
