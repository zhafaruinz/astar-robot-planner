/**
 * Pure Differential Drive Kinematics Model (Phase 3).
 * Uses kinematic equations only (no fabricated motor torque, slip, or friction).
 * Provides optional extension hooks for future dynamics/sensor models.
 */

export function wrapAngleRad(rad) {
  let a = rad;
  while (a > Math.PI) a -= 2 * Math.PI;
  while (a <= -Math.PI) a += 2 * Math.PI;
  return a;
}

export function wrapAngleDeg(deg) {
  let a = deg;
  while (a > 180) a -= 360;
  while (a <= -180) a += 360;
  return a;
}

export function radToDeg(rad) {
  return (rad * 180) / Math.PI;
}

export function degToRad(deg) {
  return (deg * Math.PI) / 180;
}

/**
 * Forward differential drive kinematics:
 *   v     = (r / 2) * (wR + wL)
 *   omega = (r / L) * (wR - wL)
 */
export function forwardKinematics(wL, wR, wheelRadiusCm, wheelSeparationCm) {
  const v = (wheelRadiusCm / 2) * (wR + wL);
  const omegaRad = (wheelRadiusCm / wheelSeparationCm) * (wR - wL);
  return { v, omegaRad };
}

/**
 * Inverse differential drive kinematics:
 *   wR = (v + (L / 2) * omega) / r
 *   wL = (v - (L / 2) * omega) / r
 */
export function inverseKinematics(vCmPerSec, omegaRadPerSec, wheelRadiusCm, wheelSeparationCm) {
  const halfL = wheelSeparationCm / 2;
  const wR = (vCmPerSec + halfL * omegaRadPerSec) / wheelRadiusCm;
  const wL = (vCmPerSec - halfL * omegaRadPerSec) / wheelRadiusCm;
  return { wL, wR };
}

/**
 * Fixed-timestep numerical integration (2nd-order midpoint RK2) for:
 *   dx/dt     = v * cos(theta)
 *   dy/dt     = v * sin(theta)
 *   dtheta/dt = omega
 */
export function integrateDifferentialDrive(pose, wL, wR, params, dt, dynamicsHook = null) {
  let effWL = wL;
  let effWR = wR;

  // Extension point for future motor dynamics model (no-op by default)
  if (typeof dynamicsHook === 'function') {
    const adjusted = dynamicsHook({ pose, wL, wR, params, dt });
    if (adjusted && Number.isFinite(adjusted.wL) && Number.isFinite(adjusted.wR)) {
      effWL = adjusted.wL;
      effWR = adjusted.wR;
    }
  }

  const { v, omegaRad } = forwardKinematics(effWL, effWR, params.rr, params.LL);
  const thetaMid = pose.thetaRad + 0.5 * omegaRad * dt;
  const dx = v * Math.cos(thetaMid) * dt;
  const dy = v * Math.sin(thetaMid) * dt;
  const dTheta = omegaRad * dt;

  const nextX = pose.x + dx;
  const nextY = pose.y + dy;
  const nextThetaRad = wrapAngleRad(pose.thetaRad + dTheta);

  return {
    x: nextX,
    y: nextY,
    thetaRad: nextThetaRad,
    thetaDeg: wrapAngleDeg(radToDeg(nextThetaRad)),
    v,
    omegaRad,
    omegaDeg: radToDeg(omegaRad),
    wL: effWL,
    wR: effWR,
    stepDistance: Math.hypot(dx, dy)
  };
}
