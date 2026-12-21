import { ARENA_CM } from '../core/constants.js';
import { castUltrasonicRay } from './simulationEngine.js';
import { checkRobotCollision } from './collisionDetection.js';

const DEG_TO_RAD = Math.PI / 180;

function rayHitsMappedWall(hit, wall, N, cell) {
  if (!hit?.hit || hit.hitX < 0 || hit.hitY < 0 || hit.hitX >= ARENA_CM || hit.hitY >= ARENA_CM) return false;
  const i = Math.floor(hit.hitX / cell);
  const j = Math.floor(hit.hitY / cell);
  return i >= 0 && j >= 0 && i < N && j < N && Boolean(wall[j * N + i]);
}

/**
 * Constrain encoder pose only along the robot's forward axis using one front
 * ultrasonic return against an occupied cell in the active map. Yaw and the
 * lateral coordinate are deliberately left unchanged.
 */
export function estimateFrontWallCorrection({
  pose,
  wall,
  N,
  cell,
  params,
  windowCm = 8,
  stepCm = 0.25,
  maxMeasuredCm = 60,
  maxRangeCm = 200,
  maxCorrectionCm = 8,
  maxResidualCm = 2
}) {
  if (!pose || !wall || !N || !cell || !params ||
      !Number.isFinite(pose.xCm) || !Number.isFinite(pose.yCm) || !Number.isFinite(pose.yawDeg)) {
    return { ok: false, reason: 'missing_context' };
  }

  const measuredCm = Number(pose.frontCm);
  if (!Number.isFinite(measuredCm) || measuredCm <= 0 || measuredCm > maxMeasuredCm) {
    return { ok: false, reason: 'front_range_invalid' };
  }

  const yawRad = pose.yawDeg * DEG_TO_RAD;
  const fx = Math.cos(yawRad);
  const fy = Math.sin(yawRad);
  const halfLength = Math.max(0, Number(params.rl) || 14) / 2;
  const castAt = (xCm, yCm) => castUltrasonicRay({
    originX: xCm + fx * halfLength,
    originY: yCm + fy * halfLength,
    angleRad: yawRad,
    wall,
    N,
    cell,
    maxRangeCm
  });

  const rawHit = castAt(pose.xCm, pose.yCm);
  let best = null;
  const steps = Math.ceil(windowCm / stepCm);
  for (let k = -steps; k <= steps; k++) {
    const offsetCm = k * stepCm;
    if (Math.abs(offsetCm) > maxCorrectionCm) continue;
    const xCm = pose.xCm + fx * offsetCm;
    const yCm = pose.yCm + fy * offsetCm;
    if (xCm < 0 || yCm < 0 || xCm > ARENA_CM || yCm > ARENA_CM) continue;

    const collision = checkRobotCollision({
      x: xCm,
      y: yCm,
      thetaRad: yawRad,
      rw: Number(params.rw) || 12,
      rl: Number(params.rl) || 14,
      wall,
      N,
      cell
    });
    if (collision.collided) continue;

    const hit = castAt(xCm, yCm);
    if (!rayHitsMappedWall(hit, wall, N, cell)) continue;
    const residualCm = Math.abs(hit.distCm - measuredCm);
    const score = residualCm + Math.abs(offsetCm) * 0.08;
    if (!best || score < best.score) {
      best = { xCm, yCm, offsetCm, residualCm, predictedCm: hit.distCm, score };
    }
  }

  if (!best) return { ok: false, reason: 'no_safe_mapped_wall_candidate' };
  if (best.residualCm > maxResidualCm) return { ok: false, reason: 'range_map_mismatch', residualCm: best.residualCm };
  if (Math.abs(best.offsetCm) < 0.75) return { ok: false, reason: 'correction_too_small', residualCm: best.residualCm };

  const rawResidualCm = rawHit.hit && rayHitsMappedWall(rawHit, wall, N, cell)
    ? Math.abs(rawHit.distCm - measuredCm)
    : Infinity;
  if (rawResidualCm <= best.residualCm + 0.75) {
    return { ok: false, reason: 'insufficient_improvement', residualCm: best.residualCm, rawResidualCm };
  }

  return {
    ok: true,
    xCm: Number(best.xCm.toFixed(2)),
    yCm: Number(best.yCm.toFixed(2)),
    dxCm: Number((best.xCm - pose.xCm).toFixed(2)),
    dyCm: Number((best.yCm - pose.yCm).toFixed(2)),
    shiftCm: Number(Math.abs(best.offsetCm).toFixed(2)),
    predictedCm: Number(best.predictedCm.toFixed(2)),
    measuredCm: Number(measuredCm.toFixed(2)),
    residualCm: Number(best.residualCm.toFixed(2)),
    rawResidualCm: Number.isFinite(rawResidualCm) ? Number(rawResidualCm.toFixed(2)) : null,
    confidence: best.residualCm <= 1 ? 'high' : 'medium'
  };
}
