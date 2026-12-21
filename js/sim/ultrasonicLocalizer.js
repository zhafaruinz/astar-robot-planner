import { ARENA_CM } from '../core/constants.js';
import { castUltrasonicRay } from './simulationEngine.js';

const DEG_TO_RAD = Math.PI / 180;

export function isValidUltrasonicCm(val) {
  const n = Number(val);
  return Number.isFinite(n) && n > 0 && n < 400;
}

/**
 * Estimates a local (x, y) pose correction by matching valid real-time
 * Left / Front / Right ultrasonic readings against the virtual maze walls.
 * Does NOT alter yaw (trusted from IMU) and ignores timeout readings (>= 400 cm).
 */
export function estimatePoseFromUltrasonic({
  pose,
  wall,
  N,
  cell,
  params = null,
  sensorAngles = null,
  windowCm = 12,
  stepCm = 2,
  priorWeight = 0.15
}) {
  if (!pose || !Number.isFinite(pose.xCm) || !Number.isFinite(pose.yCm) || !wall || !N || !cell) {
    return { ok: false, reason: 'missing_context' };
  }

  const leftDeg = Number.isFinite(Number(sensorAngles?.leftDeg)) ? Number(sensorAngles.leftDeg) : 40;
  const rightDeg = Number.isFinite(Number(sensorAngles?.rightDeg)) ? Number(sensorAngles.rightDeg) : -40;
  const yawRad = (Number(pose.yawDeg) || 0) * DEG_TO_RAD;
  const cosY = Math.cos(yawRad);
  const sinY = Math.sin(yawRad);
  const halfLen = (params?.rl || 14) * 0.5;

  const activeRays = [
    { key: 'left', measuredCm: Number(pose.leftCm), angleRad: yawRad + leftDeg * DEG_TO_RAD },
    { key: 'front', measuredCm: Number(pose.frontCm), angleRad: yawRad },
    { key: 'right', measuredCm: Number(pose.rightCm), angleRad: yawRad + rightDeg * DEG_TO_RAD }
  ].filter((r) => isValidUltrasonicCm(r.measuredCm));

  if (activeRays.length === 0) {
    return { ok: false, reason: 'no_valid_rays', validRays: 0 };
  }

  const margin = Math.max(2, (params?.rw || 14) * 0.25);
  const minX = Math.max(margin, pose.xCm - windowCm);
  const maxX = Math.min(ARENA_CM - margin, pose.xCm + windowCm);
  const minY = Math.max(margin, pose.yCm - windowCm);
  const maxY = Math.min(ARENA_CM - margin, pose.yCm + windowCm);

  let best = null;

  for (let cy = minY; cy <= maxY + 1e-6; cy += stepCm) {
    for (let cx = minX; cx <= maxX + 1e-6; cx += stepCm) {
      const ci = Math.floor(cx / cell);
      const cj = Math.floor(cy / cell);
      if (ci < 0 || cj < 0 || ci >= N || cj >= N) continue;
      if (wall[cj * N + ci]) continue;

      const ox = cx + cosY * halfLen;
      const oy = cy + sinY * halfLen;

      let absErrSum = 0;
      const predicted = {};
      for (const ray of activeRays) {
        const hit = castUltrasonicRay({
          originX: ox,
          originY: oy,
          angleRad: ray.angleRad,
          wall,
          N,
          cell
        });
        predicted[ray.key] = hit.distCm;
        absErrSum += Math.abs(hit.distCm - ray.measuredCm);
      }

      const meanErr = absErrSum / activeRays.length;
      const shift = Math.hypot(cx - pose.xCm, cy - pose.yCm);
      const score = meanErr + priorWeight * shift;

      if (!best || score < best.score) {
        best = {
          xCm: Number(cx.toFixed(1)),
          yCm: Number(cy.toFixed(1)),
          dxCm: Number((cx - pose.xCm).toFixed(1)),
          dyCm: Number((cy - pose.yCm).toFixed(1)),
          shiftCm: Number(shift.toFixed(1)),
          meanErrorCm: Number(meanErr.toFixed(1)),
          score,
          predicted
        };
      }
    }
  }

  if (!best) {
    return { ok: false, reason: 'no_free_candidate', validRays: activeRays.length };
  }

  let confidence = 'low';
  if (activeRays.length === 3 && best.meanErrorCm <= 4.0) confidence = 'high';
  else if (activeRays.length >= 2 && best.meanErrorCm <= 6.0) confidence = 'medium';

  return {
    ok: true,
    xCm: best.xCm,
    yCm: best.yCm,
    dxCm: best.dxCm,
    dyCm: best.dyCm,
    shiftCm: best.shiftCm,
    meanErrorCm: best.meanErrorCm,
    validRays: activeRays.length,
    confidence,
    predicted: best.predicted
  };
}
