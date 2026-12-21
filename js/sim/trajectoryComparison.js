/**
 * Pure Trajectory Comparison between Planned Trajectory (Phase 2)
 * and Simulated Trajectory (Phase 3).
 * Uses the term "Simulated Trajectory" (never hardware actual trajectory).
 */

function pointToSegmentDist(px, py, ax, ay, bx, by) {
  const vx = bx - ax;
  const vy = by - ay;
  const lenSq = vx * vx + vy * vy;
  if (lenSq <= 1e-12) return Math.hypot(px - ax, py - ay);
  const t = Math.max(0, Math.min(1, ((px - ax) * vx + (py - ay) * vy) / lenSq));
  return Math.hypot(px - (ax + t * vx), py - (ay + t * vy));
}

export function evaluatePlannedPoseAtTime(trajectory, t) {
  if (!trajectory || !trajectory.segments || trajectory.segments.length === 0) {
    const s0 = trajectory?.samples?.[0];
    return s0 ? { x: s0.x, y: s0.y, headingDeg: s0.headingDeg } : null;
  }

  const clampedT = Math.max(0, Math.min(trajectory.summary.totalTimeSec, t));
  for (let i = 0; i < trajectory.segments.length; i++) {
    const seg = trajectory.segments[i];
    if (clampedT <= seg.tEnd + 1e-9 || i === trajectory.segments.length - 1) {
      const localT = Math.max(0, Math.min(seg.duration, clampedT - seg.tStart));
      if (seg.mode === 'straight') {
        const { s } = seg.profile.evalAt(localT);
        return {
          x: seg.startPt[0] + seg.ux * s,
          y: seg.startPt[1] + seg.uy * s,
          headingDeg: seg.startHeadingDeg
        };
      }
      const { thetaDeg } = seg.profile.evalAt(localT);
      return {
        x: seg.startPt[0],
        y: seg.startPt[1],
        headingDeg: seg.startHeadingDeg + thetaDeg
      };
    }
  }
  return null;
}

export function comparePlannedAndSimulated({ planResult, trajectory, simState }) {
  if (!planResult || !trajectory || !simState) {
    return null;
  }

  const trail = simState.trail || [];
  const plannedWp = planResult.wp || [];

  // Instantaneous position deviation at current simulation time t
  const plannedNow = evaluatePlannedPoseAtTime(trajectory, simState.t);
  const currentPositionDeviationCm = plannedNow
    ? Math.hypot(simState.x - plannedNow.x, simState.y - plannedNow.y)
    : 0;

  let maxPositionDeviationCm = currentPositionDeviationCm;
  let sumCte = 0;
  let sumCteSq = 0;
  let maxCteCm = 0;

  for (let k = 0; k < trail.length; k++) {
    const pt = trail[k];
    const pAtT = evaluatePlannedPoseAtTime(trajectory, pt.t);
    if (pAtT) {
      const dev = Math.hypot(pt.x - pAtT.x, pt.y - pAtT.y);
      if (dev > maxPositionDeviationCm) maxPositionDeviationCm = dev;
    }

    if (plannedWp.length >= 2) {
      let best = Infinity;
      for (let s = 0; s < plannedWp.length - 1; s++) {
        const d = pointToSegmentDist(
          pt.x,
          pt.y,
          plannedWp[s][0],
          plannedWp[s][1],
          plannedWp[s + 1][0],
          plannedWp[s + 1][1]
        );
        if (d < best) best = d;
      }
      sumCte += best;
      sumCteSq += best * best;
      if (best > maxCteCm) maxCteCm = best;
    }
  }

  const count = Math.max(1, trail.length);
  const goalPt = plannedWp.length > 0 ? plannedWp[plannedWp.length - 1] : null;
  const finalPositionErrorCm = goalPt
    ? Math.hypot(simState.x - goalPt[0], simState.y - goalPt[1])
    : 0;

  return {
    plannedDistanceCm: trajectory.summary.totalDistanceCm,
    simulatedDistanceCm: simState.distanceTraveled,
    plannedDurationSec: trajectory.summary.totalTimeSec,
    simulationDurationSec: simState.t,
    currentPositionDeviationCm,
    maxPositionDeviationCm,
    meanCrossTrackErrorCm: plannedWp.length >= 2 ? sumCte / count : 0,
    maxCrossTrackErrorCm: plannedWp.length >= 2 ? maxCteCm : 0,
    rmseCrossTrackErrorCm: plannedWp.length >= 2 ? Math.sqrt(sumCteSq / count) : 0,
    finalPositionErrorCm,
    sampleCount: trail.length
  };
}
