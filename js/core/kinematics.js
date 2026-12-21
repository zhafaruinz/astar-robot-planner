import { DIRECTION_DEGREES, DIRECTIONS, TURN_LABELS } from './constants.js';
import { computeSafetyRadius } from './grid.js';

const TURN_ANGLE_MAP = [0, 90, 180, -90];

function segmentTravelTime(distance, vMax, accel) {
  if (distance <= 0) return 0;
  return distance >= (vMax * vMax) / accel
    ? distance / vMax + vMax / accel
    : 2 * Math.sqrt(distance / accel);
}

/**
 * Extract orthogonal waypoints, heading & turn direction analysis,
 * baseline time estimate, and separated differential-drive kinematics.
 */
export function analyzeTrajectory(cells, cell, startHeading, params) {
  const { rw, rl, mg, rr, LL, ppr, vm, ac, wm } = params;
  const safetyRadius = computeSafetyRadius(rw, rl, mg);

  const cellToCm = (c) => [(c[0] + 0.5) * cell, (c[1] + 0.5) * cell];
  const wp = [cellToCm(cells[0])];
  const hd = [startHeading];

  for (let i = 1; i < cells.length; i++) {
    if (i === cells.length - 1 || cells[i][2] !== cells[i + 1][2]) {
      wp.push(cellToCm(cells[i]));
      hd.push(cells[i][2]);
    }
  }

  let len = 0;
  let time = 0;
  let turns = 0;
  let totalRotationDeg = 0;
  let totalTurnsIncludingInitial = 0;
  const seg = [];
  const ang = [];

  for (let i = 0; i < wp.length - 1; i++) {
    const d = Math.hypot(wp[i + 1][0] - wp[i][0], wp[i + 1][1] - wp[i][1]);
    const an = TURN_ANGLE_MAP[(hd[i + 1] - hd[i] + 4) % 4];
    seg.push(d);
    ang.push(an);
    len += d;
    totalRotationDeg += Math.abs(an);
    if (an !== 0) {
      totalTurnsIncludingInitial++;
      if (i > 0) turns++;
    }
    time += segmentTravelTime(d, vm, ac) + Math.abs(an) / wm + (an ? 0.3 : 0);
  }

  const waypointDetails = wp.map((p, i) => {
    const turnAngleDeg = i === 0 ? 0 : ang[i - 1];
    return {
      index: i === 0 ? 'S' : String(i),
      x: p[0],
      y: p[1],
      heading: hd[i],
      headingName: DIRECTIONS[hd[i]],
      headingDeg: DIRECTION_DEGREES[hd[i]],
      segmentDistCm: i === 0 ? 0 : seg[i - 1],
      turnAngleDeg,
      turnDirection: i === 0 ? 'Mulai' : (TURN_LABELS[String(turnAngleDeg)] || 'Lurus')
    };
  });

  const wRad = (wm * Math.PI) / 180;
  const straightW = vm / rr;
  const pivotWheelRad = ((LL / 2) * wRad) / rr;
  const arcWR = (vm + (LL / 2) * wRad) / rr;
  const arcWL = (vm - (LL / 2) * wRad) / rr;
  const cmPerTick = (2 * Math.PI * rr) / ppr;

  return {
    cs: cells,
    wp,
    hd,
    seg,
    ang,
    len,
    turns,
    initialTurnDeg: ang[0] || 0,
    totalTurnsIncludingInitial,
    totalRotationDeg,
    waypointDetails,
    time,
    r: safetyRadius,
    isTrivial: wp.length <= 1,
    kinematics: {
      straight: {
        vLinear: vm,
        wRadPerSec: straightW,
        rpm: (straightW * 60) / (2 * Math.PI)
      },
      pivot: {
        vLinear: 0,
        wBodyDegPerSec: wm,
        wBodyRadPerSec: wRad,
        wR: pivotWheelRad,
        wL: -pivotWheelRad,
        wheelRimCmPerSec: (LL / 2) * wRad
      },
      arc: {
        isReferenceOnly: true,
        vLinear: vm,
        wR: arcWR,
        wL: arcWL,
        turnRadiusCm: vm / wRad
      },
      encoder: {
        cmPerTick,
        ticksPerMeter: 100 / cmPerTick
      }
    }
  };
}
