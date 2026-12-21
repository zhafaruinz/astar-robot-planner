import { DIRECTION_DEGREES, TURN_LABELS } from './constants.js';

const DEG_TO_RAD = Math.PI / 180;

/**
 * Compute exact symmetric trapezoidal or triangular 1D motion profile.
 * Returns analytical boundary times and piecewise evaluator evalAt(localT).
 */
export function computeMotionProfile1D(magnitude, maxVel, maxAcc) {
  const dist = Math.abs(magnitude);
  if (!Number.isFinite(dist) || dist <= 1e-9 || maxVel <= 0 || maxAcc <= 0) {
    return {
      profileType: 'none',
      distance: 0,
      duration: 0,
      tAcc: 0,
      tCruise: 0,
      tDec: 0,
      vPeak: 0,
      aPeak: 0,
      evalAt: () => ({ s: 0, v: 0, a: 0 })
    };
  }

  const dCrit = (maxVel * maxVel) / maxAcc;
  let profileType;
  let tAcc;
  let tCruise;
  let tDec;
  let vPeak;

  if (dist >= dCrit) {
    profileType = 'trapezoidal';
    tAcc = maxVel / maxAcc;
    tCruise = (dist - dCrit) / maxVel;
    tDec = tAcc;
    vPeak = maxVel;
  } else {
    profileType = 'triangular';
    tAcc = Math.sqrt(dist / maxAcc);
    tCruise = 0;
    tDec = tAcc;
    vPeak = maxAcc * tAcc;
  }

  const duration = tAcc + tCruise + tDec;
  const dAcc = 0.5 * maxAcc * tAcc * tAcc;
  const dCruise = vPeak * tCruise;

  const evalAt = (rawT) => {
    const t = Math.max(0, Math.min(duration, rawT));
    if (t <= tAcc) {
      return {
        s: 0.5 * maxAcc * t * t,
        v: maxAcc * t,
        a: t < tAcc ? maxAcc : (tCruise > 0 ? 0 : -maxAcc)
      };
    }
    if (t <= tAcc + tCruise) {
      const tc = t - tAcc;
      return {
        s: dAcc + vPeak * tc,
        v: vPeak,
        a: 0
      };
    }
    const td = t - tAcc - tCruise;
    return {
      s: Math.min(dist, dAcc + dCruise + vPeak * td - 0.5 * maxAcc * td * td),
      v: Math.max(0, vPeak - maxAcc * td),
      a: t < duration ? -maxAcc : 0
    };
  };

  return {
    profileType,
    distance: dist,
    duration,
    tAcc,
    tCruise,
    tDec,
    vPeak,
    aPeak: maxAcc,
    evalAt
  };
}

export function computeLinearProfile(distanceCm, vMax, aMax) {
  return computeMotionProfile1D(distanceCm, vMax, aMax);
}

export function computeAngularProfile(angleDeg, wMaxDeg, alphaMaxDeg) {
  const dir = angleDeg >= 0 ? 1 : -1;
  const base = computeMotionProfile1D(Math.abs(angleDeg), wMaxDeg, alphaMaxDeg);

  return {
    ...base,
    dir,
    angleDeg,
    wPeakDeg: base.vPeak,
    alphaPeakDeg: base.aPeak,
    evalAt: (localT) => {
      const { s, v, a } = base.evalAt(localT);
      return {
        thetaDeg: dir * s,
        wDeg: dir * v,
        alphaDeg: dir * a
      };
    }
  };
}

/**
 * Build segment-based trajectory (explicit Pivot Turns + Straight Segments)
 * and dense time-series samples for differential-drive engineering charts.
 */
export function generateTrajectory(planResult, params, options = {}) {
  if (!planResult) return null;

  const sampleDt = options.sampleDt ?? 0.05;
  const { rr, LL, vm, ac, wm, aw = 180 } = params;
  const { wp, hd, seg, ang, isTrivial } = planResult;

  if (isTrivial || wp.length <= 1) {
    const p0 = wp[0] || [0, 0];
    const h0Deg = DIRECTION_DEGREES[hd[0]] ?? 0;
    return {
      segments: [],
      samples: [
        {
          t: 0,
          x: p0[0],
          y: p0[1],
          headingDeg: h0Deg,
          v: 0,
          a: 0,
          wDeg: 0,
          alphaDeg: 0,
          wL: 0,
          wR: 0,
          mode: 'idle'
        }
      ],
      summary: {
        totalDistanceCm: 0,
        totalTimeSec: 0,
        baselineTimeSec: 0,
        maxLinearVelCmS: 0,
        maxLinearAccCmS2: 0,
        maxAngularVelDegS: 0,
        maxAngularAccDegS2: 0,
        maxWheelRadS: 0,
        turnCount: 0,
        totalTurnsAll: 0,
        totalRotationDeg: 0,
        segmentCount: 0
      },
      arcTurnReference: planResult.kinematics.arc
    };
  }

  const segments = [];
  let cursorTime = 0;
  let currentHeadingDeg = DIRECTION_DEGREES[hd[0]] ?? 0;

  let maxLinearVelCmS = 0;
  let maxLinearAccCmS2 = 0;
  let maxAngularVelDegS = 0;
  let maxAngularAccDegS2 = 0;
  let maxWheelRadS = 0;

  for (let i = 0; i < wp.length - 1; i++) {
    const startPt = wp[i];
    const endPt = wp[i + 1];
    const turnDeg = ang[i];
    const distCm = seg[i];

    // 1. Pivot Turn segment (in-place rotation, v = 0)
    if (turnDeg !== 0) {
      const angProf = computeAngularProfile(turnDeg, wm, aw);
      const tStart = cursorTime;
      const tEnd = cursorTime + angProf.duration;
      const peakWheel = ((LL / 2) * (angProf.wPeakDeg * DEG_TO_RAD)) / rr;

      maxAngularVelDegS = Math.max(maxAngularVelDegS, angProf.wPeakDeg);
      maxAngularAccDegS2 = Math.max(maxAngularAccDegS2, angProf.alphaPeakDeg);
      maxWheelRadS = Math.max(maxWheelRadS, peakWheel);

      segments.push({
        id: segments.length + 1,
        mode: 'pivot',
        modeLabel: 'Pivot Turn',
        directionLabel: TURN_LABELS[String(turnDeg)] || `${turnDeg}°`,
        profileType: angProf.profileType,
        profileLabel: angProf.profileType === 'trapezoidal' ? 'Trapesium' : 'Segitiga',
        tStart,
        tEnd,
        duration: angProf.duration,
        tAcc: angProf.tAcc,
        tCruise: angProf.tCruise,
        tDec: angProf.tDec,
        distanceCm: 0,
        angleDeg: turnDeg,
        startHeadingDeg: currentHeadingDeg,
        endHeadingDeg: currentHeadingDeg + turnDeg,
        startPt: [...startPt],
        endPt: [...startPt],
        peakValue: angProf.wPeakDeg,
        peakUnit: '°/s',
        profile: angProf
      });

      currentHeadingDeg += turnDeg;
      cursorTime = tEnd;
    }

    // 2. Straight Motion segment (omega = 0)
    if (distCm > 0) {
      const linProf = computeLinearProfile(distCm, vm, ac);
      const tStart = cursorTime;
      const tEnd = cursorTime + linProf.duration;
      const ux = (endPt[0] - startPt[0]) / distCm;
      const uy = (endPt[1] - startPt[1]) / distCm;
      const peakWheel = linProf.vPeak / rr;

      maxLinearVelCmS = Math.max(maxLinearVelCmS, linProf.vPeak);
      maxLinearAccCmS2 = Math.max(maxLinearAccCmS2, linProf.aPeak);
      maxWheelRadS = Math.max(maxWheelRadS, peakWheel);

      segments.push({
        id: segments.length + 1,
        mode: 'straight',
        modeLabel: 'Gerak Lurus',
        directionLabel: 'Lurus',
        profileType: linProf.profileType,
        profileLabel: linProf.profileType === 'trapezoidal' ? 'Trapesium' : 'Segitiga',
        tStart,
        tEnd,
        duration: linProf.duration,
        tAcc: linProf.tAcc,
        tCruise: linProf.tCruise,
        tDec: linProf.tDec,
        distanceCm: distCm,
        angleDeg: 0,
        startHeadingDeg: currentHeadingDeg,
        endHeadingDeg: currentHeadingDeg,
        startPt: [...startPt],
        endPt: [...endPt],
        ux,
        uy,
        peakValue: linProf.vPeak,
        peakUnit: 'cm/s',
        profile: linProf
      });

      cursorTime = tEnd;
    }
  }

  // Generate high-accuracy time samples including exact piecewise corners
  const samples = [];
  const eps = 1e-6;

  for (const segObj of segments) {
    const localTimes = new Set([0, segObj.duration]);
    if (segObj.tAcc > eps && segObj.tAcc < segObj.duration - eps) {
      localTimes.add(segObj.tAcc - eps);
      localTimes.add(segObj.tAcc);
      localTimes.add(segObj.tAcc + eps);
    }
    const tDecStart = segObj.tAcc + segObj.tCruise;
    if (tDecStart > segObj.tAcc + eps && tDecStart < segObj.duration - eps) {
      localTimes.add(tDecStart - eps);
      localTimes.add(tDecStart);
      localTimes.add(tDecStart + eps);
    }

    for (let lt = sampleDt; lt < segObj.duration; lt += sampleDt) {
      localTimes.add(lt);
    }

    const sortedTimes = Array.from(localTimes).sort((a, b) => a - b);

    for (const lt of sortedTimes) {
      const globalT = segObj.tStart + lt;
      if (segObj.mode === 'straight') {
        const { s, v, a } = segObj.profile.evalAt(lt);
        const wWheel = v / rr;
        samples.push({
          t: globalT,
          x: segObj.startPt[0] + segObj.ux * s,
          y: segObj.startPt[1] + segObj.uy * s,
          headingDeg: segObj.startHeadingDeg,
          v,
          a,
          wDeg: 0,
          alphaDeg: 0,
          wL: wWheel,
          wR: wWheel,
          mode: 'straight'
        });
      } else {
        const { thetaDeg, wDeg, alphaDeg } = segObj.profile.evalAt(lt);
        const wRad = wDeg * DEG_TO_RAD;
        const wR = ((LL / 2) * wRad) / rr;
        const wL = -wR;
        samples.push({
          t: globalT,
          x: segObj.startPt[0],
          y: segObj.startPt[1],
          headingDeg: segObj.startHeadingDeg + thetaDeg,
          v: 0,
          a: 0,
          wDeg,
          alphaDeg,
          wL,
          wR,
          mode: 'pivot'
        });
      }
    }
  }

  return {
    segments,
    samples,
    summary: {
      totalDistanceCm: planResult.len,
      totalTimeSec: cursorTime,
      baselineTimeSec: planResult.time,
      maxLinearVelCmS,
      maxLinearAccCmS2,
      maxAngularVelDegS,
      maxAngularAccDegS2,
      maxWheelRadS,
      turnCount: planResult.turns,
      totalTurnsAll: planResult.totalTurnsIncludingInitial,
      totalRotationDeg: planResult.totalRotationDeg,
      segmentCount: segments.length
    },
    arcTurnReference: planResult.kinematics.arc
  };
}
