import { DIRECTION_DEGREES } from '../core/constants.js';
import { degToRad, wrapAngleDeg, wrapAngleRad } from './differentialDrive.js';

export function createInitialRobotState({ start, startHeading }) {
  const thetaDeg = wrapAngleDeg(DIRECTION_DEGREES[startHeading] ?? 0);
  const thetaRad = wrapAngleRad(degToRad(thetaDeg));
  const x = start ? start.x : 0;
  const y = start ? start.y : 0;

  return {
    status: 'idle', // 'idle' | 'running' | 'paused' | 'goal_reached' | 'collision'
    t: 0,
    x,
    y,
    thetaRad,
    thetaDeg,
    v: 0,
    omegaRad: 0,
    omegaDeg: 0,
    wL: 0,
    wR: 0,
    distanceTraveled: 0,
    progress: 0,
    activeSegmentIndex: -1,
    activeMode: 'idle',
    collision: null,
    trail: [{ t: 0, x, y, thetaRad }]
  };
}

export function cloneRobotState(s) {
  return {
    ...s,
    collision: s.collision ? { ...s.collision, location: { ...s.collision.location } } : null,
    trail: s.trail.map((pt) => ({ ...pt }))
  };
}
