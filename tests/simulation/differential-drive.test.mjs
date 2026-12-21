import assert from 'node:assert/strict';
import {
  DEFAULT_GOAL,
  DEFAULT_HEADING,
  DEFAULT_START,
  getDefaultParams
} from '../../js/core/constants.js';
import {
  computeBlockedGrid,
  computeSafetyRadius,
  createPresetWall,
  gridSizeForCell,
  snapPoint
} from '../../js/core/grid.js';
import { findPath } from '../../js/core/astar.js';
import { analyzeTrajectory } from '../../js/core/kinematics.js';
import { generateTrajectory } from '../../js/core/trajectory.js';
import { forwardKinematics, integrateDifferentialDrive } from '../../js/sim/differentialDrive.js';
import { DifferentialDriveSimulator } from '../../js/sim/simulationEngine.js';

function approx(actual, expected, tol = 1e-3, label = '') {
  assert.ok(
    Number.isFinite(actual) && Math.abs(actual - expected) <= tol,
    `${label}: expected ${expected} ± ${tol}, got ${actual}`
  );
}

function buildScenario({ start, goal, startHeading, wall = null, cell = 2 }) {
  const params = getDefaultParams();
  const N = gridSizeForCell(cell);
  const gridWall = wall || new Uint8Array(N * N);
  const blocked = computeBlockedGrid(
    gridWall,
    N,
    cell,
    computeSafetyRadius(params.rw, params.rl, params.mg)
  );
  const st = snapPoint(start, cell, N);
  const gl = snapPoint(goal, cell, N);
  const search = findPath({ N, cell, blocked, start: st, goal: gl, startHeading, turnPenalty: params.tp });
  assert.equal(search.ok, true, 'A* path found');
  const planResult = analyzeTrajectory(search.cells, cell, startHeading, params);
  const trajectory = generateTrajectory(planResult, params);
  return { params, cell, N, wall: gridWall, st, gl, planResult, trajectory };
}

const results = [];
function test(name, fn) {
  fn();
  results.push({ name, status: 'PASS' });
}

// 1. Gerak lurus
test('1. Straight motion (40 cm East -> exact position, zero heading drift)', () => {
  const sc = buildScenario({ start: { x: 20, y: 60 }, goal: { x: 60, y: 60 }, startHeading: 0 });
  const sim = new DifferentialDriveSimulator({ fixedDt: 0.01 });
  sim.configure({ ...sc, start: sc.st, startHeading: 0 });
  sim.stepFixed(500);

  const snap = sim.getSnapshot();
  assert.equal(snap.state.status, 'goal_reached');
  approx(snap.state.x, sc.gl.x, 1e-3, 'final x');
  approx(snap.state.y, sc.gl.y, 1e-3, 'final y');
  approx(snap.state.thetaDeg, 0, 1e-3, 'final heading');
  approx(snap.state.t, 2.5, 1e-4, 'duration');
  approx(snap.comparison.simulatedDistanceCm, 40, 1e-3, 'simulated distance');
  approx(snap.comparison.finalPositionErrorCm, 0, 1e-3, 'final error');
});

// 2. Pivot 90 derajat
test('2. Pivot 90 degrees (in-place CCW turn, x/y constant, theta=+90 deg)', () => {
  const sc = buildScenario({ start: { x: 30, y: 30 }, goal: { x: 30, y: 60 }, startHeading: 0 });
  const sim = new DifferentialDriveSimulator({ fixedDt: 0.01 });
  sim.configure({ ...sc, start: sc.st, startHeading: 0 });
  // First segment is 90° pivot turn of duration 1.50 s = 150 fixed steps
  sim.stepFixed(150);

  const mid = sim.getSnapshot().state;
  approx(mid.t, 1.5, 1e-4, 'pivot time');
  approx(mid.x, sc.st.x, 1e-4, 'x unchanged during pivot');
  approx(mid.y, sc.st.y, 1e-4, 'y unchanged during pivot');
  approx(mid.thetaDeg, 90, 1e-3, 'rotated +90 deg');
});

// 3. Pivot 180 derajat
test('3. Pivot 180 degrees (facing West -> East, 2.50 s pivot to 0 deg)', () => {
  const sc = buildScenario({ start: { x: 30, y: 60 }, goal: { x: 70, y: 60 }, startHeading: 2 });
  const sim = new DifferentialDriveSimulator({ fixedDt: 0.01 });
  sim.configure({ ...sc, start: sc.st, startHeading: 2 });
  // First segment is 180° pivot turn of duration 2.50 s = 250 fixed steps
  sim.stepFixed(250);

  const mid = sim.getSnapshot().state;
  approx(mid.t, 2.5, 1e-4, '180 deg pivot time');
  approx(mid.x, sc.st.x, 1e-4, 'x unchanged during 180 pivot');
  approx(mid.y, sc.st.y, 1e-4, 'y unchanged during 180 pivot');
  approx(mid.thetaDeg, 0, 1e-3, 'rotated from 180 to 0 deg');
});

// 4. Gerak dengan wheel velocity berbeda (differential drive arc kinematics)
test('4. Differential wheel velocities (wR > wL follows exact circular arc)', () => {
  const params = getDefaultParams(); // r=3.25, L=13
  const wL = 2.0; // rad/s
  const wR = 6.0; // rad/s
  const { v, omegaRad } = forwardKinematics(wL, wR, params.rr, params.LL);
  // Analytical: v = 3.25/2 * 8 = 13.0 cm/s, omega = 3.25/13 * 4 = 1.0 rad/s, R = v/omega = 13.0 cm
  approx(v, 13.0, 1e-6, 'forward v');
  approx(omegaRad, 1.0, 1e-6, 'forward omega');

  // Integrate for half circle (t = pi seconds at dt = 0.01 s -> 314 steps + remainder)
  let pose = { x: 60, y: 40, thetaRad: 0 };
  const dt = 0.01;
  const totalT = Math.PI;
  let t = 0;
  while (t < totalT - 1e-9) {
    const stepDt = Math.min(dt, totalT - t);
    pose = integrateDifferentialDrive(pose, wL, wR, params, stepDt);
    t += stepDt;
  }
  // After half-circle CCW of radius R=13 cm from (60,40) facing East:
  // Center is (60, 53), end pose is (60, 66) facing West (180 deg)
  approx(pose.x, 60.0, 0.02, 'arc end x');
  approx(pose.y, 66.0, 0.02, 'arc end y');
  approx(Math.abs(pose.thetaDeg), 180.0, 0.05, 'arc end heading');
});

// 5. Gerak multi-waypoint (Default Maze Panduan + Determinism Check)
test('5. Multi-waypoint Maze Panduan — deterministic & sub-mm tracking', () => {
  const wall = createPresetWall(2);
  const sc = buildScenario({
    start: DEFAULT_START,
    goal: DEFAULT_GOAL,
    startHeading: DEFAULT_HEADING,
    wall
  });

  const runOnce = () => {
    const sim = new DifferentialDriveSimulator({ fixedDt: 0.01 });
    sim.configure({ ...sc, start: sc.st, startHeading: DEFAULT_HEADING });
    sim.stepFixed(5000);
    return sim.getSnapshot();
  };

  const run1 = runOnce();
  const run2 = runOnce();

  assert.equal(run1.state.status, 'goal_reached');
  assert.equal(run1.state.x, run2.state.x, 'deterministic x');
  assert.equal(run1.state.y, run2.state.y, 'deterministic y');
  assert.equal(run1.state.t, run2.state.t, 'deterministic t');
  approx(run1.comparison.plannedDistanceCm, 236.0, 1e-4, 'Reference baseline len preserved');
  approx(run1.comparison.simulatedDistanceCm, 236.0, 0.05, 'simulated distance matches');
  approx(run1.comparison.finalPositionErrorCm, 0, 0.05, 'final position error');
  approx(run1.comparison.maxCrossTrackErrorCm, 0, 0.05, 'max cross-track error');
});

// 6. Collision dengan dinding
test('6. Wall collision stops simulation immediately without modifying A* path', () => {
  const params = getDefaultParams();
  const cell = 2;
  const N = gridSizeForCell(cell);
  const wall = new Uint8Array(N * N);
  // Place vertical wall at x = 60 cm (i = 30)
  for (let j = 20; j <= 40; j++) wall[j * N + 30] = 1;

  const sim = new DifferentialDriveSimulator({ fixedDt: 0.01 });
  sim.configure({
    planResult: null,
    trajectory: null,
    wall,
    N,
    cell,
    start: { x: 40, y: 60 },
    startHeading: 0, // East toward wall at x = 60
    params
  });

  // Drive straight East (wL = wR = 6 rad/s -> v = 19.5 cm/s) until collision
  for (let k = 0; k < 200; k++) {
    const col = sim.stepWithWheelVelocities(6, 6, 0.01, wall, N, cell, params);
    if (col.collided) break;
  }

  assert.equal(sim.state.status, 'collision');
  assert.equal(sim.state.collision.type, 'wall');
  // Front edge is x + rl/2 = x + 7 >= 60 => center x ≈ 53 cm
  approx(sim.state.x, 53.0, 0.5, 'wall contact x');
  assert.equal(sim.state.v, 0, 'halted velocity on collision');
});

// 7. Robot keluar arena
test('7. Out-of-bounds arena exit detected and halts simulation', () => {
  const params = getDefaultParams();
  const cell = 2;
  const N = gridSizeForCell(cell);
  const wall = new Uint8Array(N * N);

  const sim = new DifferentialDriveSimulator({ fixedDt: 0.01 });
  sim.configure({
    planResult: null,
    trajectory: null,
    wall,
    N,
    cell,
    start: { x: 108, y: 60 },
    startHeading: 0, // East toward x = 122 boundary
    params
  });

  for (let k = 0; k < 200; k++) {
    const col = sim.stepWithWheelVelocities(6, 6, 0.01, wall, N, cell, params);
    if (col.collided) break;
  }

  assert.equal(sim.state.status, 'collision');
  assert.equal(sim.state.collision.type, 'out_of_bounds');
  assert.ok(sim.state.collision.location.x > 122, 'detected exit past 122 cm');
});

// 8. Pause dan resume
test('8. Pause freezes simulation state and Resume completes to Goal', () => {
  const sc = buildScenario({ start: { x: 20, y: 60 }, goal: { x: 60, y: 60 }, startHeading: 0 });
  const sim = new DifferentialDriveSimulator({ fixedDt: 0.01 });
  sim.configure({ ...sc, start: sc.st, startHeading: 0 });

  sim.play();
  sim.advanceWallClock(0.5); // 0.5s simulated
  sim.pause();
  const pausedT = sim.state.t;
  const pausedX = sim.state.x;
  assert.equal(sim.state.status, 'paused');

  // Advancing wall clock while paused must NOT move robot
  sim.advanceWallClock(0.5);
  assert.equal(sim.state.t, pausedT);
  assert.equal(sim.state.x, pausedX);

  // Resume and finish
  sim.resume();
  assert.equal(sim.state.status, 'running');
  for (let i = 0; i < 30; i++) sim.advanceWallClock(0.1);
  assert.equal(sim.state.status, 'goal_reached');
  approx(sim.state.x, sc.gl.x, 1e-3, 'resumed to goal');
});

// 9. Reset
test('9. Reset restores initial pose, t=0, trail length 1, status=idle', () => {
  const sc = buildScenario({ start: { x: 20, y: 60 }, goal: { x: 60, y: 60 }, startHeading: 0 });
  const sim = new DifferentialDriveSimulator({ fixedDt: 0.01 });
  sim.configure({ ...sc, start: sc.st, startHeading: 0 });

  sim.stepFixed(80);
  assert.ok(sim.state.t > 0.5 && sim.state.trail.length > 2);

  sim.reset();
  assert.equal(sim.state.status, 'idle');
  assert.equal(sim.state.t, 0);
  assert.equal(sim.state.x, sc.st.x);
  assert.equal(sim.state.y, sc.st.y);
  assert.equal(sim.state.trail.length, 1);
  assert.equal(sim.state.collision, null);
});

// 10. Goal reached (including Start == Goal trivial case + no NaN/Infinity)
test('10. Goal reached stops cleanly with zero velocities and no NaN/Infinity', () => {
  const sc = buildScenario({ start: { x: 40, y: 40 }, goal: { x: 40, y: 40 }, startHeading: 1 });
  const sim = new DifferentialDriveSimulator({ fixedDt: 0.01 });
  sim.configure({ ...sc, start: sc.st, startHeading: 1 });
  sim.play();

  const snap = sim.getSnapshot();
  assert.equal(snap.state.status, 'goal_reached');
  assert.equal(snap.state.progress, 1);
  assert.equal(snap.state.v, 0);
  assert.equal(snap.state.omegaRad, 0);
  assert.ok(Number.isFinite(snap.comparison.finalPositionErrorCm));
  assert.equal(snap.comparison.finalPositionErrorCm, 0);
});

console.log(`ALL ${results.length} DIFFERENTIAL DRIVE SIMULATION TESTS PASSED:`);
for (const r of results) {
  console.log(`  [PASS] ${r.name}`);
}
