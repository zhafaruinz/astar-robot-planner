import assert from 'node:assert/strict';
import {
  DEFAULT_GOAL,
  DEFAULT_HEADING,
  DEFAULT_START,
  getDefaultParams,
  validateParams
} from '../../js/core/constants.js';
import {
  computeBlockedGrid,
  computeSafetyRadius,
  countWallCells,
  createPresetWall,
  gridSizeForCell,
  resampleWallGrid,
  snapPoint
} from '../../js/core/grid.js';
import { buildSearchSnapshot, findPath } from '../../js/core/astar.js';
import { analyzeTrajectory } from '../../js/core/kinematics.js';
import {
  computeAngularProfile,
  computeLinearProfile,
  generateTrajectory
} from '../../js/core/trajectory.js';

function approx(actual, expected, tol = 1e-4, label = '') {
  assert.ok(
    Math.abs(actual - expected) <= tol,
    `${label}: expected ${expected} ± ${tol}, got ${actual}`
  );
}

const results = [];
function test(name, fn) {
  fn();
  results.push({ name, status: 'PASS' });
}

// 1. Jalur lurus tanpa belokan (Trapesium & Segitiga)
test('1a. Straight path without turns — Trapezoidal (40 cm, v=20, a=40 => T=2.50s)', () => {
  const params = getDefaultParams();
  const cell = 2;
  const N = gridSizeForCell(cell);
  const wall = new Uint8Array(N * N);
  const r = computeSafetyRadius(params.rw, params.rl, params.mg);
  const blocked = computeBlockedGrid(wall, N, cell, r);
  const start = snapPoint({ x: 20, y: 60 }, cell, N); // (21, 61)
  const goal = snapPoint({ x: 60, y: 60 }, cell, N);  // (61, 61), d = 40 cm
  const search = findPath({ N, cell, blocked, start, goal, startHeading: 0, turnPenalty: params.tp });
  assert.equal(search.ok, true);

  const plan = analyzeTrajectory(search.cells, cell, 0, params);
  const traj = generateTrajectory(plan, params);

  approx(plan.len, 40, 1e-6, 'distance');
  assert.equal(plan.turns, 0);
  assert.equal(plan.totalRotationDeg, 0);
  assert.equal(traj.segments.length, 1);
  assert.equal(traj.segments[0].mode, 'straight');
  assert.equal(traj.segments[0].profileType, 'trapezoidal');
  // Analytical: d_crit = 20^2 / 40 = 10 cm <= 40 cm -> T = 40/20 + 20/40 = 2.5 s
  approx(traj.summary.totalTimeSec, 2.5, 1e-6, 'trapezoidal time');
  approx(traj.summary.maxLinearVelCmS, 20, 1e-6, 'vPeak');
  approx(traj.summary.maxLinearAccCmS2, 40, 1e-6, 'aPeak');
});

test('1b. Straight path without turns — Triangular (8 cm, v=20, a=40 => T=2*sqrt(0.2))', () => {
  const prof = computeLinearProfile(8, 20, 40);
  assert.equal(prof.profileType, 'triangular');
  approx(prof.duration, 2 * Math.sqrt(8 / 40), 1e-6, 'triangular T');
  approx(prof.vPeak, Math.sqrt(40 * 8), 1e-6, 'triangular vPeak');

  const params = getDefaultParams();
  const cell = 2;
  const N = gridSizeForCell(cell);
  const wall = new Uint8Array(N * N);
  const blocked = computeBlockedGrid(wall, N, cell, computeSafetyRadius(params.rw, params.rl, params.mg));
  const start = snapPoint({ x: 20, y: 60 }, cell, N); // (21, 61)
  const goal = snapPoint({ x: 28, y: 60 }, cell, N);  // (29, 61), d = 8 cm
  const search = findPath({ N, cell, blocked, start, goal, startHeading: 0, turnPenalty: params.tp });
  assert.equal(search.ok, true);
  const plan = analyzeTrajectory(search.cells, cell, 0, params);
  const traj = generateTrajectory(plan, params);
  assert.equal(traj.segments[0].profileType, 'triangular');
  approx(traj.summary.totalTimeSec, 2 * Math.sqrt(0.2), 1e-6, 'traj triangular T');
  approx(traj.summary.maxLinearVelCmS, Math.sqrt(320), 1e-6, 'traj triangular vPeak');
});

// 2. Jalur dengan satu belokan 90 derajat
test('2. Single 90-degree turn (East -> North, CCW pivot + straight segments)', () => {
  const params = getDefaultParams(); // vm=20, ac=40, wm=90, aw=180, rr=3.25, LL=13
  const cell = 2;
  const N = gridSizeForCell(cell);
  const wall = new Uint8Array(N * N);
  const blocked = computeBlockedGrid(wall, N, cell, computeSafetyRadius(params.rw, params.rl, params.mg));
  const start = snapPoint({ x: 30, y: 30 }, cell, N); // (31, 31)
  const goal = snapPoint({ x: 60, y: 60 }, cell, N);  // (61, 61): dx=30, dy=30
  const search = findPath({ N, cell, blocked, start, goal, startHeading: 0, turnPenalty: params.tp });
  assert.equal(search.ok, true);

  const plan = analyzeTrajectory(search.cells, cell, 0, params);
  const traj = generateTrajectory(plan, params);

  approx(plan.len, 60, 1e-6, 'L-path distance');
  assert.equal(plan.turns, 1);
  assert.equal(plan.totalRotationDeg, 90);
  // 2 straight segments (30 cm each -> T=2.0s each) + 1 pivot 90 deg (wm=90, aw=180 -> 90/90 + 90/180 = 1.5s)
  approx(traj.summary.totalTimeSec, 2.0 + 1.5 + 2.0, 1e-6, 'L-path total time');
  const pivotSeg = traj.segments.find((s) => s.mode === 'pivot');
  assert.ok(pivotSeg, 'pivot segment exists');
  assert.equal(pivotSeg.profileType, 'trapezoidal');
  approx(pivotSeg.duration, 1.5, 1e-6, '90 deg pivot duration');
  // Wheel speed during pivot: wR = +(L/2)*wRad/r = 6.5*(pi/2)/3.25 = pi rad/s
  approx(plan.kinematics.pivot.wR, Math.PI, 1e-5, 'pivot wR');
  approx(plan.kinematics.pivot.wL, -Math.PI, 1e-5, 'pivot wL');
});

// 3. Jalur dengan belokan 180 derajat
test('3. 180-degree turn (facing West, Goal due East -> 180 deg pivot + straight)', () => {
  const params = getDefaultParams();
  const cell = 2;
  const N = gridSizeForCell(cell);
  const wall = new Uint8Array(N * N);
  const blocked = computeBlockedGrid(wall, N, cell, computeSafetyRadius(params.rw, params.rl, params.mg));
  const start = snapPoint({ x: 30, y: 60 }, cell, N); // (31, 61)
  const goal = snapPoint({ x: 70, y: 60 }, cell, N);  // (71, 61), d = 40 cm East
  // Start heading = 2 (Barat), so robot must do 180° turn first
  const search = findPath({ N, cell, blocked, start, goal, startHeading: 2, turnPenalty: params.tp });
  assert.equal(search.ok, true);

  const plan = analyzeTrajectory(search.cells, cell, 2, params);
  const traj = generateTrajectory(plan, params);

  assert.equal(plan.initialTurnDeg, 180);
  assert.equal(plan.totalRotationDeg, 180);
  assert.equal(plan.waypointDetails[1].turnDirection, 'Putar Balik (180°)');
  // Analytical: 180° pivot (wm=90, aw=180 => 180/90 + 90/180 = 2.5s) + 40 cm straight (2.5s) = 5.0s
  const ang180 = computeAngularProfile(180, 90, 180);
  approx(ang180.duration, 2.5, 1e-6, '180 deg pivot time');
  approx(traj.summary.totalTimeSec, 5.0, 1e-6, '180 deg + 40 cm total time');
});

// 4. Multi-waypoint baseline maze regression + A* trace parity
test('4. Multi-waypoint baseline maze — reference parity & recordTrace identity', () => {
  const params = getDefaultParams();
  const cell = 2;
  const N = gridSizeForCell(cell);
  const wall = createPresetWall(cell);
  const blocked = computeBlockedGrid(wall, N, cell, computeSafetyRadius(params.rw, params.rl, params.mg));
  const start = snapPoint(DEFAULT_START, cell, N);
  const goal = snapPoint(DEFAULT_GOAL, cell, N);

  const fast = findPath({ N, cell, blocked, start, goal, startHeading: DEFAULT_HEADING, turnPenalty: params.tp, recordTrace: false });
  const traced = findPath({ N, cell, blocked, start, goal, startHeading: DEFAULT_HEADING, turnPenalty: params.tp, recordTrace: true });

  assert.equal(fast.ok, true);
  assert.equal(traced.ok, true);
  assert.deepEqual(traced.cells, fast.cells, 'recordTrace must not alter A* path');
  assert.ok(traced.trace.length > 0, 'trace recorded');

  const plan = analyzeTrajectory(fast.cells, cell, DEFAULT_HEADING, params);
  approx(plan.len, 236.0, 1e-6, 'Reference baseline len');
  assert.equal(plan.cs.length - 1, 118, 'Reference baseline cells');
  assert.equal(plan.turns, 4, 'Reference baseline turns');
  approx(plan.time, 19.5, 0.05, 'Reference baseline time');
  assert.equal(plan.wp.length, 6, 'S + 5 waypoints');
  assert.equal(plan.totalRotationDeg, 360, '4 x 90 deg turns');

  const snapMid = buildSearchSnapshot(traced.trace, Math.floor(traced.trace.length / 2), N);
  assert.ok(snapMid.closedCount > 0 && snapMid.openCount > 0, 'Open & Closed sets populated');
  assert.equal(snapMid.isComplete, false);
  const snapEnd = buildSearchSnapshot(traced.trace, traced.trace.length, N);
  assert.equal(snapEnd.isComplete, true);

  const traj = generateTrajectory(plan, params);
  assert.equal(traj.segments.length, 9, '5 straight + 4 pivot segments');
  assert.ok(traj.samples.length > 100, 'dense trajectory samples generated');
});

// 5. Start sama dengan Goal
test('5. Start == Goal handled cleanly with zero NaN', () => {
  const params = getDefaultParams();
  const cell = 2;
  const N = gridSizeForCell(cell);
  const wall = createPresetWall(cell);
  const blocked = computeBlockedGrid(wall, N, cell, computeSafetyRadius(params.rw, params.rl, params.mg));
  const start = snapPoint(DEFAULT_START, cell, N);
  const search = findPath({ N, cell, blocked, start, goal: start, startHeading: DEFAULT_HEADING, turnPenalty: params.tp });
  assert.equal(search.ok, true);

  const plan = analyzeTrajectory(search.cells, cell, DEFAULT_HEADING, params);
  const traj = generateTrajectory(plan, params);
  assert.equal(plan.isTrivial, true);
  assert.equal(plan.len, 0);
  assert.equal(traj.segments.length, 0);
  assert.equal(traj.summary.totalTimeSec, 0);
  assert.equal(Number.isFinite(traj.summary.maxLinearVelCmS), true);
});

// 6. Goal tidak dapat dijangkau
test('6. Unreachable Goal returns ok=false with reason=no_path', () => {
  const params = getDefaultParams();
  const cell = 2;
  const N = gridSizeForCell(cell);
  const wall = new Uint8Array(N * N);
  // Full vertical wall dividing arena at x = 60 cm (i = 30)
  for (let j = 0; j < N; j++) wall[j * N + 30] = 1;
  const blocked = computeBlockedGrid(wall, N, cell, computeSafetyRadius(params.rw, params.rl, params.mg));
  const start = snapPoint({ x: 20, y: 60 }, cell, N);
  const goal = snapPoint({ x: 100, y: 60 }, cell, N);
  const search = findPath({ N, cell, blocked, start, goal, startHeading: 0, turnPenalty: params.tp, recordTrace: true });
  assert.equal(search.ok, false);
  assert.equal(search.reason, 'no_path');
  assert.ok(search.trace.length > 0, 'trace still records explored dead-end');
});

// 7. Perubahan resolusi grid (1 cm, 2 cm, 4 cm)
test('7. Grid resolution changes preserve walls and yield valid trajectories', () => {
  const params = getDefaultParams();
  const wall2 = createPresetWall(2);
  const n2 = gridSizeForCell(2);
  const wall1 = resampleWallGrid(wall2, 2, n2, 1);
  const wall4 = resampleWallGrid(wall2, 2, n2, 4);
  assert.ok(countWallCells(wall1) > countWallCells(wall2), 'upsampling preserves walls');
  assert.ok(countWallCells(wall4) > 0, 'downsampling preserves walls');

  for (const [cell, wall] of [[1, wall1], [2, wall2], [4, wall4]]) {
    const N = gridSizeForCell(cell);
    const blocked = computeBlockedGrid(wall, N, cell, computeSafetyRadius(params.rw, params.rl, params.mg));
    const start = snapPoint(DEFAULT_START, cell, N);
    const goal = snapPoint(DEFAULT_GOAL, cell, N);
    const search = findPath({ N, cell, blocked, start, goal, startHeading: DEFAULT_HEADING, turnPenalty: params.tp });
    assert.equal(search.ok, true, `path found at cell=${cell}`);
    const plan = analyzeTrajectory(search.cells, cell, DEFAULT_HEADING, params);
    const traj = generateTrajectory(plan, params);
    assert.ok(Number.isFinite(traj.summary.totalTimeSec) && traj.summary.totalTimeSec > 0);
  }
});

// 8. Input kecepatan dan percepatan ekstrem + invalid guard
test('8. Extreme velocity/acceleration bounds & invalid input rejection', () => {
  // High extreme (valid): vm=300, ac=1000, wm=720, aw=3600
  const high = validateParams({ ...getDefaultParams(), vm: 300, ac: 1000, wm: 720, aw: 3600 });
  assert.equal(high.valid, true);
  const profHigh = computeLinearProfile(40, high.params.vm, high.params.ac);
  assert.equal(profHigh.profileType, 'triangular'); // dCrit = 90000/1000 = 90 > 40
  approx(profHigh.duration, 2 * Math.sqrt(40 / 1000), 1e-6, 'high extreme triangular T');

  // Low extreme (valid): vm=1, ac=1, wm=1, aw=10
  const low = validateParams({ ...getDefaultParams(), vm: 1, ac: 1, wm: 1, aw: 10 });
  assert.equal(low.valid, true);
  const profLow = computeLinearProfile(40, low.params.vm, low.params.ac);
  assert.equal(profLow.profileType, 'trapezoidal'); // dCrit = 1 <= 40
  approx(profLow.duration, 41.0, 1e-6, 'low extreme trapezoidal T');

  // Invalid inputs rejected cleanly
  const bad = validateParams({ ...getDefaultParams(), tp: -1, vm: 0, ac: -5, aw: 0 });
  assert.equal(bad.valid, false);
  assert.ok(bad.errors.tp && bad.errors.vm && bad.errors.ac && bad.errors.aw);
});

console.log(`ALL ${results.length} MATHEMATICAL VALIDATION TESTS PASSED:`);
for (const r of results) {
  console.log(`  [PASS] ${r.name}`);
}
