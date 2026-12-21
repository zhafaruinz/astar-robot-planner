import assert from 'node:assert/strict';
import { getDefaultParams } from '../../js/core/constants.js';
import { gridSizeForCell } from '../../js/core/grid.js';
import { estimateFrontWallCorrection } from '../../js/sim/frontWallLocalizer.js';

const cell = 1;
const N = gridSizeForCell(cell);
const wall = new Uint8Array(N * N);
// Vertical mapped wall spanning y=30..90 at x=70.
for (let j = 30; j < 90; j++) wall[j * N + 70] = 1;
const params = getDefaultParams();

function test(name, fn) {
  fn();
  console.log(`PASS ${name}`);
}

test('front-wall range corrects only forward-axis odometry error', () => {
  // True center x=55, encoder estimate x=58; sensor origin is 7 cm ahead.
  // Wall starts at x=70, so the measured front range is about 8 cm.
  const result = estimateFrontWallCorrection({
    pose: { xCm: 58, yCm: 60, yawDeg: 0, frontCm: 8 },
    wall, N, cell, params
  });
  assert.equal(result.ok, true, JSON.stringify(result));
  assert.ok(Math.abs(result.dxCm + 3) <= 0.5, JSON.stringify(result));
  assert.ok(Math.abs(result.dyCm) < 0.01, JSON.stringify(result));
  assert.ok(result.residualCm <= 1, JSON.stringify(result));
});

test('does not correct when front sensor does not face a mapped wall', () => {
  const result = estimateFrontWallCorrection({
    pose: { xCm: 58, yCm: 20, yawDeg: 0, frontCm: 8 },
    wall, N, cell, params
  });
  assert.equal(result.ok, false);
});

test('does not accept invalid or out-of-range ultrasonic readings', () => {
  for (const frontCm of [null, 0, -1, 61, 400, NaN]) {
    const result = estimateFrontWallCorrection({
      pose: { xCm: 58, yCm: 60, yawDeg: 0, frontCm },
      wall, N, cell, params
    });
    assert.equal(result.ok, false, `frontCm=${frontCm}`);
  }
});

test('does not move pose laterally when robot is rotated 90 degrees', () => {
  const horizontalWall = new Uint8Array(N * N);
  for (let i = 30; i < 90; i++) horizontalWall[70 * N + i] = 1;
  const result = estimateFrontWallCorrection({
    pose: { xCm: 60, yCm: 58, yawDeg: 90, frontCm: 8 },
    wall: horizontalWall, N, cell, params
  });
  assert.equal(result.ok, true, JSON.stringify(result));
  assert.ok(Math.abs(result.dxCm) < 0.01, JSON.stringify(result));
  assert.ok(result.dyCm < -2.5 && result.dyCm > -3.5, JSON.stringify(result));
});

console.log('All front-wall localization tests passed.');
