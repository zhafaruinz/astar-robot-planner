import { ARENA_CM } from '../core/constants.js';

/**
 * Compute the 4 world-space corners of the oriented rectangular robot footprint.
 * Forward axis (length rl) points along (cos θ, sin θ).
 * Lateral axis (width rw) points along (-sin θ, cos θ).
 */
export function getRobotFootprintCorners(x, y, thetaRad, rw, rl) {
  const halfL = rl / 2;
  const halfW = rw / 2;
  const cos = Math.cos(thetaRad);
  const sin = Math.sin(thetaRad);

  const fx = cos * halfL;
  const fy = sin * halfL;
  const lx = -sin * halfW;
  const ly = cos * halfW;

  return [
    { x: x + fx + lx, y: y + fy + ly }, // Front-Left
    { x: x + fx - lx, y: y + fy - ly }, // Front-Right
    { x: x - fx - lx, y: y - fy - ly }, // Rear-Right
    { x: x - fx + lx, y: y - fy + ly }  // Rear-Left
  ];
}

function projectPoints(points, ax, ay) {
  let min = Infinity;
  let max = -Infinity;
  for (let i = 0; i < points.length; i++) {
    const p = points[i].x * ax + points[i].y * ay;
    if (p < min) min = p;
    if (p > max) max = p;
  }
  return [min, max];
}

function obbIntersectsCellAabb(corners, cos, sin, x0, y0, x1, y1) {
  const cellPts = [
    { x: x0, y: y0 },
    { x: x1, y: y0 },
    { x: x1, y: y1 },
    { x: x0, y: y1 }
  ];

  // Separating Axis Theorem across the 4 unique edge normals: X, Y, robot forward, robot lateral
  const axes = [
    [1, 0],
    [0, 1],
    [cos, sin],
    [-sin, cos]
  ];

  const eps = 1e-6;
  for (let i = 0; i < axes.length; i++) {
    const [ax, ay] = axes[i];
    const [rMin, rMax] = projectPoints(corners, ax, ay);
    const [cMin, cMax] = projectPoints(cellPts, ax, ay);
    if (rMax <= cMin + eps || cMax <= rMin + eps) {
      return false;
    }
  }
  return true;
}

/**
 * Check collision of the oriented rectangular robot footprint against:
 * 1. Arena boundary [0, ARENA_CM] x [0, ARENA_CM]
 * 2. Occupied grid wall cells (exact OBB-vs-AABB SAT)
 */
export function checkRobotCollision({ x, y, thetaRad, rw, rl, wall, N, cell }) {
  const corners = getRobotFootprintCorners(x, y, thetaRad, rw, rl);

  // 1. Out-of-arena boundary check
  for (let k = 0; k < corners.length; k++) {
    const c = corners[k];
    if (c.x < 0 || c.x > ARENA_CM || c.y < 0 || c.y > ARENA_CM) {
      return {
        collided: true,
        type: 'out_of_bounds',
        location: { x: c.x, y: c.y },
        corners,
        message: `Robot keluar dari batas arena pada (${c.x.toFixed(1)}, ${c.y.toFixed(1)}) cm.`
      };
    }
  }

  if (!wall || !N || !cell) {
    return { collided: false, type: null, location: null, corners, message: '' };
  }

  // 2. Wall cell OBB intersection check within footprint AABB
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;
  for (let k = 0; k < corners.length; k++) {
    if (corners[k].x < minX) minX = corners[k].x;
    if (corners[k].x > maxX) maxX = corners[k].x;
    if (corners[k].y < minY) minY = corners[k].y;
    if (corners[k].y > maxY) maxY = corners[k].y;
  }

  const iStart = Math.max(0, Math.floor(minX / cell));
  const iEnd = Math.min(N - 1, Math.floor(maxX / cell));
  const jStart = Math.max(0, Math.floor(minY / cell));
  const jEnd = Math.min(N - 1, Math.floor(maxY / cell));

  const cos = Math.cos(thetaRad);
  const sin = Math.sin(thetaRad);

  for (let j = jStart; j <= jEnd; j++) {
    const y0 = j * cell;
    const y1 = Math.min(ARENA_CM, (j + 1) * cell);
    for (let i = iStart; i <= iEnd; i++) {
      if (!wall[j * N + i]) continue;
      const x0 = i * cell;
      const x1 = Math.min(ARENA_CM, (i + 1) * cell);
      if (obbIntersectsCellAabb(corners, cos, sin, x0, y0, x1, y1)) {
        const cx = (x0 + x1) / 2;
        const cy = (y0 + y1) / 2;
        return {
          collided: true,
          type: 'wall',
          cell: { i, j },
          location: { x: cx, y: cy },
          corners,
          message: `Tabrakan dengan dinding pada sel (${i}, ${j}) / (${cx.toFixed(1)}, ${cy.toFixed(1)}) cm.`
        };
      }
    }
  }

  return { collided: false, type: null, location: null, corners, message: '' };
}
