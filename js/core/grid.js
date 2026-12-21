import { ARENA_CM, DEFAULT_WALL_SEGMENTS } from './constants.js';

const kernelCache = new Map();

export function gridSizeForCell(cell) {
  return Math.ceil(ARENA_CM / cell);
}

export function clamp(val, min, max) {
  return Math.max(min, Math.min(max, val));
}

export function snapPoint(point, cell, N) {
  const i = clamp(Math.floor(point.x / cell), 0, N - 1);
  const j = clamp(Math.floor(point.y / cell), 0, N - 1);
  return {
    x: (i + 0.5) * cell,
    y: (j + 0.5) * cell
  };
}

/**
 * Rasterize the default guide maze using exact baseline tolerances
 * so default A* path metrics remain 100% consistent with astar_planner.html.
 */
export function createPresetWall(cell) {
  const N = gridSizeForCell(cell);
  const wall = new Uint8Array(N * N);
  const t = cell / 2;

  for (const [x1, y1, x2, y2] of DEFAULT_WALL_SEGMENTS) {
    for (let j = 0; j < N; j++) {
      const Y = (j + 0.5) * cell;
      if (Y < y1 - t || Y >= y2 + t) continue;
      for (let i = 0; i < N; i++) {
        const X = (i + 0.5) * cell;
        if (X >= x1 - t && X < x2 + t) {
          wall[j * N + i] = 1;
        }
      }
    }
  }
  return wall;
}

/**
 * Preserve user-drawn walls across grid resolution changes (1 / 2 / 4 cm).
 */
export function resampleWallGrid(oldWall, oldCell, oldN, newCell) {
  const newN = gridSizeForCell(newCell);
  if (oldCell === newCell && oldN === newN) {
    return new Uint8Array(oldWall);
  }

  const newWall = new Uint8Array(newN * newN);

  if (newCell < oldCell) {
    // Upsampling: map each new cell center to its parent old cell
    for (let j = 0; j < newN; j++) {
      const yCm = (j + 0.5) * newCell;
      const oj = clamp(Math.floor(yCm / oldCell), 0, oldN - 1);
      for (let i = 0; i < newN; i++) {
        const xCm = (i + 0.5) * newCell;
        const oi = clamp(Math.floor(xCm / oldCell), 0, oldN - 1);
        newWall[j * newN + i] = oldWall[oj * oldN + oi];
      }
    }
  } else {
    // Downsampling: conservative union of overlapping old cells
    for (let j = 0; j < newN; j++) {
      const y0 = j * newCell;
      const y1 = (j + 1) * newCell;
      const ojStart = clamp(Math.floor(y0 / oldCell), 0, oldN - 1);
      const ojEnd = clamp(Math.ceil(y1 / oldCell) - 1, 0, oldN - 1);

      for (let i = 0; i < newN; i++) {
        const x0 = i * newCell;
        const x1 = (i + 1) * newCell;
        const oiStart = clamp(Math.floor(x0 / oldCell), 0, oldN - 1);
        const oiEnd = clamp(Math.ceil(x1 / oldCell) - 1, 0, oldN - 1);

        let hit = 0;
        for (let oj = ojStart; oj <= ojEnd && !hit; oj++) {
          for (let oi = oiStart; oi <= oiEnd; oi++) {
            if (oldWall[oj * oldN + oi]) {
              hit = 1;
              break;
            }
          }
        }
        newWall[j * newN + i] = hit;
      }
    }
  }

  return newWall;
}

export function computeSafetyRadius(rw, rl, mg) {
  return Math.hypot(rw, rl) / 2 + mg;
}

function getCircularKernel(cell, safetyRadius) {
  const R = safetyRadius / cell;
  const key = `${cell}:${R.toFixed(6)}`;
  const cached = kernelCache.get(key);
  if (cached) return cached;

  const K = Math.ceil(R) + 1;
  const limit = R + 0.5;
  const offsets = [];

  for (let b = -K; b <= K; b++) {
    for (let a = -K; a <= K; a++) {
      if (Math.hypot(a, b) <= limit) {
        offsets.push([a, b]);
      }
    }
  }

  if (kernelCache.size > 24) {
    kernelCache.clear();
  }
  kernelCache.set(key, offsets);
  return offsets;
}

/**
 * Compute C-space obstacle inflation using precomputed circular offsets
 * and arena wall boundary checks.
 */
export function computeBlockedGrid(wall, N, cell, safetyRadius) {
  const blocked = new Uint8Array(N * N);
  const kernel = getCircularKernel(cell, safetyRadius);

  for (let j = 0; j < N; j++) {
    const Y = (j + 0.5) * cell;
    for (let i = 0; i < N; i++) {
      const X = (i + 0.5) * cell;
      if (Math.min(X, Y, ARENA_CM - X, ARENA_CM - Y) < safetyRadius) {
        blocked[j * N + i] = 1;
      }
      if (wall[j * N + i]) {
        for (let k = 0; k < kernel.length; k++) {
          const u = i + kernel[k][0];
          const v = j + kernel[k][1];
          if (u >= 0 && v >= 0 && u < N && v < N) {
            blocked[v * N + u] = 1;
          }
        }
      }
    }
  }

  return blocked;
}

export function countWallCells(wall) {
  let count = 0;
  for (let i = 0; i < wall.length; i++) {
    if (wall[i]) count++;
  }
  return count;
}

export function createHistoryStack(maxSize = 30) {
  const stack = [];

  return {
    push(snapshot) {
      stack.push({
        cell: snapshot.cell,
        N: snapshot.N,
        wall: new Uint8Array(snapshot.wall),
        st: { ...snapshot.st },
        gl: { ...snapshot.gl },
        startHeading: snapshot.startHeading
      });
      if (stack.length > maxSize) {
        stack.shift();
      }
    },
    pop() {
      return stack.pop() || null;
    },
    canUndo() {
      return stack.length > 0;
    },
    size() {
      return stack.length;
    }
  };
}
