import { DIR_VECTORS } from './constants.js';

/**
 * 3D A* path search over state space (x, y, heading).
 * Preserves exact transition costs, turn penalties, and Manhattan heuristic
 * from the Phase 1 baseline. Optional recordTrace records step-by-step
 * expansion data without changing search order or resulting path.
 */
export function findPath({
  N,
  cell,
  blocked,
  start,
  goal,
  startHeading,
  turnPenalty,
  recordTrace = false
}) {
  if (!Number.isFinite(turnPenalty) || turnPenalty < 0) {
    return {
      ok: false,
      reason: 'invalid_penalty',
      message: 'Penalti belokan harus bernilai >= 0.',
      expandedNodes: 0,
      elapsedMs: 0,
      trace: recordTrace ? [] : null
    };
  }

  const sx = Math.floor(start.x / cell);
  const sy = Math.floor(start.y / cell);
  const gx = Math.floor(goal.x / cell);
  const gy = Math.floor(goal.y / cell);

  if (
    sx < 0 || sy < 0 || sx >= N || sy >= N ||
    gx < 0 || gy < 0 || gx >= N || gy >= N
  ) {
    return {
      ok: false,
      reason: 'out_of_bounds',
      message: 'Start/Goal berada di luar batas arena.',
      expandedNodes: 0,
      elapsedMs: 0,
      trace: recordTrace ? [] : null
    };
  }

  if (blocked[sy * N + sx] || blocked[gy * N + gx]) {
    return {
      ok: false,
      reason: 'blocked',
      message: 'Start/Goal berada di zona terlarang: perkecil robot/margin atau geser titiknya.',
      expandedNodes: 0,
      elapsedMs: 0,
      trace: recordTrace ? [] : null
    };
  }

  const t0 = performance.now();
  const totalStates = N * N * 4;
  const gScore = new Float64Array(totalStates).fill(1e9);
  const parent = new Int32Array(totalStates).fill(-1);
  const closed = new Uint8Array(totalStates);
  const heap = [];

  const push = (f, stateKey) => {
    heap.push([f, stateKey]);
    let i = heap.length - 1;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (heap[p][0] <= heap[i][0]) break;
      [heap[p], heap[i]] = [heap[i], heap[p]];
      i = p;
    }
  };

  const pop = () => {
    const top = heap[0];
    const last = heap.pop();
    if (heap.length > 0) {
      heap[0] = last;
      let i = 0;
      for (;;) {
        let m = i;
        const a = 2 * i + 1;
        const b = a + 1;
        if (a < heap.length && heap[a][0] < heap[m][0]) m = a;
        if (b < heap.length && heap[b][0] < heap[m][0]) m = b;
        if (m === i) break;
        [heap[m], heap[i]] = [heap[i], heap[m]];
        i = m;
      }
    }
    return top;
  };

  const heuristic = (x, y) => Math.abs(x - gx) + Math.abs(y - gy);
  const k0 = (sy * N + sx) * 4 + startHeading;
  gScore[k0] = 0;
  push(heuristic(sx, sy), k0);

  let endState = -1;
  let expandedNodes = 0;
  const trace = recordTrace ? [] : null;

  while (heap.length > 0) {
    const [, k] = pop();
    if (closed[k]) continue;
    closed[k] = 1;
    expandedNodes++;

    const d = k & 3;
    const c = k >> 2;
    const x = c % N;
    const y = (c / N) | 0;
    const curG = gScore[k];
    const curH = heuristic(x, y);
    const curF = curG + curH;

    let stepPushed = null;
    if (recordTrace) {
      stepPushed = [];
    }

    if (x === gx && y === gy) {
      if (recordTrace) {
        trace.push({
          step: expandedNodes,
          x,
          y,
          dir: d,
          g: curG,
          h: curH,
          f: curF,
          pushed: stepPushed
        });
      }
      endState = k;
      break;
    }

    for (let nd = 0; nd < 4; nd++) {
      const nx = x + DIR_VECTORS[nd][0];
      const ny = y + DIR_VECTORS[nd][1];
      if (nx < 0 || ny < 0 || nx >= N || ny >= N || blocked[ny * N + nx]) continue;

      const dd = (nd - d + 4) % 4;
      const turnCost = dd ? turnPenalty * (dd === 2 ? 2 : 1) : 0;
      const nk = (ny * N + nx) * 4 + nd;
      const nc = curG + 1 + turnCost;

      if (nc < gScore[nk]) {
        gScore[nk] = nc;
        parent[nk] = k;
        const nh = heuristic(nx, ny);
        const nf = nc + nh;
        push(nf, nk);
        if (recordTrace) {
          stepPushed.push({ x: nx, y: ny, dir: nd, g: nc, h: nh, f: nf });
        }
      }
    }

    if (recordTrace) {
      trace.push({
        step: expandedNodes,
        x,
        y,
        dir: d,
        g: curG,
        h: curH,
        f: curF,
        pushed: stepPushed
      });
    }
  }

  const elapsedMs = performance.now() - t0;

  if (endState < 0) {
    return {
      ok: false,
      reason: 'no_path',
      message: 'Tidak ada jalur: buka dinding atau perkecil robot.',
      expandedNodes,
      elapsedMs,
      trace
    };
  }

  const cells = [];
  for (let k = endState; k >= 0; k = parent[k]) {
    const c = k >> 2;
    cells.push([c % N, (c / N) | 0, k & 3]);
  }
  cells.reverse();

  return {
    ok: true,
    cells,
    expandedNodes,
    elapsedMs,
    trace
  };
}

/**
 * Reconstruct Open Set, Closed Set, and Active Node for step index [0..trace.length].
 */
export function buildSearchSnapshot(trace, stepCount, N) {
  const closedCells = new Map();
  const openCells = new Map();

  if (!trace || trace.length === 0 || stepCount <= 0) {
    return {
      stepCount: 0,
      totalSteps: trace ? trace.length : 0,
      closedCells,
      openCells,
      activeNode: null,
      openCount: 0,
      closedCount: 0,
      isComplete: false
    };
  }

  const limit = Math.min(stepCount, trace.length);
  let activeNode = null;

  for (let s = 0; s < limit; s++) {
    const entry = trace[s];
    const idx = entry.y * N + entry.x;
    const prevClosed = closedCells.get(idx);
    if (!prevClosed || entry.f < prevClosed.f) {
      closedCells.set(idx, {
        x: entry.x,
        y: entry.y,
        dir: entry.dir,
        g: entry.g,
        h: entry.h,
        f: entry.f
      });
    }
    openCells.delete(idx);

    if (entry.pushed) {
      for (let p = 0; p < entry.pushed.length; p++) {
        const nb = entry.pushed[p];
        const nIdx = nb.y * N + nb.x;
        if (closedCells.has(nIdx)) continue;
        const prevOpen = openCells.get(nIdx);
        if (!prevOpen || nb.f < prevOpen.f) {
          openCells.set(nIdx, nb);
        }
      }
    }

    activeNode = entry;
  }

  return {
    stepCount: limit,
    totalSteps: trace.length,
    closedCells,
    openCells,
    activeNode,
    openCount: openCells.size,
    closedCount: closedCells.size,
    isComplete: limit >= trace.length
  };
}
