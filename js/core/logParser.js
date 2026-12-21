function parseStrictNumber(token) {
  if (token === undefined || token === null) return NaN;
  const trimmed = String(token).trim();
  if (trimmed === '') return NaN;
  const num = Number(trimmed);
  return Number.isFinite(num) ? num : NaN;
}

/**
 * Parse Serial log lines ("LOG,t,x,y,yaw,depan" or "x,y").
 * Ignores blank lines, headers, and malformed tokens (preventing false [0,0] artifacts).
 */
export function parseSerialLog(rawText) {
  if (!rawText || !rawText.trim()) {
    return {
      points: [],
      records: [],
      validLines: 0,
      ignoredLines: 0
    };
  }

  const lines = rawText.split(/\r?\n/);
  const points = [];
  const records = [];
  let ignoredLines = 0;

  for (const rawLine of lines) {
    const line = rawLine.trim();
    if (!line) continue;

    const parts = line.split(',');
    const isLogPrefix = /^log$/i.test((parts[0] || '').trim());

    if (isLogPrefix) {
      if (parts.length < 4) {
        ignoredLines++;
        continue;
      }
      const x = parseStrictNumber(parts[2]);
      const y = parseStrictNumber(parts[3]);
      if (!Number.isFinite(x) || !Number.isFinite(y)) {
        ignoredLines++;
        continue;
      }
      const t = parseStrictNumber(parts[1]);
      const yaw = parseStrictNumber(parts[4]);
      const front = parseStrictNumber(parts[5]);
      points.push([x, y]);
      records.push({ t, x, y, yaw, front });
    } else {
      if (parts.length < 2) {
        ignoredLines++;
        continue;
      }
      const x = parseStrictNumber(parts[0]);
      const y = parseStrictNumber(parts[1]);
      if (!Number.isFinite(x) || !Number.isFinite(y)) {
        ignoredLines++;
        continue;
      }
      points.push([x, y]);
      records.push({ t: NaN, x, y, yaw: NaN, front: NaN });
    }
  }

  return {
    points,
    records,
    validLines: points.length,
    ignoredLines
  };
}

function pointToSegmentDist(px, py, ax, ay, bx, by) {
  const vx = bx - ax;
  const vy = by - ay;
  const lenSq = vx * vx + vy * vy;
  if (lenSq <= 1e-12) return Math.hypot(px - ax, py - ay);
  const t = Math.max(0, Math.min(1, ((px - ax) * vx + (py - ay) * vy) / lenSq));
  return Math.hypot(px - (ax + t * vx), py - (ay + t * vy));
}

export function computePathMetrics(actualPoints, plannedWaypoints) {
  if (!actualPoints || actualPoints.length === 0) {
    return null;
  }

  let actualLengthCm = 0;
  for (let i = 1; i < actualPoints.length; i++) {
    actualLengthCm += Math.hypot(
      actualPoints[i][0] - actualPoints[i - 1][0],
      actualPoints[i][1] - actualPoints[i - 1][1]
    );
  }

  if (!plannedWaypoints || plannedWaypoints.length < 2) {
    const goalPt = plannedWaypoints?.[0];
    const lastPt = actualPoints[actualPoints.length - 1];
    return {
      pointCount: actualPoints.length,
      actualLengthCm,
      meanCteCm: null,
      maxCteCm: null,
      rmseCm: null,
      goalErrorCm: goalPt ? Math.hypot(lastPt[0] - goalPt[0], lastPt[1] - goalPt[1]) : null
    };
  }

  let sumCte = 0;
  let sumSq = 0;
  let maxCte = 0;

  for (const [px, py] of actualPoints) {
    let best = Infinity;
    for (let s = 0; s < plannedWaypoints.length - 1; s++) {
      const d = pointToSegmentDist(
        px,
        py,
        plannedWaypoints[s][0],
        plannedWaypoints[s][1],
        plannedWaypoints[s + 1][0],
        plannedWaypoints[s + 1][1]
      );
      if (d < best) best = d;
    }
    sumCte += best;
    sumSq += best * best;
    if (best > maxCte) maxCte = best;
  }

  const lastPt = actualPoints[actualPoints.length - 1];
  const goalPt = plannedWaypoints[plannedWaypoints.length - 1];

  return {
    pointCount: actualPoints.length,
    actualLengthCm,
    meanCteCm: sumCte / actualPoints.length,
    maxCteCm: maxCte,
    rmseCm: Math.sqrt(sumSq / actualPoints.length),
    goalErrorCm: Math.hypot(lastPt[0] - goalPt[0], lastPt[1] - goalPt[1])
  };
}
