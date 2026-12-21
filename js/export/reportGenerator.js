import { ARENA_CM, DIRECTIONS } from '../core/constants.js';

export function generateTextReport({
  planResult,
  trajectory,
  params,
  start,
  goal,
  cell,
  N,
  startHeading,
  logMetrics
}) {
  if (!planResult) {
    return 'Belum ada jalur.';
  }

  const r = planResult;
  const k = r.kinematics;
  const out = [];

  out.push(
    'LAPORAN PATH PLANNING (A*)',
    `Arena ${ARENA_CM}x${ARENA_CM} cm | grid ${cell} cm (${N}x${N}) | origin (0,0) kiri bawah`,
    `Robot ${params.rw}x${params.rl} cm, margin ${params.mg} cm -> radius aman ${r.r.toFixed(1)} cm`,
    `Start (${start.x},${start.y}) arah ${DIRECTIONS[startHeading]} | Goal (${goal.x},${goal.y})`,
    `Penalti belokan: ${params.tp}`,
    '',
    `Panjang jalur        : ${r.len.toFixed(1)} cm (${r.cs.length - 1} sel)`,
    `Jumlah belokan       : ${r.turns}${r.ang[0] ? ` (+ putar awal ${r.ang[0]} deg)` : ''} | total rotasi ${r.totalRotationDeg} deg`,
    `Estimasi waktu (P1)  : ${r.time.toFixed(1)} s (Vmax ${params.vm} cm/s, a ${params.ac} cm/s2, w ${params.wm} deg/s)`,
    trajectory
      ? `Waktu trajectory (P2): ${trajectory.summary.totalTimeSec.toFixed(2)} s (profil trapesium/segitiga, alpha ${params.aw} deg/s2 [asumsi])`
      : `Waktu trajectory (P2): --`,
    `Kinematika lurus     : v = ${k.straight.vLinear} cm/s -> w roda = ${k.straight.wRadPerSec.toFixed(2)} rad/s (${k.straight.rpm.toFixed(1)} RPM)`,
    `Pivot turn (v=0)     : wR = +${k.pivot.wR.toFixed(2)} rad/s, wL = ${k.pivot.wL.toFixed(2)} rad/s (di tempat)`,
    `Referensi arc turn   : wR = [v+(L/2)w]/r = ${k.arc.wR.toFixed(2)}, wL = ${k.arc.wL.toFixed(2)} rad/s (R = ${k.arc.turnRadiusCm.toFixed(1)} cm, referensi saja)`,
    `Resolusi encoder     : ${k.encoder.cmPerTick.toFixed(3)} cm/tick (${params.ppr} PPR)`,
    '',
    'Waypoint:'
  );

  r.waypointDetails.forEach((wp) => {
    const segInfo = wp.index === 'S'
      ? ''
      : ` | segmen ${wp.segmentDistCm.toFixed(0)} cm | ${wp.turnDirection} (${wp.turnAngleDeg} deg)`;
    out.push(`${wp.index}. (${wp.x.toFixed(0)},${wp.y.toFixed(0)}) ${wp.headingName}${segInfo}`);
  });

  if (logMetrics) {
    out.push(
      '',
      'Validasi Log Serial:',
      `Titik valid          : ${logMetrics.pointCount} titik`,
      `Jarak aktual         : ${logMetrics.actualLengthCm.toFixed(1)} cm`
    );
    if (logMetrics.rmseCm !== null) {
      out.push(
        `Cross-track RMSE     : ${logMetrics.rmseCm.toFixed(2)} cm (maks ${logMetrics.maxCteCm.toFixed(2)} cm)`
      );
    }
    if (logMetrics.goalErrorCm !== null) {
      out.push(`Galat akhir ke Goal  : ${logMetrics.goalErrorCm.toFixed(2)} cm`);
    }
  }

  return out.join('\n');
}

export function downloadTextFile(filename, content) {
  const blob = new Blob([content], { type: 'text/plain;charset=utf-8' });
  const url = URL.createObjectURL(blob);
  const anchor = document.createElement('a');
  anchor.href = url;
  anchor.download = filename;
  document.body.appendChild(anchor);
  anchor.click();
  anchor.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
