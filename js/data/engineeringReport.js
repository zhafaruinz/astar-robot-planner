import { ARENA_CM, DIRECTIONS, TRAJECTORY_ASSUMPTIONS } from '../core/constants.js';
import { getBoardById } from '../hardware/boardRegistry.js';
import { getComponentById } from '../hardware/componentRegistry.js';

/**
 * Selective 15-Section Engineering Report Generator (Phase 5).
 * Produces standalone HTML (downloadable) and Print-to-PDF documents.
 * Strictly classifies PLANNED, SIMULATED, MOCK, and PHYSICAL (NOT TESTED) data.
 */

export const REPORT_SECTIONS = [
  { id: 'project_info', label: '1. Informasi Proyek & Provenance', defaultSelected: true },
  { id: 'robot_config', label: '2. Konfigurasi Robot (Asumsi)', defaultSelected: true },
  { id: 'maze_repr', label: '3. Representasi Maze & Visualisasi', defaultSelected: true },
  { id: 'astar_method', label: '4. Metodologi A* Path Planning', defaultSelected: true },
  { id: 'path_results', label: '5. Hasil Pathfinding (Planned)', defaultSelected: true },
  { id: 'waypoint_analysis', label: '6. Analisis Waypoint & Heading', defaultSelected: true },
  { id: 'trajectory_plan', label: '7. Trajectory Planning', defaultSelected: true },
  { id: 'kinematics_calc', label: '8. Perhitungan Kinematika', defaultSelected: true },
  { id: 'sim_results', label: '9. Hasil Simulasi (Simulated)', defaultSelected: true },
  { id: 'hw_config', label: '10. Konfigurasi Hardware Multi-MCU', defaultSelected: true },
  { id: 'hw_compat', label: '11. Validasi Kompatibilitas MCU', defaultSelected: true },
  { id: 'fw_compile', label: '12. Status Kompilasi Firmware', defaultSelected: true },
  { id: 'sensor_telemetry', label: '13. Data Sensor & Telemetri', defaultSelected: true },
  { id: 'test_results', label: '14. Hasil Pengujian & Regresi', defaultSelected: true },
  { id: 'limitations', label: '15. Batasan & Asumsi Rekayasa', defaultSelected: true }
];

function esc(str) {
  return String(str ?? '')
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;');
}

function sourceBadge(kind) {
  const map = {
    planned: ['PLANNED DATA', '#0e7490'],
    simulated: ['SIMULATED DATA (NOT PHYSICAL)', '#4d7c0f'],
    mock: ['MOCK / OFFLINE DATA', '#b45309'],
    physical_untested: ['PHYSICAL HARDWARE: NOT TESTED', '#b91c1c']
  };
  const [label, bg] = map[kind] || ['PROVISIONAL', '#334155'];
  return `<span class="src-badge" style="background:${bg}">${label}</span>`;
}

export function generateEngineeringReportHtml({
  projectName = 'A* Robot Planner Project',
  selectedSections = REPORT_SECTIONS.map((s) => s.id),
  planResult,
  trajectory,
  simSnapshot,
  params,
  cell,
  N,
  start,
  goal,
  startHeading,
  hwConfig,
  hwValidation,
  parsedLog,
  logMetrics,
  logSource = 'manual_import',
  arenaImageDataUrl = null,
  chartImages = []
}) {
  const has = (id) => selectedSections.includes(id);
  const board = getBoardById(hwConfig?.boardId);
  const generatedAt = new Date().toISOString();
  const blocks = [];

  if (has('project_info')) {
    blocks.push(`
      <section>
        <h2>1. Informasi Proyek &amp; Klasifikasi Data</h2>
        <table>
          <tr><th>Nama Proyek</th><td>${esc(projectName)}</td></tr>
          <tr><th>Waktu Pembuatan</th><td>${esc(generatedAt)}</td></tr>
          <tr><th>Target MCU</th><td>${esc(board ? `${board.name} (${board.fqbn})` : hwConfig?.boardId)}</td></tr>
          <tr><th>Status Verifikasi Fisik</th><td>${sourceBadge('physical_untested')}</td></tr>
        </table>
      </section>`);
  }

  if (has('robot_config')) {
    blocks.push(`
      <section>
        <h2>2. Konfigurasi Robot ${sourceBadge('planned')}</h2>
        <p class="note">Seluruh nilai berikut adalah parameter simulasi provisional hingga diverifikasi pada robot fisik UAS.</p>
        <table>
          <tr><th>Dimensi Bodi (rw × rl)</th><td>${params.rw} × ${params.rl} cm (margin aman ${params.mg} cm)</td></tr>
          <tr><th>Roda &amp; Encoder</th><td>Radius r = ${params.rr} cm, Jarak roda L = ${params.LL} cm, Encoder = ${params.ppr} PPR</td></tr>
          <tr><th>Batas Gerak</th><td>Vmax = ${params.vm} cm/s, a = ${params.ac} cm/s², ωmax = ${params.wm} °/s, α = ${params.aw} °/s² (asumsi)</td></tr>
          <tr><th>Penalti Belokan A*</th><td>${params.tp} sel (90°), ${params.tp * 2} sel (180°)</td></tr>
        </table>
      </section>`);
  }

  if (has('maze_repr')) {
    blocks.push(`
      <section>
        <h2>3. Representasi Maze &amp; Visualisasi ${sourceBadge('planned')}</h2>
        <p>Arena berukuran <strong>${ARENA_CM} × ${ARENA_CM} cm</strong> dengan origin (0,0) di kiri bawah, resolusi grid <strong>${cell} cm (${N}×${N} sel)</strong>, Start (${start.x}, ${start.y}) arah ${DIRECTIONS[startHeading]}, Goal (${goal.x}, ${goal.y}).</p>
        ${arenaImageDataUrl ? `<figure><img src="${arenaImageDataUrl}" alt="Visualisasi Arena Maze dan Jalur A*" class="arena-img"><figcaption>Tangkapan kanvas arena 122×122 cm (C-Space, Jalur A*, dan Robot).</figcaption></figure>` : '<p class="note">Snapshot kanvas tidak disertakan pada ekspor headless.</p>'}
      </section>`);
  }

  if (has('astar_method')) {
    blocks.push(`
      <section>
        <h2>4. Metodologi A* Path Planning</h2>
        <p>Pencarian jalur menggunakan algoritma A* pada ruang keadaan 3D <code>(x, y, heading)</code> dengan 4 arah kardinal, heuristik jarak Manhattan <code>h(n) = |x - gx| + |y - gy|</code> (admissible untuk penalti belokan ≥ 0), inflasi rintangan C-Space berbasis circumradius <code>r = hypot(rw, rl)/2 + margin</code>, serta binary min-heap dengan <em>closed-set guard</em>.</p>
      </section>`);
  }

  if (has('path_results')) {
    blocks.push(`
      <section>
        <h2>5. Hasil Pathfinding ${sourceBadge('planned')}</h2>
        ${planResult ? `
        <table>
          <tr><th>Panjang Jalur</th><td>${planResult.len.toFixed(1)} cm (${planResult.cs.length - 1} sel)</td></tr>
          <tr><th>Jumlah Belokan</th><td>${planResult.turns} (Total rotasi: ${planResult.totalRotationDeg}°)</td></tr>
          <tr><th>Radius Aman C-Space</th><td>${planResult.r.toFixed(1)} cm</td></tr>
        </table>` : '<p>Tidak ada jalur valid ditemukan.</p>'}
      </section>`);
  }

  if (has('waypoint_analysis') && planResult) {
    const wpRows = planResult.waypointDetails.map((w) =>
      `<tr><td>${esc(w.index)}</td><td>(${w.x.toFixed(0)}, ${w.y.toFixed(0)})</td><td>${esc(w.headingName)} (${w.headingDeg}°)</td><td>${w.index === 'S' ? '—' : `${w.segmentDistCm.toFixed(0)} cm`}</td><td>${esc(w.turnDirection)} (${w.turnAngleDeg}°)</td></tr>`
    ).join('');
    blocks.push(`
      <section>
        <h2>6. Analisis Waypoint &amp; Heading ${sourceBadge('planned')}</h2>
        <table>
          <thead><tr><th>#</th><th>X, Y (cm)</th><th>Heading</th><th>Jarak</th><th>Δθ &amp; Arah Putaran</th></tr></thead>
          <tbody>${wpRows}</tbody>
        </table>
      </section>`);
  }

  if (has('trajectory_plan') && trajectory) {
    const segRows = trajectory.segments.map((s) =>
      `<tr><td>${s.id}</td><td>${esc(s.modeLabel)}</td><td>${esc(s.profileLabel)}</td><td>${s.mode === 'straight' ? `${s.distanceCm.toFixed(0)} cm` : `${s.angleDeg}°`}</td><td>${s.peakValue.toFixed(1)} ${esc(s.peakUnit)}</td><td>${s.duration.toFixed(2)} s</td></tr>`
    ).join('');
    blocks.push(`
      <section>
        <h2>7. Trajectory Planning ${sourceBadge('planned')}</h2>
        <p>Total waktu trajectory: <strong>${trajectory.summary.totalTimeSec.toFixed(2)} s</strong> | V maks aktual: <strong>${trajectory.summary.maxLinearVelCmS.toFixed(1)} cm/s</strong> | A maks aktual: <strong>${trajectory.summary.maxLinearAccCmS2.toFixed(0)} cm/s²</strong>.</p>
        <table>
          <thead><tr><th>#</th><th>Mode</th><th>Profil</th><th>Δs / Δθ</th><th>Puncak</th><th>Durasi</th></tr></thead>
          <tbody>${segRows || '<tr><td colspan="6">0 segmen (Start == Goal)</td></tr>'}</tbody>
        </table>
        ${chartImages.length > 0 ? `<div class="chart-grid">${chartImages.map((c) => `<figure><img src="${c.url}" alt="${esc(c.title)}"><figcaption>${esc(c.title)}</figcaption></figure>`).join('')}</div>` : ''}
      </section>`);
  }

  if (has('kinematics_calc') && planResult) {
    const k = planResult.kinematics;
    blocks.push(`
      <section>
        <h2>8. Perhitungan Kinematika Differential Drive ${sourceBadge('planned')}</h2>
        <table>
          <tr><th>Gerak Lurus (v = ${k.straight.vLinear} cm/s)</th><td>ω = ${k.straight.wRadPerSec.toFixed(2)} rad/s (${k.straight.rpm.toFixed(1)} RPM)</td></tr>
          <tr><th>Pivot Turn di Tempat (v = 0)</th><td>ωR = +${k.pivot.wR.toFixed(2)} rad/s, ωL = ${k.pivot.wL.toFixed(2)} rad/s</td></tr>
          <tr><th>Referensi Arc Turn (Mode Referensi Saja)</th><td>ωR = ${k.arc.wR.toFixed(2)}, ωL = ${k.arc.wL.toFixed(2)} rad/s (R = ${k.arc.turnRadiusCm.toFixed(1)} cm)</td></tr>
          <tr><th>Resolusi Encoder</th><td>${k.encoder.cmPerTick.toFixed(3)} cm/tick (${params.ppr} PPR)</td></tr>
        </table>
      </section>`);
  }

  if (has('sim_results')) {
    const s = simSnapshot?.state;
    const c = simSnapshot?.comparison;
    blocks.push(`
      <section>
        <h2>9. Hasil Simulasi Differential Drive ${sourceBadge('simulated')}</h2>
        <p class="note">Data berikut berasal dari simulasi kinematika fixed-timestep (dt = 0.01 s) di browser, BUKAN pengukuran robot fisik.</p>
        ${s && c ? `
        <table>
          <tr><th>Status Simulasi</th><td>${esc(s.status)} (${Math.round(s.progress * 100)}%)</td></tr>
          <tr><th>Waktu Simulasi / Rencana</th><td>${c.simulationDurationSec.toFixed(2)} s / ${c.plannedDurationSec.toFixed(2)} s</td></tr>
          <tr><th>Jarak Simulasi / Rencana</th><td>${c.simulatedDistanceCm.toFixed(2)} cm / ${c.plannedDistanceCm.toFixed(2)} cm</td></tr>
          <tr><th>Cross-Track Error (RMSE / Maks)</th><td>${c.rmseCrossTrackErrorCm.toFixed(3)} cm / ${c.maxCrossTrackErrorCm.toFixed(3)} cm</td></tr>
          <tr><th>Final Position Error ke Goal</th><td>${c.finalPositionErrorCm.toFixed(3)} cm</td></tr>
        </table>` : '<p>Simulasi belum dijalankan.</p>'}
      </section>`);
  }

  if (has('hw_config') && hwConfig) {
    const compRows = Object.entries(hwConfig.components || {}).map(([k, id]) => {
      const comp = getComponentById(id);
      return `<tr><th>${esc(k)}</th><td>${esc(comp ? comp.name : id)}</td></tr>`;
    }).join('');
    const pinRows = Object.entries(hwConfig.pins || {}).map(([role, pin]) =>
      `<tr><td>${esc(role)}</td><td><code>${esc(pin)}</code></td><td>${esc(hwConfig.pinProvenance?.[role] || 'assumption')}</td></tr>`
    ).join('');
    blocks.push(`
      <section>
        <h2>10. Konfigurasi Hardware Multi-MCU</h2>
        <table>
          <tr><th>MCU Family / Board</th><td>${esc(hwConfig.familyId)} / ${esc(board ? board.name : hwConfig.boardId)}</td></tr>
          <tr><th>FQBN</th><td><code>${esc(hwConfig.fqbn)}</code></td></tr>
          ${compRows}
        </table>
        <h3>Pemetaan Pin</h3>
        <table><thead><tr><th>Peran</th><th>Pin</th><th>Provenance</th></tr></thead><tbody>${pinRows}</tbody></table>
      </section>`);
  }

  if (has('hw_compat') && hwValidation) {
    const items = [
      ...hwValidation.blockers.map((b) => `<li class="err">[BLOCKED] ${esc(b.message)}</li>`),
      ...hwValidation.warnings.map((w) => `<li class="warn">[WARNING] ${esc(w.message)}</li>`),
      ...hwValidation.infos.map((i) => `<li>[INFO] ${esc(i.message)}</li>`)
    ].join('');
    blocks.push(`
      <section>
        <h2>11. Validasi Kompatibilitas MCU &amp; Komponen</h2>
        <p>Status Validator: <strong>${esc(hwValidation.status)}</strong></p>
        <ul>${items}</ul>
      </section>`);
  }

  if (has('fw_compile')) {
    blocks.push(`
      <section>
        <h2>12. Status Kompilasi Firmware</h2>
        <p>Kompilasi aktual diverifikasi melalui <code>arduino-cli</code> pada lingkungan lokal (lihat <code>PHASE4_VALIDATION_REPORT.md</code>): Arduino Nano ATmega328P PASS (10.950 B Flash / 35%, 560 B SRAM / 27%, 0 warning); ESP32 / S2 / S3 PASS; ESP32-C3 &amp; C6 memerlukan paket SDK RISC-V lokal.</p>
      </section>`);
  }

  if (has('sensor_telemetry')) {
    const badge = logSource === 'mock' ? sourceBadge('mock') : sourceBadge('physical_untested');
    blocks.push(`
      <section>
        <h2>13. Data Sensor &amp; Telemetri ${badge}</h2>
        <p>Sumber log: <strong>${esc(logSource)}</strong> | Titik valid: <strong>${parsedLog?.validLines || 0}</strong> | Baris diabaikan: <strong>${parsedLog?.ignoredLines || 0}</strong>.</p>
        ${logMetrics ? `<p>Jarak lintasan log: ${logMetrics.actualLengthCm.toFixed(1)} cm | RMSE: ${logMetrics.rmseCm !== null ? `${logMetrics.rmseCm.toFixed(2)} cm` : 'N/A'} | Galat Goal: ${logMetrics.goalErrorCm !== null ? `${logMetrics.goalErrorCm.toFixed(2)} cm` : 'N/A'}.</p>` : ''}
      </section>`);
  }

  if (has('test_results')) {
    blocks.push(`
      <section>
        <h2>14. Hasil Pengujian &amp; Regresi</h2>
        <ul>
          <li><strong>Software &amp; Matematis:</strong> Phase 1 Baseline Parity, Phase 2 Math (9/9), Phase 3 Simulation (10/10), Phase 4 Hardware/Protocol (12/12), dan Phase 5 Data/Reporting tervalidasi otomatis.</li>
          <li><strong>Hardware Fisik Robot UAS:</strong> ${sourceBadge('physical_untested')} — menunggu pengujian langsung pada rangkaian fisik.</li>
        </ul>
      </section>`);
  }

  if (has('limitations')) {
    blocks.push(`
      <section>
        <h2>15. Batasan &amp; Asumsi Rekayasa</h2>
        <ul>${TRAJECTORY_ASSUMPTIONS.map((a) => `<li>${esc(a)}</li>`).join('')}</ul>
      </section>`);
  }

  return `<!DOCTYPE html>
<html lang="id">
<head>
<meta charset="utf-8">
<title>Engineering Report — ${esc(projectName)}</title>
<style>
  @page { size: A4; margin: 14mm; }
  body { font-family: 'Segoe UI', system-ui, sans-serif; color: #0f172a; line-height: 1.5; max-width: 900px; margin: 0 auto; padding: 24px; background: #fff; }
  header { border-bottom: 2px solid #0f172a; padding-bottom: 12px; margin-bottom: 20px; }
  h1 { margin: 0 0 4px; font-size: 20px; }
  h2 { font-size: 15px; margin: 20px 0 8px; border-bottom: 1px solid #cbd5e1; padding-bottom: 4px; page-break-after: avoid; }
  h3 { font-size: 13px; margin: 12px 0 6px; }
  table { width: 100%; border-collapse: collapse; margin: 8px 0; font-size: 12px; }
  th, td { border: 1px solid #cbd5e1; padding: 6px 8px; text-align: left; }
  th { background: #f1f5f9; font-weight: 600; }
  code { font-family: 'Cascadia Code', ui-monospace, monospace; background: #f1f5f9; padding: 1px 4px; border-radius: 3px; font-size: 11px; }
  .src-badge { display: inline-block; color: #fff; font-size: 10px; font-weight: 700; padding: 2px 6px; border-radius: 3px; vertical-align: middle; margin-left: 6px; }
  .note { font-size: 12px; color: #475569; margin: 6px 0; }
  .err { color: #b91c1c; }
  .warn { color: #b45309; }
  .arena-img { max-width: 420px; width: 100%; border: 1px solid #cbd5e1; border-radius: 4px; display: block; margin: 8px auto; }
  .chart-grid { display: grid; grid-template-columns: repeat(2, 1fr); gap: 10px; margin-top: 10px; }
  .chart-grid img { width: 100%; border: 1px solid #cbd5e1; border-radius: 4px; }
  figure { margin: 8px 0; text-align: center; page-break-inside: avoid; }
  figcaption { font-size: 11px; color: #475569; margin-top: 4px; }
  @media print { body { padding: 0; } }
</style>
</head>
<body>
  <header>
    <h1>Laporan Rekayasa — ${esc(projectName)}</h1>
    <div class="note">A* Robot Planner Engineering Workbench • Dihasilkan pada ${esc(generatedAt)}</div>
  </header>
  ${blocks.join('\n')}
</body>
</html>`;
}

/**
 * Trigger native browser Print-to-PDF using a clean hidden iframe (zero popup blockers, zero external libraries).
 */
export function openPdfPrintReport(htmlContent) {
  const iframe = document.createElement('iframe');
  iframe.style.position = 'fixed';
  iframe.style.width = '0';
  iframe.style.height = '0';
  iframe.style.border = '0';
  iframe.setAttribute('aria-hidden', 'true');
  document.body.appendChild(iframe);

  const doc = iframe.contentWindow.document;
  doc.open();
  doc.write(htmlContent);
  doc.close();

  setTimeout(() => {
    try {
      iframe.contentWindow.focus();
      iframe.contentWindow.print();
    } finally {
      setTimeout(() => iframe.remove(), 1500);
    }
  }, 200);
}
