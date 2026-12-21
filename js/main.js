import {
  ARENA_CM,
  DEFAULT_CELL_CM,
  DEFAULT_GOAL,
  DEFAULT_HEADING,
  DEFAULT_START,
  GOAL_PRESETS,
  PARAM_SCHEMA,
  getDefaultParams,
  validateParams
} from './core/constants.js';
import {
  clamp,
  computeBlockedGrid,
  computeSafetyRadius,
  countWallCells,
  createHistoryStack,
  createPresetWall,
  gridSizeForCell,
  resampleWallGrid,
  snapPoint
} from './core/grid.js';
import { buildSearchSnapshot, findPath } from './core/astar.js';
import { analyzeTrajectory } from './core/kinematics.js';
import { generateTrajectory } from './core/trajectory.js';
import { estimatePoseFromUltrasonic } from './sim/ultrasonicLocalizer.js';
import { estimateFrontWallCorrection } from './sim/frontWallLocalizer.js';
import { computePathMetrics, parseSerialLog } from './core/logParser.js';
import { downloadTextFile, generateTextReport } from './export/reportGenerator.js';
import { ArenaCanvasRenderer } from './ui/canvasRenderer.js';
import { EngineeringChartSuite } from './ui/chartRenderer.js';
import { HardwareWorkspaceController } from './ui/hardwareWorkspace.js';
import { ProjectWorkspaceController } from './ui/projectWorkspace.js';
import { AppShellController, showConfirmDialog } from './ui/appShell.js';
import { isWebSerialSupported } from './hardware/serialTransport.js';
import { getBoardById } from './hardware/boardRegistry.js';
import { DifferentialDriveSimulator } from './sim/simulationEngine.js';
import { renderSimulationUI } from './ui/simControls.js';
import {
  buildParameterForm,
  renderAnalysisPanel,
  renderLogSummary,
  renderValidationErrors,
  showToast
} from './ui/controls.js';

const $ = (id) => document.getElementById(id);

const state = {
  tool: 'w',
  cell: DEFAULT_CELL_CM,
  N: gridSizeForCell(DEFAULT_CELL_CM),
  wall: createPresetWall(DEFAULT_CELL_CM),
  blocked: null,
  start: { ...DEFAULT_START },
  goal: { ...DEFAULT_GOAL },
  startHeading: DEFAULT_HEADING,
  showSafety: true,
  rawParams: getDefaultParams(),
  params: getDefaultParams(),
  paramErrors: {},
  planResult: null,
  trajectory: null,
  liveNavState: '',
  liveWallCorrectionCandidate: null,
  liveCorrectionTurnKey: '',
  statusMsg: '',
  statusOk: true,
  parsedLog: { points: [], records: [], validLines: 0, ignoredLines: 0 },
  logMetrics: null,
  hoverCell: null,
  cursorCm: null,
  searchViz: {
    status: 'idle', // 'idle' | 'running' | 'paused' | 'complete'
    active: false,
    trace: [],
    stepCount: 0,
    speed: 10,
    closedCells: new Map(),
    openCells: new Map(),
    activeNode: null,
    openCount: 0,
    closedCount: 0,
    isComplete: false
  }
};

const history = createHistoryStack(30);
const simulator = new DifferentialDriveSimulator({ fixedDt: 0.01, speedMultiplier: 1 });
let playbackMode = 'viz'; // 'sim' | 'viz'
let appShell = null;
let renderer = null;
let wasdMiniRenderer = null;
let chartSuite = null;
let hwWorkspace = null;
let projectWorkspace = null;
let selectedCell = null;
let isPointerDown = false;
let lastPaintedKey = '';
let pendingPlanRaf = 0;
let vizAnimRaf = 0;
let simAnimRaf = 0;
let simLastFrameMs = 0;
let logDebounceTimer = 0;

function stopSimLoop() {
  if (simAnimRaf) {
    cancelAnimationFrame(simAnimRaf);
    simAnimRaf = 0;
  }
  simLastFrameMs = 0;
}

function getSimElements() {
  return {
    btnPlay: $('btn-sim-play'),
    btnPause: $('btn-sim-pause'),
    btnStep: $('btn-sim-step'),
    btnReset: $('btn-sim-reset'),
    timeReadout: $('sim-telemetry'),
    progressFill: $('sim-progress-fill'),
    poseBody: $('sim-pose-body'),
    collisionBox: $('sim-collision-box'),
    compareBody: $('sim-compare-body')
  };
}

function syncSimUI() {
  renderSimulationUI(getSimElements(), simulator.getSnapshot(), simulator.canRun());
}

function configureSimulator() {
  stopSimLoop();
  const s = hwWorkspace?.config?.sensors;
  simulator.configure({
    planResult: state.planResult,
    trajectory: state.trajectory,
    wall: state.wall,
    N: state.N,
    cell: state.cell,
    start: state.start,
    startHeading: state.startHeading,
    params: state.params,
    sensorAngles: s ? { leftDeg: s.ultrasonicLeftDeg, rightDeg: s.ultrasonicRightDeg } : null
  });
  syncSimUI();
}

function startSimLoop() {
  stopSimLoop();
  simLastFrameMs = performance.now();

  const tick = (now) => {
    const elapsedSec = Math.max(0, (now - simLastFrameMs) / 1000);
    simLastFrameMs = now;

    const snap = simulator.advanceWallClock(elapsedSec);
    syncSimUI();
    renderCanvasOnly();

    if (snap.state.status === 'running') {
      simAnimRaf = requestAnimationFrame(tick);
    } else {
      stopSimLoop();
      if (snap.state.status === 'collision' && snap.state.collision) {
        showToast($('toast-region'), {
          message: snap.state.collision.message,
          tone: 'error'
        });
      } else if (snap.state.status === 'goal_reached') {
        showToast($('toast-region'), {
          message: `Simulasi selesai: robot mencapai Goal dalam ${snap.state.t.toFixed(2)} s.`
        });
      }
    }
  };

  simAnimRaf = requestAnimationFrame(tick);
}

function handleSimPlay() {
  resetSearchViz(false);
  if (!simulator.play()) {
    showToast($('toast-region'), {
      message: 'Belum ada jalur valid untuk disimulasikan.',
      tone: 'warning'
    });
    return;
  }
  syncSimUI();
  renderCanvasOnly();
  if (simulator.state.status === 'running') {
    startSimLoop();
  }
}

function handleSimPauseResume() {
  if (simulator.state.status === 'running') {
    stopSimLoop();
    simulator.pause();
    syncSimUI();
  } else if (simulator.state.status === 'paused') {
    simulator.resume();
    syncSimUI();
    startSimLoop();
  }
}

function handleSimStep() {
  stopSimLoop();
  resetSearchViz(false);
  const snap = simulator.stepFixed(10); // 10 * 0.01s = 0.10s deterministic step
  syncSimUI();
  renderCanvasOnly();
  if (snap.state.status === 'collision' && snap.state.collision) {
    showToast($('toast-region'), {
      message: snap.state.collision.message,
      tone: 'error'
    });
  }
}

function handleSimReset() {
  stopSimLoop();
  simulator.reset();
  syncSimUI();
  renderCanvasOnly();
}

function selectPlaybackMode(mode) {
  playbackMode = mode;
  document.querySelectorAll('[data-playback-mode]').forEach((btn) => {
    btn.setAttribute('aria-pressed', btn.dataset.playbackMode === mode ? 'true' : 'false');
  });

  const isSim = mode === 'sim';
  $('sim-controls-group').hidden = !isSim;
  $('sim-telemetry').hidden = !isSim;
  $('sim-progress-track').hidden = !isSim;
  $('viz-controls-group').hidden = isSim;
  $('viz-telemetry').hidden = isSim;

  if (isSim) {
    resetSearchViz(true);
  } else {
    stopSimLoop();
    if (simulator.state.status === 'running') {
      simulator.pause();
      syncSimUI();
    }
  }
}

function stopSearchPlayback() {
  if (vizAnimRaf) {
    cancelAnimationFrame(vizAnimRaf);
    vizAnimRaf = 0;
  }
}

function resetSearchViz(shouldRender = false) {
  stopSearchPlayback();
  state.searchViz = {
    status: 'idle',
    active: false,
    trace: [],
    stepCount: 0,
    speed: state.searchViz.speed,
    closedCells: new Map(),
    openCells: new Map(),
    activeNode: null,
    openCount: 0,
    closedCount: 0,
    isComplete: false
  };
  updateVizControlsUI();
  if (shouldRender) renderCanvasOnly();
}

function ensureSearchTraceReady() {
  if (state.searchViz.trace.length > 0 && state.searchViz.active) {
    return true;
  }
  const validation = validateParams(state.rawParams);
  if (!validation.valid) {
    showToast($('toast-region'), {
      message: 'Perbaiki parameter robot yang tidak valid sebelum memulai visualisasi A*.',
      tone: 'error'
    });
    return false;
  }

  const traced = findPath({
    N: state.N,
    cell: state.cell,
    blocked: state.blocked,
    start: state.start,
    goal: state.goal,
    startHeading: state.startHeading,
    turnPenalty: state.params.tp,
    recordTrace: true
  });

  if (!traced.trace || traced.trace.length === 0) {
    showToast($('toast-region'), {
      message: traced.message || 'Tidak ada node yang dapat dieksplorasi (Start/Goal di zona terlarang).',
      tone: 'warning'
    });
    return false;
  }

  state.searchViz.trace = traced.trace;
  state.searchViz.active = true;
  state.searchViz.stepCount = 0;
  return true;
}

function applySearchStep(nextStepCount) {
  const snap = buildSearchSnapshot(state.searchViz.trace, nextStepCount, state.N);
  state.searchViz.stepCount = snap.stepCount;
  state.searchViz.closedCells = snap.closedCells;
  state.searchViz.openCells = snap.openCells;
  state.searchViz.activeNode = snap.activeNode;
  state.searchViz.openCount = snap.openCount;
  state.searchViz.closedCount = snap.closedCount;
  state.searchViz.isComplete = snap.isComplete;

  if (snap.isComplete) {
    stopSearchPlayback();
    state.searchViz.status = 'complete';
  }

  updateVizControlsUI();
  renderCanvasOnly();
}

function startSearchViz() {
  if (!ensureSearchTraceReady()) return;
  if (state.searchViz.isComplete) {
    state.searchViz.stepCount = 0;
    state.searchViz.isComplete = false;
  }
  state.searchViz.status = 'running';
  updateVizControlsUI();

  const tick = () => {
    if (state.searchViz.status !== 'running') return;
    const next = Math.min(
      state.searchViz.trace.length,
      state.searchViz.stepCount + state.searchViz.speed
    );
    applySearchStep(next);
    if (!state.searchViz.isComplete && state.searchViz.status === 'running') {
      vizAnimRaf = requestAnimationFrame(tick);
    }
  };

  stopSearchPlayback();
  vizAnimRaf = requestAnimationFrame(tick);
}

function togglePauseResumeViz() {
  if (state.searchViz.status === 'running') {
    stopSearchPlayback();
    state.searchViz.status = 'paused';
    updateVizControlsUI();
  } else if (state.searchViz.status === 'paused') {
    startSearchViz();
  }
}

function stepSearchVizOnce() {
  stopSearchPlayback();
  if (!ensureSearchTraceReady()) return;
  if (state.searchViz.isComplete) return;
  state.searchViz.status = 'paused';
  applySearchStep(state.searchViz.stepCount + 1);
}

function updateVizControlsUI() {
  const viz = state.searchViz;
  const btnStart = $('btn-viz-start');
  const btnPause = $('btn-viz-pause');
  const btnStep = $('btn-viz-step');
  const btnReset = $('btn-viz-reset');
  const telemetry = $('viz-telemetry');

  if (!btnStart) return;

  btnStart.disabled = viz.status === 'running';
  btnPause.disabled = viz.status !== 'running' && viz.status !== 'paused';
  btnPause.textContent = viz.status === 'paused' ? 'Lanjut' : 'Jeda';
  btnStep.disabled = viz.status === 'running' || viz.status === 'complete';
  btnReset.disabled = !viz.active;

  if (!viz.active) {
    telemetry.innerHTML = 'A*: <strong>Siap</strong>';
    return;
  }

  const node = viz.activeNode;
  const gText = node ? node.g.toFixed(1) : '--';
  const hText = node ? node.h.toFixed(1) : '--';
  const fText = node ? node.f.toFixed(1) : '--';
  const coordText = node
    ? `(${((node.x + 0.5) * state.cell).toFixed(0)},${((node.y + 0.5) * state.cell).toFixed(0)})`
    : '--';

  telemetry.innerHTML =
    `Langkah <strong>${viz.stepCount}/${viz.trace.length}</strong> • ` +
    `Open <strong>${viz.openCount}</strong> • Closed <strong>${viz.closedCount}</strong> • ` +
    `Node ${coordText}: g=<strong>${gText}</strong> h=<strong>${hText}</strong> f=<strong>${fText}</strong>`;
}

function updateCursorHud(xCm, yCm, cellCoord) {
  const el = $('cursor-readout');
  if (!cellCoord) {
    el.textContent = 'Kursor: --';
    return;
  }

  let text = `Kursor: (${xCm.toFixed(0)}, ${yCm.toFixed(0)}) cm`;
  if (state.searchViz.active) {
    const idx = cellCoord.j * state.N + cellCoord.i;
    const node = state.searchViz.closedCells.get(idx) || state.searchViz.openCells.get(idx);
    if (node) {
      const setLabel = state.searchViz.closedCells.has(idx) ? 'Closed' : 'Open';
      text += ` | ${setLabel} g=${node.g.toFixed(1)} h=${node.h.toFixed(1)} f=${node.f.toFixed(1)}`;
    }
  }
  el.textContent = text;
}

function pushUndoSnapshot() {
  history.push({
    cell: state.cell,
    N: state.N,
    wall: state.wall,
    st: state.start,
    gl: state.goal,
    startHeading: state.startHeading
  });
  updateUndoButton();
}

function updateUndoButton() {
  const undoBtn = $('btn-undo');
  if (undoBtn) {
    undoBtn.disabled = !history.canUndo();
  }
}

function restoreUndo() {
  const snap = history.pop();
  if (!snap) return;

  state.cell = snap.cell;
  state.N = snap.N;
  state.wall = snap.wall;
  state.start = snap.st;
  state.goal = snap.gl;
  state.startHeading = snap.startHeading;

  $('grid-res').value = String(state.cell);
  $('start-heading').value = String(state.startHeading);
  updateUndoButton();
  recomputeAndRender();
}

function runPlanning() {
  resetSearchViz(false);

  const validation = validateParams(state.rawParams);
  state.params = validation.params;
  state.paramErrors = validation.errors;
  renderValidationErrors(state.paramErrors);

  state.start = snapPoint(state.start, state.cell, state.N);
  state.goal = snapPoint(state.goal, state.cell, state.N);

  const safetyRadius = computeSafetyRadius(state.params.rw, state.params.rl, state.params.mg);
  state.blocked = computeBlockedGrid(state.wall, state.N, state.cell, safetyRadius);

  if (!validation.valid) {
    state.planResult = null;
    state.trajectory = null;
    state.statusOk = false;
    state.statusMsg = 'Periksa parameter robot yang tidak valid.';
  } else {
    const search = findPath({
      N: state.N,
      cell: state.cell,
      blocked: state.blocked,
      start: state.start,
      goal: state.goal,
      startHeading: state.startHeading,
      turnPenalty: state.params.tp,
      recordTrace: false
    });

    if (!search.ok) {
      state.planResult = null;
      state.trajectory = null;
      state.statusOk = false;
      state.statusMsg = search.message;
    } else {
      state.planResult = analyzeTrajectory(
        search.cells,
        state.cell,
        state.startHeading,
        state.params
      );
      state.trajectory = generateTrajectory(state.planResult, state.params);
      state.statusOk = true;
      state.statusMsg = `Jalur ditemukan: ${state.planResult.len.toFixed(0)} cm, ${state.planResult.turns} belokan`;
    }
  }

  state.logMetrics = computePathMetrics(
    state.parsedLog.points,
    state.planResult ? state.planResult.wp : null
  );

  configureSimulator();
}

function renderCanvasOnly() {
  const payload = {
    cell: state.cell,
    N: state.N,
    wall: state.wall,
    blocked: state.blocked,
    showSafety: state.showSafety,
    planResult: state.planResult,
    actualPoints: (state.liveTrail && state.liveTrail.length > 0) ? state.liveTrail : state.parsedLog.points,
    start: state.start,
    goal: state.goal,
    startHeading: state.startHeading,
    params: state.params,
    hoverCell: state.hoverCell,
    searchViz: state.searchViz,
    simState: playbackMode === 'sim' ? simulator.state : null,
    simUltrasonic: playbackMode === 'sim' ? simulator.getUltrasonicSnapshot() : null,
    liveHardwarePose: state.liveHardwarePose || null,
    localizedPose: state.localizedPose || null
  };
  if (renderer) renderer.render(payload);
  if (wasdMiniRenderer) {
    const miniEl = $('wasd-live-map-canvas');
    if (miniEl && miniEl.offsetParent !== null) {
      wasdMiniRenderer.render({ ...payload, hoverCell: null });
    }
  }
}

function renderUI() {
  const badge = $('status-badge');
  const statusText = $('status-text');
  badge.dataset.state = state.statusOk ? 'ok' : 'error';
  statusText.textContent = state.statusMsg;

  $('grid-meta').textContent = `Grid ${state.cell} cm (${state.N}×${state.N})`;

  renderAnalysisPanel(
    {
      kpiLength: $('kpi-length'),
      kpiTime: $('kpi-time'),
      kpiMaxVel: $('kpi-max-vel'),
      kpiMaxAcc: $('kpi-max-acc'),
      kpiTurns: $('kpi-turns'),
      kpiRotation: $('kpi-rotation'),
      kinematicsBody: $('kinematics-body'),
      waypointBody: $('waypoint-body'),
      segmentBody: $('segment-body')
    },
    state.planResult,
    state.trajectory,
    state.params
  );

  renderLogSummary($('log-summary'), state.parsedLog, state.logMetrics);

  $('report-output').textContent = generateTextReport({
    planResult: state.planResult,
    trajectory: state.trajectory,
    params: state.params,
    start: state.start,
    goal: state.goal,
    cell: state.cell,
    N: state.N,
    startHeading: state.startHeading,
    logMetrics: state.logMetrics
  });

  if (chartSuite) {
    chartSuite.renderAll(state.trajectory);
  }

  if (hwWorkspace) {
    hwWorkspace.refresh();
  }

  if (projectWorkspace) {
    projectWorkspace.renderDashboardAndList();
  }

  renderPlannerQuickSummary();
  renderOverviewWorkspace();
  syncUtilityMirrors();
  renderCanvasOnly();
}

function renderPlannerQuickSummary() {
  const el = $('planner-quick-summary');
  if (!el) return;
  const p = state.planResult;
  const t = state.trajectory?.summary;
  const cellInfo = selectedCell
    ? `(${selectedCell.i}, ${selectedCell.j}) · ${state.wall[selectedCell.j * state.N + selectedCell.i] ? 'Dinding' : (state.blocked?.[selectedCell.j * state.N + selectedCell.i] ? 'Zona C-Space' : 'Bebas')}`
    : 'Klik sel di kanvas';

  el.innerHTML = `
    <tr><th>Jalur A* / Belokan</th><td>${p ? `${p.len.toFixed(1)} cm · ${p.turns} belokan` : 'Tidak tersedia'}</td></tr>
    <tr><th>Estimasi Waktu</th><td>${t ? `${t.totalTimeSec.toFixed(2)} s (${state.trajectory.segments.length} segmen)` : '--'}</td></tr>
    <tr><th>Start → Goal</th><td>(${state.start.x.toFixed(0)}, ${state.start.y.toFixed(0)}) → (${state.goal.x.toFixed(0)}, ${state.goal.y.toFixed(0)}) cm</td></tr>
    <tr><th>Sel Terakhir Diedit</th><td>${cellInfo}</td></tr>
  `;
}

function renderOverviewWorkspace() {
  const p = state.planResult;
  const t = state.trajectory?.summary;
  const sim = simulator.getSnapshot();
  const hwVal = hwWorkspace?.lastValidation;
  const board = hwWorkspace ? getBoardById(hwWorkspace.config.boardId) : null;

  const setText = (id, val) => {
    const el = $(id);
    if (el) el.textContent = val;
  };

  setText('ov-path-len', p ? `${p.len.toFixed(1)} cm` : '--');
  setText('ov-path-sub', p ? `${p.turns} belokan · ${p.cs.length - 1} sel (${state.cell} cm)` : state.statusMsg);
  setText('ov-traj-time', t ? `${t.totalTimeSec.toFixed(2)} s` : '--');
  setText('ov-traj-sub', t ? `Vmax ${t.maxLinearVelCmS.toFixed(1)} cm/s · Amax ${t.maxLinearAccCmS2.toFixed(0)} cm/s²` : 'Belum ada profil gerak');

  const simStatusMap = {
    idle: 'Siap',
    running: 'Berjalan',
    paused: 'Dijeda',
    goal_reached: 'Goal Tercapai',
    collision: 'Tabrakan'
  };
  setText('ov-sim-status', simStatusMap[sim.state.status] || sim.state.status);
  setText(
    'ov-sim-sub',
    sim.comparison
      ? `CTE RMSE ${sim.comparison.rmseCrossTrackErrorCm.toFixed(3)} cm · t=${sim.state.t.toFixed(2)} s`
      : 'Belum dijalankan (asumsi)'
  );

  setText('ov-hw-status', hwVal ? hwVal.status : '--');
  setText(
    'ov-hw-sub',
    `${board ? board.mcu : 'N/A'} · ${hwWorkspace?.connectionState.connected ? hwWorkspace.connectionState.mode.toUpperCase() : 'Offline'} · Physical: NOT TESTED`
  );

  const projName = ($('proj-name-input')?.value || 'Maze Panduan Default').trim();
  const dirtyLabel = projectWorkspace?.isDirty ? 'Perubahan belum disimpan' : 'Tersimpan / Sinkron';
  setText('ov-project-meta', `Aktif: ${projName} (${dirtyLabel})`);

  const robotBody = $('ov-robot-summary-body');
  if (robotBody) {
    robotBody.innerHTML = `
      <tr><th>Dimensi Robot (W × L)</th><td>${state.params.rw} × ${state.params.rl} cm (margin ${state.params.mg} cm)</td></tr>
      <tr><th>Roda &amp; Jarak Roda (r / L)</th><td>r = ${state.params.rr} cm · L = ${state.params.LL} cm · ${state.params.ppr} PPR</td></tr>
      <tr><th>Batas Gerak Linear</th><td>v_max = ${state.params.vm} cm/s · a = ${state.params.ac} cm/s²</td></tr>
      <tr><th>Batas Gerak Sudut</th><td>ω_max = ${state.params.wm}°/s · α = ${state.params.aw}°/s²</td></tr>
    `;
  }

  const hwBody = $('ov-hw-summary-body');
  if (hwBody && hwWorkspace) {
    hwBody.innerHTML = `
      <tr><th>Target Board &amp; MCU</th><td>${board ? `${board.name} (${board.mcu})` : 'Belum dipilih'}</td></tr>
      <tr><th>Status Validasi 11-Titik</th><td>${hwVal ? `${hwVal.status} (${hwVal.blockers.length} blocker, ${hwVal.warnings.length} warning)` : '--'}</td></tr>
      <tr><th>Koneksi Serial</th><td>${hwWorkspace.connectionState.connected ? `${hwWorkspace.connectionState.mode} @ ${hwWorkspace.connectionState.baudRate} bps` : 'Disconnected (Offline)'}</td></tr>
      <tr><th>Verifikasi Hardware Fisik</th><td>NOT TESTED (Simulasi &amp; Kompilasi CLI saja)</td></tr>
    `;
  }

  const recentBox = $('ov-recent-projects');
  if (recentBox && projectWorkspace) {
    const items = projectWorkspace.savedProjects.slice(0, 4);
    if (items.length === 0) {
      recentBox.innerHTML = `
        <div class="empty-state">
          <span class="empty-state-title">Belum ada proyek tersimpan di IndexedDB</span>
          <p class="empty-state-desc">Simpan skenario arena dan konfigurasi hardware saat ini agar dapat dibandingkan atau diekspor sebagai JSON.</p>
          <button type="button" class="btn btn-primary btn-sm" id="btn-ov-quick-save">Simpan Proyek Saat Ini</button>
        </div>
      `;
      $('btn-ov-quick-save')?.addEventListener('click', () => projectWorkspace.saveActiveProject());
    } else {
      recentBox.innerHTML = `
        <div class="table-scroll">
          <table class="data-table">
            <thead><tr><th>Skenario</th><th>Jarak</th><th>Waktu</th><th>Aksi</th></tr></thead>
            <tbody>
              ${items.map((proj) => `
                <tr>
                  <td><strong>${proj.name}</strong></td>
                  <td class="mono">${proj.metrics?.pathLengthCm != null ? `${proj.metrics.pathLengthCm.toFixed(0)} cm` : '--'}</td>
                  <td class="mono">${proj.metrics?.estimatedTrajectoryTimeSec != null ? `${proj.metrics.estimatedTrajectoryTimeSec.toFixed(1)} s` : '--'}</td>
                  <td><button type="button" class="btn btn-sm" data-ov-load="${proj.id}">Muat</button></td>
                </tr>
              `).join('')}
            </tbody>
          </table>
        </div>
      `;
      recentBox.querySelectorAll('[data-ov-load]').forEach((btn) => {
        btn.addEventListener('click', () => projectWorkspace.loadProjectById(btn.dataset.ovLoad));
      });
    }
  }
}

function syncUtilityMirrors() {
  if (!appShell || !hwWorkspace) return;
  const val = hwWorkspace.lastValidation;
  const valLines = val
    ? [
        `Validation Status: ${val.status} | Board: ${hwWorkspace.config.boardId}`,
        ...val.blockers.map((b) => `[BLOCKED] ${b.message}`),
        ...val.warnings.map((w) => `[WARNING] ${w.message}`),
        ...val.infos.map((i) => `[INFO] ${i.message}`)
      ].join('\n')
    : 'Belum ada hasil validasi hardware.';

  const serialText = hwWorkspace.consoleLines.length > 0
    ? hwWorkspace.consoleLines.join('\n')
    : 'Console siap (Offline). Hubungkan melalui Live Control.';

  appShell.updateUtilityMirrors({ validationText: valLines, serialText });
}

function updateStudioStaleIndicator() {
  if (!appShell) return;
  if (!state.statusOk) {
    appShell.setStudioStale(true, state.statusMsg || 'Jalur tidak valid — periksa arena/parameter');
    return;
  }
  appShell.setStudioStale(false);
}

function recomputeAndRender() {
  runPlanning();
  renderUI();
  updateStudioStaleIndicator();
}

function schedulePlanAndRender() {
  if (pendingPlanRaf) return;
  pendingPlanRaf = requestAnimationFrame(() => {
    pendingPlanRaf = 0;
    recomputeAndRender();
  });
}

function selectTool(toolId) {
  state.tool = toolId;
  document.querySelectorAll('[data-tool]').forEach((btn) => {
    btn.setAttribute('aria-pressed', btn.dataset.tool === toolId ? 'true' : 'false');
  });
}

function applyToolAtArenaPoint(pt, force = false, immediate = false) {
  const i = Math.floor(pt.x / state.cell);
  const j = Math.floor(pt.y / state.cell);
  if (i < 0 || j < 0 || i >= state.N || j >= state.N) return;

  const key = `${state.tool}:${i}:${j}`;
  if (!force && key === lastPaintedKey) return;
  lastPaintedKey = key;

  state.hoverCell = { i, j };
  selectedCell = { i, j };
  state.cursorCm = { x: (i + 0.5) * state.cell, y: (j + 0.5) * state.cell };
  updateCursorHud(state.cursorCm.x, state.cursorCm.y, state.hoverCell);
  projectWorkspace?.markDirty();

  if (state.tool === 's') {
    state.start = { x: pt.x, y: pt.y };
  } else if (state.tool === 'g') {
    state.goal = { x: pt.x, y: pt.y };
  } else if (state.tool === 'w') {
    state.wall[j * state.N + i] = 1;
  } else if (state.tool === 'e') {
    state.wall[j * state.N + i] = 0;
  }

  if (immediate) {
    recomputeAndRender();
  } else {
    schedulePlanAndRender();
  }
}

function initPointerControls(canvas) {
  canvas.addEventListener('pointerdown', (e) => {
    if (e.button !== 0 && e.pointerType === 'mouse') return;
    const pt = renderer.screenToArena(e.clientX, e.clientY);
    if (!pt.inBounds) return;

    pushUndoSnapshot();
    isPointerDown = true;
    lastPaintedKey = '';
    try {
      canvas.setPointerCapture(e.pointerId);
    } catch {
      // Ignore if pointer capture is unavailable in synthetic tests
    }
    applyToolAtArenaPoint(pt, true, true);
  });

  canvas.addEventListener('pointermove', (e) => {
    const pt = renderer.screenToArena(e.clientX, e.clientY);
    if (pt.inBounds) {
      const i = clamp(Math.floor(pt.x / state.cell), 0, state.N - 1);
      const j = clamp(Math.floor(pt.y / state.cell), 0, state.N - 1);
      state.hoverCell = { i, j };
      updateCursorHud(clamp(pt.x, 0, ARENA_CM), clamp(pt.y, 0, ARENA_CM), state.hoverCell);
    } else {
      state.hoverCell = null;
      updateCursorHud(0, 0, null);
    }

    if (isPointerDown && (state.tool === 'w' || state.tool === 'e') && pt.inBounds) {
      applyToolAtArenaPoint(pt, false, false);
    } else {
      renderCanvasOnly();
    }
  });

  const stopDrag = (e) => {
    if (!isPointerDown) return;
    isPointerDown = false;
    lastPaintedKey = '';
    try {
      if (canvas.hasPointerCapture(e.pointerId)) {
        canvas.releasePointerCapture(e.pointerId);
      }
    } catch {
      // Safe fallback
    }
  };

  canvas.addEventListener('pointerup', stopDrag);
  canvas.addEventListener('pointercancel', stopDrag);
  canvas.addEventListener('lostpointercapture', () => {
    isPointerDown = false;
    lastPaintedKey = '';
  });
  window.addEventListener('blur', () => {
    isPointerDown = false;
    lastPaintedKey = '';
  });
  canvas.addEventListener('pointerleave', () => {
    if (!isPointerDown) {
      state.hoverCell = null;
      updateCursorHud(0, 0, null);
      renderCanvasOnly();
    }
  });

  canvas.addEventListener('keydown', (e) => {
    const cur = state.hoverCell || {
      i: Math.floor(state.start.x / state.cell),
      j: Math.floor(state.start.y / state.cell)
    };
    let nextI = cur.i;
    let nextJ = cur.j;

    if (e.key === 'ArrowRight') nextI++;
    else if (e.key === 'ArrowLeft') nextI--;
    else if (e.key === 'ArrowUp') nextJ++;
    else if (e.key === 'ArrowDown') nextJ--;
    else if (e.key === ' ' || e.key === 'Enter') {
      e.preventDefault();
      pushUndoSnapshot();
      applyToolAtArenaPoint(
        { x: (cur.i + 0.5) * state.cell, y: (cur.j + 0.5) * state.cell },
        true,
        true
      );
      return;
    } else {
      return;
    }

    e.preventDefault();
    state.hoverCell = {
      i: clamp(nextI, 0, state.N - 1),
      j: clamp(nextJ, 0, state.N - 1)
    };
    const x = (state.hoverCell.i + 0.5) * state.cell;
    const y = (state.hoverCell.j + 0.5) * state.cell;
    updateCursorHud(x, y, state.hoverCell);
    renderCanvasOnly();
  });
}

function bindEvents() {
  document.querySelectorAll('[data-tool]').forEach((btn) => {
    btn.addEventListener('click', () => selectTool(btn.dataset.tool));
  });

  // Topbar quick save
  $('btn-topbar-save')?.addEventListener('click', () => {
    projectWorkspace?.saveActiveProject();
  });

  // Settings workspace functional bindings
  $('set-grid-res')?.addEventListener('change', (e) => {
    $('grid-res').value = e.target.value;
    $('grid-res').dispatchEvent(new Event('change'));
  });

  $('set-show-safety')?.addEventListener('change', (e) => {
    $('show-safety').checked = e.target.checked;
    $('show-safety').dispatchEvent(new Event('change'));
  });

  $('set-default-baud')?.addEventListener('change', (e) => {
    $('hw-baud').value = e.target.value;
    hwWorkspace?.serialClient.setBaudRate(Number(e.target.value) || 115200);
    appShell?.logActivity(`Default baud rate diubah ke ${e.target.value} bps.`);
    showToast($('toast-region'), { message: `Baud rate diatur ke ${e.target.value} bps.` });
  });

  $('btn-reset-baseline-params')?.addEventListener('click', async () => {
    const ok = await showConfirmDialog({
      title: 'Reset Parameter Robot ke Baseline?',
      message: 'Seluruh 11 parameter kinematika dan dimensi robot akan dikembalikan ke nilai asumsi baseline default.',
      confirmLabel: 'Reset Parameter',
      danger: true
    });
    if (!ok) return;
    const defaults = getDefaultParams();
    state.rawParams = { ...defaults };
    for (const [k, v] of Object.entries(defaults)) {
      const inp = $(`param-${k}`);
      if (inp) inp.value = String(v);
    }
    projectWorkspace?.markDirty();
    appShell?.logActivity('Parameter robot dikembalikan ke nilai baseline.');
    recomputeAndRender();
    showToast($('toast-region'), { message: 'Parameter robot dikembalikan ke baseline default.' });
  });

  // Playback mode switch (Robot Simulation vs A* Search Visualization)
  document.querySelectorAll('[data-playback-mode]').forEach((btn) => {
    btn.addEventListener('click', () => selectPlaybackMode(btn.dataset.playbackMode));
  });

  // Differential Drive Robot Simulation controls
  $('btn-sim-play').addEventListener('click', handleSimPlay);
  $('btn-sim-pause').addEventListener('click', handleSimPauseResume);
  $('btn-sim-step').addEventListener('click', handleSimStep);
  $('btn-sim-reset').addEventListener('click', handleSimReset);
  $('sim-speed').addEventListener('change', (e) => {
    simulator.setSpeed(Number(e.target.value) || 1);
  });

  // A* Search Visualization controls
  $('btn-viz-start').addEventListener('click', startSearchViz);
  $('btn-viz-pause').addEventListener('click', togglePauseResumeViz);
  $('btn-viz-step').addEventListener('click', stepSearchVizOnce);
  $('btn-viz-reset').addEventListener('click', () => resetSearchViz(true));
  $('viz-speed').addEventListener('change', (e) => {
    state.searchViz.speed = Math.max(1, Number(e.target.value) || 10);
  });

  // Goal presets & map actions
  $('btn-goal1').addEventListener('click', () => {
    pushUndoSnapshot();
    state.goal = { ...GOAL_PRESETS.g1 };
    recomputeAndRender();
  });

  $('btn-goal2').addEventListener('click', () => {
    pushUndoSnapshot();
    state.goal = { ...GOAL_PRESETS.g2 };
    recomputeAndRender();
  });

  $('btn-preset-maze').addEventListener('click', () => {
    pushUndoSnapshot();
    state.wall = createPresetWall(state.cell);
    state.start = { ...DEFAULT_START };
    state.goal = { ...DEFAULT_GOAL };
    recomputeAndRender();
    showToast($('toast-region'), {
      message: 'Maze panduan dipulihkan.',
      actionLabel: 'Urungkan',
      onAction: restoreUndo
    });
  });

  $('btn-clear-maze').addEventListener('click', () => {
    if (countWallCells(state.wall) === 0) return;
    pushUndoSnapshot();
    state.wall.fill(0);
    recomputeAndRender();
    showToast($('toast-region'), {
      message: 'Seluruh dinding arena dikosongkan.',
      tone: 'warning',
      actionLabel: 'Urungkan',
      onAction: restoreUndo
    });
  });

  $('btn-undo').addEventListener('click', restoreUndo);

  $('grid-res').addEventListener('change', (e) => {
    const newCell = Number(e.target.value);
    if (!Number.isFinite(newCell) || newCell === state.cell) return;

    pushUndoSnapshot();
    state.wall = resampleWallGrid(state.wall, state.cell, state.N, newCell);
    state.cell = newCell;
    state.N = gridSizeForCell(newCell);
    if ($('set-grid-res')) $('set-grid-res').value = String(newCell);
    projectWorkspace?.markDirty();
    appShell?.logActivity(`Resolusi grid diubah ke ${newCell} cm (${state.N}×${state.N}).`);
    recomputeAndRender();
  });

  $('start-heading').addEventListener('change', (e) => {
    state.startHeading = Number(e.target.value);
    projectWorkspace?.markDirty();
    recomputeAndRender();
  });

  $('show-safety').addEventListener('change', (e) => {
    state.showSafety = e.target.checked;
    if ($('set-show-safety')) $('set-show-safety').checked = state.showSafety;
    renderCanvasOnly();
  });

  $('serial-log').addEventListener('input', (e) => {
    const val = e.target.value;
    clearTimeout(logDebounceTimer);
    logDebounceTimer = setTimeout(() => {
      state.parsedLog = parseSerialLog(val);
      state.logMetrics = computePathMetrics(
        state.parsedLog.points,
        state.planResult ? state.planResult.wp : null
      );
      renderUI();
    }, 90);
  });

  $('btn-export-report').addEventListener('click', () => {
    const content = generateTextReport({
      planResult: state.planResult,
      trajectory: state.trajectory,
      params: state.params,
      start: state.start,
      goal: state.goal,
      cell: state.cell,
      N: state.N,
      startHeading: state.startHeading,
      logMetrics: state.logMetrics
    });
    downloadTextFile('laporan_astar.txt', content);
    showToast($('toast-region'), {
      message: 'Laporan laporan_astar.txt berhasil diunduh.'
    });
  });

  document.addEventListener('keydown', (e) => {
    const tag = document.activeElement?.tagName;
    const isTyping = tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT';

    if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 's') {
      e.preventDefault();
      projectWorkspace?.saveActiveProject();
      return;
    }

    if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'z' && !isTyping) {
      e.preventDefault();
      restoreUndo();
      return;
    }

    if (isTyping || e.ctrlKey || e.metaKey || e.altKey) return;

    if (appShell?.activeWorkspace === 'planner') {
      if (e.key === '1') selectTool('w');
      else if (e.key === '2') selectTool('e');
      else if (e.key === '3') selectTool('s');
      else if (e.key === '4') selectTool('g');
    }
  });
}

function exposeTestStateHook() {
  window.__PLANNER_DIAGNOSTICS__ = () => ({
    workspace: appShell ? appShell.activeWorkspace : 'planner',
    cell: state.cell,
    N: state.N,
    wallCount: countWallCells(state.wall),
    start: { ...state.start },
    goal: { ...state.goal },
    startHeading: state.startHeading,
    params: { ...state.params },
    paramErrors: { ...state.paramErrors },
    statusOk: state.statusOk,
    statusMsg: state.statusMsg,
    planSummary: state.planResult
      ? {
          len: state.planResult.len,
          cells: state.planResult.cs.length - 1,
          turns: state.planResult.turns,
          totalRotationDeg: state.planResult.totalRotationDeg,
          time: state.planResult.time,
          safetyRadius: state.planResult.r,
          wp: state.planResult.wp,
          waypointDetails: state.planResult.waypointDetails,
          kinematics: state.planResult.kinematics
        }
      : null,
    trajectorySummary: state.trajectory
      ? {
          ...state.trajectory.summary,
          sampleCount: state.trajectory.samples.length,
          segments: state.trajectory.segments.map((s) => ({
            id: s.id,
            mode: s.mode,
            profileType: s.profileType,
            distanceCm: s.distanceCm,
            angleDeg: s.angleDeg,
            duration: s.duration,
            peakValue: s.peakValue
          }))
        }
      : null,
    searchViz: {
      status: state.searchViz.status,
      active: state.searchViz.active,
      stepCount: state.searchViz.stepCount,
      totalSteps: state.searchViz.trace.length,
      openCount: state.searchViz.openCount,
      closedCount: state.searchViz.closedCount,
      isComplete: state.searchViz.isComplete,
      activeNode: state.searchViz.activeNode
    },
    simulation: simulator.getSnapshot(),
    hardware: hwWorkspace ? hwWorkspace.getDiagnostics() : null,
    projects: projectWorkspace ? projectWorkspace.getDiagnostics() : null,
    logSummary: {
      validLines: state.parsedLog.validLines,
      ignoredLines: state.parsedLog.ignoredLines,
      points: state.parsedLog.points,
      metrics: state.logMetrics
    },
    schemaIds: PARAM_SCHEMA.map((s) => s.id)
  });
}

function init() {
  buildParameterForm($('param-form-container'), state.rawParams, (id, val) => {
    state.rawParams[id] = val;
    projectWorkspace?.markDirty();
    recomputeAndRender();
  });

  const canvas = $('arena-canvas');
  renderer = new ArenaCanvasRenderer(canvas);
  const wasdMiniCanvas = $('wasd-live-map-canvas');
  if (wasdMiniCanvas) wasdMiniRenderer = new ArenaCanvasRenderer(wasdMiniCanvas);
  $('btn-wasd-sync-loc')?.addEventListener('click', async () => {
    const est = state.localizedPose;
    if (!est || !est.ok) return;
    const prev = state.livePoseOffset || { dx: 0, dy: 0 };
    const nextOff = {
      dx: Number((prev.dx + est.dxCm).toFixed(1)),
      dy: Number((prev.dy + est.dyCm).toFixed(1))
    };
    const targetX = Math.min(122, Math.max(0, Number(est.xCm.toFixed(1))));
    const targetY = Math.min(122, Math.max(0, Number(est.yCm.toFixed(1))));
    let syncedHw = false;
    if (hwWorkspace && hwWorkspace.connectionState?.connected) {
      const res = await hwWorkspace.sendSetPose(targetX, targetY);
      if (res && res.ok) {
        syncedHw = true;
        state.livePoseOffset = { dx: 0, dy: 0 };
      } else if (res && !res.skipped) {
        state.livePoseOffset = nextOff;
        showToast($('toast-region'), { message: `Offset visual disimpan (${nextOff.dx}, ${nextOff.dy}) cm; SET_POSE ESP32 ditolak: ${res.error}`, tone: 'warning' });
      } else {
        state.livePoseOffset = nextOff;
      }
    } else {
      state.livePoseOffset = nextOff;
    }
    if (state.liveHardwarePose) {
      if (syncedHw) {
        state.liveHardwarePose.rawXCm = targetX;
        state.liveHardwarePose.rawYCm = targetY;
        state.liveHardwarePose.xCm = targetX;
        state.liveHardwarePose.yCm = targetY;
      } else {
        state.liveHardwarePose.xCm = (state.liveHardwarePose.rawXCm ?? state.liveHardwarePose.xCm) + state.livePoseOffset.dx;
        state.liveHardwarePose.yCm = (state.liveHardwarePose.rawYCm ?? state.liveHardwarePose.yCm) + state.livePoseOffset.dy;
      }
    }
    state.localizedPose = null;
    if ($('btn-wasd-sync-loc')) $('btn-wasd-sync-loc').disabled = true;
    if ($('btn-wasd-reset-loc')) $('btn-wasd-reset-loc').disabled = syncedHw;
    if (syncedHw) {
      showToast($('toast-region'), { message: `Pose ESP32 & peta disinkronkan ke (${targetX}, ${targetY}) cm.`, tone: 'success' });
    } else {
      showToast($('toast-region'), { message: `Offset visual disinkronkan: (${state.livePoseOffset.dx}, ${state.livePoseOffset.dy}) cm.`, tone: 'success' });
    }
    renderCanvasOnly();
  });
  $('btn-wasd-reset-loc')?.addEventListener('click', () => {
    state.livePoseOffset = { dx: 0, dy: 0 };
    if (state.liveHardwarePose && Number.isFinite(state.liveHardwarePose.rawXCm)) {
      state.liveHardwarePose.xCm = state.liveHardwarePose.rawXCm;
      state.liveHardwarePose.yCm = state.liveHardwarePose.rawYCm;
    }
    if ($('btn-wasd-reset-loc')) $('btn-wasd-reset-loc').disabled = true;
    showToast($('toast-region'), { message: 'Offset koreksi visual direset ke (0, 0).', tone: 'info' });
    renderCanvasOnly();
  });
  chartSuite = new EngineeringChartSuite($('charts-container'));

  appShell = new AppShellController({
    onWorkspaceChange: (wsId) => {
      if (wsId === 'planner') {
        selectPlaybackMode('viz');
        requestAnimationFrame(() => {
          renderer?.resize();
          renderCanvasOnly();
        });
      } else if (wsId === 'simulation') {
        selectPlaybackMode('sim');
        requestAnimationFrame(() => {
          renderer?.resize();
          renderCanvasOnly();
        });
      } else if (wsId === 'trajectory' && chartSuite) {
        requestAnimationFrame(() => chartSuite.renderAll(state.trajectory));
      } else if (wsId === 'reports' && projectWorkspace) {
        requestAnimationFrame(() => projectWorkspace.updateReportPreview());
      } else if (wsId === 'overview') {
        renderOverviewWorkspace();
      }
    }
  });

  hwWorkspace = new HardwareWorkspaceController({
    getPlanContext: () => ({
      planResult: state.planResult,
      params: state.params,
      start: state.start,
      goal: state.goal,
      startHeading: state.startHeading
    }),
    toastRegion: $('toast-region'),
    onStateChange: () => {
      const s = hwWorkspace?.config?.sensors;
      if (simulator.context && s) {
        simulator.context.sensorAngles = {
          leftDeg: Number.isFinite(Number(s.ultrasonicLeftDeg)) ? Number(s.ultrasonicLeftDeg) : 40,
          centerDeg: 0,
          rightDeg: Number.isFinite(Number(s.ultrasonicRightDeg)) ? Number(s.ultrasonicRightDeg) : -40
        };
        syncSimUI();
      }
      // Sync live GPS-style hardware tracker pose & trail from MQTT/Serial telemetry
      const tel = hwWorkspace?.latestTelemetry;
      const isConnected = Boolean(hwWorkspace?.connectionState?.connected);
      let livePoseChanged = false;
      if (isConnected && tel && Number.isFinite(tel.xCm) && Number.isFinite(tel.yCm)) {
        const sCfg = hwWorkspace?.config?.sensors;
        const off = state.livePoseOffset || { dx: 0, dy: 0 };
        const nextPose = {
          xCm: tel.xCm + off.dx,
          yCm: tel.yCm + off.dy,
          rawXCm: tel.xCm,
          rawYCm: tel.yCm,
          yawDeg: Number.isFinite(tel.yawDeg) ? tel.yawDeg : 0,
          navState: tel.navState || '',
          leftCm: Number.isFinite(Number(tel.leftCm)) ? Number(tel.leftCm) : null,
          frontCm: Number.isFinite(Number(tel.frontCm)) ? Number(tel.frontCm) : null,
          rightCm: Number.isFinite(Number(tel.rightCm)) ? Number(tel.rightCm) : null,
          leftDeg: Number.isFinite(Number(sCfg?.ultrasonicLeftDeg)) ? Number(sCfg.ultrasonicLeftDeg) : 40,
          rightDeg: Number.isFinite(Number(sCfg?.ultrasonicRightDeg)) ? Number(sCfg.ultrasonicRightDeg) : -40
        };
        const prevNavState = state.liveNavState;
        const nextNavState = String(nextPose.navState || '').toUpperCase();
        if ((prevNavState === 'MOVING' || prevNavState === 'BACKUP') && nextNavState === 'TURNING') {
          const candidate = state.liveWallCorrectionCandidate;
          const turnKey = `${tel.missionId || 'mission'}:${tel.tMs ?? Date.now()}`;
          if (candidate?.ok && Date.now() - candidate.computedAt <= 1200 && state.liveCorrectionTurnKey !== turnKey) {
            state.liveCorrectionTurnKey = turnKey;
            const correctionRequest = hwWorkspace?.sendPoseCorrection(candidate.dxCm, candidate.dyCm);
            correctionRequest?.then((res) => {
              if (!res?.ok) {
                const loc = $('wasd-loc-text');
                if (loc) loc.textContent = `WALL REF: correction not queued (${res?.error || 'transport unavailable'})`;
              }
            })?.catch((err) => {
              const loc = $('wasd-loc-text');
              if (loc) loc.textContent = `WALL REF: correction failed (${err.message})`;
            });
          }
          state.liveWallCorrectionCandidate = null;
        }
        state.liveNavState = nextNavState;
        const prev = state.liveHardwarePose;
        const dChanged = (a, b) => (a === null) !== (b === null) || (a !== null && Math.abs(a - b) >= 0.5);
        livePoseChanged = !prev ||
          Math.abs(prev.xCm - nextPose.xCm) >= 0.1 ||
          Math.abs(prev.yCm - nextPose.yCm) >= 0.1 ||
          Math.abs(prev.yawDeg - nextPose.yawDeg) >= 0.5 ||
          dChanged(prev.leftCm, nextPose.leftCm) ||
          dChanged(prev.frontCm, nextPose.frontCm) ||
          dChanged(prev.rightCm, nextPose.rightCm);
        state.liveHardwarePose = nextPose;
        const est = estimatePoseFromUltrasonic({
          pose: nextPose,
          wall: state.wall,
          N: state.N,
          cell: state.cell,
          params: state.params,
          sensorAngles: { leftDeg: nextPose.leftDeg, rightDeg: nextPose.rightDeg },
          windowCm: 12,
          stepCm: 2
        });
        state.localizedPose = est.ok ? est : null;
        if (nextNavState === 'MOVING' && tel.dataSource === 'mqtt_hardware') {
          const wallCorrection = estimateFrontWallCorrection({
            pose: { ...nextPose, xCm: tel.xCm, yCm: tel.yCm },
            wall: state.wall,
            N: state.N,
            cell: state.cell,
            params: state.params
          });
          state.liveWallCorrectionCandidate = wallCorrection.ok
            ? { ...wallCorrection, computedAt: Date.now() }
            : null;
        }
        const locTxt = $('wasd-loc-text');
        if (locTxt) {
          if (est.ok) {
            const sgn = (n) => (n >= 0 ? `+${n.toFixed(1)}` : n.toFixed(1));
            locTxt.textContent = `EST L/F/R: (${sgn(est.dxCm)}, ${sgn(est.dyCm)}) cm · err ${est.meanErrorCm.toFixed(1)} · ${est.confidence}`;
          } else {
            locTxt.textContent = 'EST L/F/R: sensor valid kurang';
          }
        }
        const syncBtn = $('btn-wasd-sync-loc');
        const resetBtn = $('btn-wasd-reset-loc');
        if (syncBtn) syncBtn.disabled = !(est.ok && est.shiftCm >= 0.5);
        if (resetBtn) resetBtn.disabled = !(Math.abs(off.dx) >= 0.1 || Math.abs(off.dy) >= 0.1);
        if (Array.isArray(hwWorkspace?.manualTrack) && hwWorkspace.manualTrack.length > 0 && hwWorkspace.manualRecState !== 'idle') {
          state.liveTrail = hwWorkspace.manualTrack.map((p) => [p.xCm, p.yCm]);
          livePoseChanged = true;
        } else {
          if (!Array.isArray(state.liveTrail)) state.liveTrail = [];
          const lastPt = state.liveTrail[state.liveTrail.length - 1];
          if (!lastPt || Math.hypot(nextPose.xCm - lastPt[0], nextPose.yCm - lastPt[1]) >= 0.4) {
            state.liveTrail.push([nextPose.xCm, nextPose.yCm]);
            if (state.liveTrail.length > 400) state.liveTrail.shift();
            livePoseChanged = true;
          }
        }
        const poseTxt = $('wasd-live-pose-text');
        if (poseTxt) {
          const fStr = nextPose.frontCm !== null && nextPose.frontCm < 400 ? `${Math.round(nextPose.frontCm)}` : '--';
          const lStr = nextPose.leftCm !== null && nextPose.leftCm < 400 ? `${Math.round(nextPose.leftCm)}` : '--';
          const rStr = nextPose.rightCm !== null && nextPose.rightCm < 400 ? `${Math.round(nextPose.rightCm)}` : '--';
          poseTxt.textContent = `(${nextPose.xCm.toFixed(1)}, ${nextPose.yCm.toFixed(1)}) cm · ${nextPose.yawDeg.toFixed(0)}° · L:${lStr} F:${fStr} R:${rStr} cm`;
        }
      } else if (state.liveHardwarePose) {
        state.liveNavState = '';
        state.liveWallCorrectionCandidate = null;
        state.liveHardwarePose = null;
        state.localizedPose = null;
        const poseTxt = $('wasd-live-pose-text');
        if (poseTxt) poseTxt.textContent = 'Menunggu telemetri live...';
        const locTxt = $('wasd-loc-text');
        if (locTxt) locTxt.textContent = 'EST L/F/R: --';
        if ($('btn-wasd-sync-loc')) $('btn-wasd-sync-loc').disabled = true;
        livePoseChanged = true;
      }
      renderOverviewWorkspace();
      syncUtilityMirrors();
      if (playbackMode === 'sim' || livePoseChanged) renderCanvasOnly();
    },
    onManualTrackChange: (track, recState) => {
      if (recState === 'idle') {
        state.liveTrail = [];
      } else if (Array.isArray(track)) {
        state.liveTrail = track.map((p) => [p.xCm, p.yCm]);
      }
      renderCanvasOnly();
    },
    onGoStarted: () => {
      state.liveTrail = [];
      state.liveNavState = 'MOVING';
      state.liveWallCorrectionCandidate = null;
      state.liveCorrectionTurnKey = '';
      if (state.liveHardwarePose) {
        state.liveTrail.push([state.liveHardwarePose.xCm, state.liveHardwarePose.yCm]);
      }
      appShell.navigate('studio', 'simulation');
      renderCanvasOnly();
    }
  });
  projectWorkspace = new ProjectWorkspaceController({
    getFullState: () => ({
      cell: state.cell,
      N: state.N,
      wall: state.wall,
      start: state.start,
      goal: state.goal,
      startHeading: state.startHeading,
      showSafety: state.showSafety,
      params: state.params,
      planResult: state.planResult,
      trajectory: state.trajectory,
      simSnapshot: simulator.getSnapshot(),
      hwConfig: hwWorkspace.config,
      hwValidation: hwWorkspace.lastValidation,
      parsedLog: state.parsedLog,
      logMetrics: state.logMetrics,
      serialLogRaw: $('serial-log')?.value || '',
      serialLogSource: hwWorkspace.connectionState.mode === 'mock'
        ? 'mock'
        : (hwWorkspace.connectionState.mode === 'webserial' ? 'web_serial' : 'manual_import')
    }),
    applyLoadedProject: (loaded) => {
      state.cell = loaded.cell;
      state.N = loaded.N;
      state.wall = loaded.wall;
      state.start = { ...loaded.start };
      state.goal = { ...loaded.goal };
      state.startHeading = loaded.startHeading;
      state.showSafety = loaded.showSafety;
      state.rawParams = { ...loaded.params };
      $('grid-res').value = String(state.cell);
      if ($('set-grid-res')) $('set-grid-res').value = String(state.cell);
      $('start-heading').value = String(state.startHeading);
      $('show-safety').checked = state.showSafety;
      if ($('set-show-safety')) $('set-show-safety').checked = state.showSafety;
      for (const [k, v] of Object.entries(loaded.params)) {
        const inp = $(`param-${k}`);
        if (inp) inp.value = String(v);
      }
      if (loaded.hardware) {
        hwWorkspace.config = loaded.hardware;
        $('hw-family').value = loaded.hardware.familyId;
        hwWorkspace.refresh();
      }
      if ($('serial-log')) {
        $('serial-log').value = loaded.serialLogRaw || '';
        state.parsedLog = parseSerialLog(loaded.serialLogRaw || '');
      }
      recomputeAndRender();
    },
    toastRegion: $('toast-region'),
    onStateChange: ({ isDirty, projectName, logMsg }) => {
      appShell?.setDirtyState(isDirty, projectName);
      if (logMsg) appShell?.logActivity(logMsg);
      renderOverviewWorkspace();
    }
  });

  // Populate Settings browser environment info
  const wsStatusEl = $('set-webserial-status');
  if (wsStatusEl) {
    wsStatusEl.textContent = isWebSerialSupported()
      ? 'Didukung (Chromium Web Serial API)'
      : 'Tidak didukung di browser ini (Mock & Manual Log aktif)';
  }
  const stBackendEl = $('set-storage-backend');
  if (stBackendEl) {
    stBackendEl.textContent = `${projectWorkspace.storage.getBackendName()} (lokal browser)`;
  }

  $('btn-studio-recompute')?.addEventListener('click', () => {
    recomputeAndRender();
    showToast($('toast-region'), {
      message: state.statusOk ? 'Jalur A*, trajectory, dan simulasi berhasil dihitung ulang.' : state.statusMsg,
      tone: state.statusOk ? 'info' : 'warning'
    });
  });

  initPointerControls(canvas);
  bindEvents();
  updateUndoButton();
  updateVizControlsUI();
  exposeTestStateHook();
  recomputeAndRender();
}

init();
