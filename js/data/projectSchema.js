import {
  ARENA_CM,
  DEFAULT_CELL_CM,
  DEFAULT_GOAL,
  DEFAULT_HEADING,
  DEFAULT_START,
  getDefaultParams,
  validateParams
} from '../core/constants.js';
import { createDefaultHardwareConfig } from '../hardware/configurationManager.js';

/**
 * Versioned Project & Scenario JSON Schema (Phase 5).
 * Current schema: 1.0.0
 * Supports migration from legacy/unversioned payloads and strict validation on import.
 */

export const PROJECT_SCHEMA_VERSION = '1.0.0';
export const SUPPORTED_MAJOR_VERSION = 1;

export function encodeWallBits(wall) {
  if (!wall || !wall.length) return '';
  let out = '';
  for (let i = 0; i < wall.length; i++) {
    out += wall[i] ? '1' : '0';
  }
  return out;
}

export function decodeWallBits(bits, expectedLength) {
  const arr = new Uint8Array(expectedLength);
  if (typeof bits !== 'string') return arr;
  const len = Math.min(bits.length, expectedLength);
  for (let i = 0; i < len; i++) {
    arr[i] = bits.charCodeAt(i) === 49 ? 1 : 0; // '1'
  }
  return arr;
}

export function generateProjectId() {
  const rand = Math.random().toString(36).slice(2, 8);
  return `proj_${Date.now().toString(36)}_${rand}`;
}

export function buildProjectRecord({
  id = generateProjectId(),
  name = 'Proyek A* Robot',
  description = '',
  createdAt = new Date().toISOString(),
  cell = DEFAULT_CELL_CM,
  N = Math.ceil(ARENA_CM / DEFAULT_CELL_CM),
  wall = null,
  start = DEFAULT_START,
  goal = DEFAULT_GOAL,
  startHeading = DEFAULT_HEADING,
  showSafety = true,
  params = getDefaultParams(),
  planSummary = null,
  trajectorySummary = null,
  simulationSnapshot = null,
  hardwareConfig = createDefaultHardwareConfig(),
  hardwareValidation = null,
  serialLogRaw = '',
  serialLogSource = 'manual_import'
}) {
  const now = new Date().toISOString();
  const simState = simulationSnapshot?.state || null;
  const simCmp = simulationSnapshot?.comparison || null;

  return {
    schemaVersion: PROJECT_SCHEMA_VERSION,
    id,
    name: String(name || 'Proyek Tanpa Nama').trim(),
    description: String(description || '').trim(),
    createdAt,
    updatedAt: now,
    dataSources: {
      planning: 'planned',
      trajectory: 'planned',
      simulation: simState ? 'simulated' : 'none',
      telemetry: serialLogRaw.trim() ? serialLogSource : 'none',
      physicalValidation: hardwareConfig?.verificationStatus === 'verified_physical'
        ? 'verified_physical'
        : 'NOT_TESTED'
    },
    maze: {
      arenaCm: ARENA_CM,
      cell,
      N,
      wallBits: encodeWallBits(wall),
      start: { x: start.x, y: start.y },
      goal: { x: goal.x, y: goal.y },
      startHeading,
      showSafety: Boolean(showSafety)
    },
    robot: {
      params: { ...params },
      parameterStatus: 'provisional_simulation_assumptions'
    },
    metrics: {
      pathLengthCm: planSummary ? planSummary.len : null,
      turns: planSummary ? planSummary.turns : null,
      totalRotationDeg: planSummary ? planSummary.totalRotationDeg : null,
      estimatedTrajectoryTimeSec: trajectorySummary ? trajectorySummary.totalTimeSec : null,
      maxLinearVelCmS: trajectorySummary ? trajectorySummary.maxLinearVelCmS : null,
      maxLinearAccCmS2: trajectorySummary ? trajectorySummary.maxLinearAccCmS2 : null,
      simulationTimeSec: simState ? simState.t : null,
      simulationStatus: simState ? simState.status : 'idle',
      simulatedDistanceCm: simCmp ? simCmp.simulatedDistanceCm : null,
      crossTrackRmseCm: simCmp ? simCmp.rmseCrossTrackErrorCm : null,
      finalPositionErrorCm: simCmp ? simCmp.finalPositionErrorCm : null,
      hardwareCompatibility: hardwareValidation ? hardwareValidation.status : 'WARNING',
      boardId: hardwareConfig?.boardId || 'arduino-nano-atmega328p',
      firmwareBuildStatus: 'compile_via_arduino_cli',
      physicalValidationStatus: 'NOT_TESTED'
    },
    hardware: JSON.parse(JSON.stringify(hardwareConfig)),
    serialLog: {
      source: serialLogSource,
      rawText: serialLogRaw
    }
  };
}

/**
 * Migrate legacy / v0.x project JSON into schema v1.0.0 and validate strictly.
 */
export function validateAndMigrateProject(rawPayload) {
  if (!rawPayload || typeof rawPayload !== 'object' || Array.isArray(rawPayload)) {
    return { ok: false, error: 'File proyek harus berupa objek JSON yang valid.' };
  }

  let payload = rawPayload;
  let migratedFrom = null;

  // Check schemaVersion compatibility
  const rawVer = payload.schemaVersion;
  if (!rawVer) {
    // Legacy unversioned export migration
    if (!payload.maze && !payload.hardware) {
      return { ok: false, error: 'Objek JSON tidak memiliki struktur proyek (maze/hardware) maupun schemaVersion.' };
    }
    migratedFrom = '0.9-legacy';
    payload = {
      ...payload,
      schemaVersion: PROJECT_SCHEMA_VERSION
    };
  } else {
    const match = String(rawVer).match(/^(\d+)\.(\d+)(?:\.(\d+))?$/);
    if (!match) {
      return { ok: false, error: `Format schemaVersion tidak valid: '${rawVer}'.` };
    }
    const major = Number(match[1]);
    if (major > SUPPORTED_MAJOR_VERSION) {
      return {
        ok: false,
        error: `Versi schema proyek (${rawVer}) lebih baru dari versi aplikasi yang didukung (${PROJECT_SCHEMA_VERSION}).`
      };
    }
    if (major === 0) {
      migratedFrom = String(rawVer);
      payload = { ...payload, schemaVersion: PROJECT_SCHEMA_VERSION };
    }
  }

  // Validate maze section
  const maze = payload.maze;
  if (!maze || typeof maze !== 'object') {
    return { ok: false, error: 'Bagian "maze" tidak ditemukan di dalam file proyek.' };
  }

  const cell = Number(maze.cell);
  if (![1, 2, 4].includes(cell)) {
    return { ok: false, error: `Resolusi grid tidak valid (${maze.cell}). Harus 1, 2, atau 4 cm.` };
  }

  const expectedN = Math.ceil(ARENA_CM / cell);
  if (typeof maze.wallBits !== 'string' || maze.wallBits.length !== expectedN * expectedN) {
    return {
      ok: false,
      error: `Data dinding (wallBits) tidak sesuai dengan ukuran grid ${expectedN}×${expectedN} (${expectedN * expectedN} sel).`
    };
  }

  if (
    !maze.start || !Number.isFinite(Number(maze.start.x)) || !Number.isFinite(Number(maze.start.y)) ||
    !maze.goal || !Number.isFinite(Number(maze.goal.x)) || !Number.isFinite(Number(maze.goal.y))
  ) {
    return { ok: false, error: 'Koordinat Start atau Goal tidak valid.' };
  }

  // Validate robot parameters (fill defaults for newly added Phase 2 params like aw during migration)
  const mergedParams = {
    ...getDefaultParams(),
    ...(payload.robot?.params || {})
  };
  const paramCheck = validateParams(mergedParams);
  if (!paramCheck.valid) {
    const firstErr = Object.values(paramCheck.errors)[0];
    return { ok: false, error: `Parameter robot tidak valid: ${firstErr}` };
  }

  const hwCfg = payload.hardware && payload.hardware.boardId
    ? { ...createDefaultHardwareConfig(payload.hardware.boardId), ...payload.hardware }
    : createDefaultHardwareConfig('arduino-nano-atmega328p');

  const normalized = {
    ...payload,
    schemaVersion: PROJECT_SCHEMA_VERSION,
    id: payload.id || generateProjectId(),
    name: String(payload.name || 'Proyek Impor').trim(),
    description: String(payload.description || '').trim(),
    createdAt: payload.createdAt || new Date().toISOString(),
    updatedAt: payload.updatedAt || new Date().toISOString(),
    maze: {
      arenaCm: ARENA_CM,
      cell,
      N: expectedN,
      wallBits: maze.wallBits,
      start: { x: Number(maze.start.x), y: Number(maze.start.y) },
      goal: { x: Number(maze.goal.x), y: Number(maze.goal.y) },
      startHeading: [0, 1, 2, 3].includes(Number(maze.startHeading)) ? Number(maze.startHeading) : DEFAULT_HEADING,
      showSafety: maze.showSafety !== false
    },
    robot: {
      params: paramCheck.params,
      parameterStatus: payload.robot?.parameterStatus || 'provisional_simulation_assumptions'
    },
    hardware: hwCfg,
    serialLog: {
      source: payload.serialLog?.source || 'manual_import',
      rawText: String(payload.serialLog?.rawText || '')
    }
  };

  return {
    ok: true,
    migratedFrom,
    project: normalized
  };
}
