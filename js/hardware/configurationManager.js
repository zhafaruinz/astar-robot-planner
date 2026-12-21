import { getBoardById } from './boardRegistry.js';

/**
 * Hardware Configuration Manager (Phase 4).
 * Tracks value provenance ('verified' | 'configured' | 'default' | 'assumption' | 'missing')
 * and supports deterministic JSON export/import.
 */

export const PROVENANCE_LABELS = {
  verified: 'Verified',
  configured: 'User-Configured',
  default: 'Board Default',
  assumption: 'Assumption',
  missing: 'Missing'
};

export function createDefaultHardwareConfig(boardId = 'arduino-nano-atmega328p') {
  const board = getBoardById(boardId) || getBoardById('arduino-nano-atmega328p');

  return {
    schemaVersion: '1.0',
    familyId: board.family,
    boardId: board.id,
    fqbn: board.fqbn,
    verificationStatus: 'provisional', // 'provisional' | 'verified_physical'
    components: {
      motor: 'motor-dc-generic',
      motorDriver: 'driver-generic-pwm-dir',
      encoder: 'encoder-photoelectric-single',
      imu: 'imu-mpu6050',
      distanceSensor: 'distance-ultrasonic-trig-echo',
      communication: 'comm-uart-serial'
    },
    pins: { ...board.defaultPinSuggestions },
    pinProvenance: Object.fromEntries(
      Object.keys(board.defaultPinSuggestions).map((k) => [k, 'assumption'])
    ),
    safety: {
      armRequired: true,
      motorsDisabledOnBoot: true,
      commTimeoutMs: 2500,
      obstacleStopCm: 16,
      backupTriggerCm: 5,
      backupDistanceCm: 5,
      maxPwm: 200,
      minPwm: 90,
      baudRate: 115200
    },
    sensors: {
      ultrasonicLeftDeg: 40,
      ultrasonicCenterDeg: 0,
      ultrasonicRightDeg: -40,
      encoderMode: 'dual' // 'dual' | 'single_right'
    }
  };
}

export function switchBoardInConfig(currentConfig, newBoardId) {
  const board = getBoardById(newBoardId);
  if (!board) return currentConfig;

  return {
    ...currentConfig,
    familyId: board.family,
    boardId: board.id,
    fqbn: board.fqbn,
    pins: { ...board.defaultPinSuggestions },
    pinProvenance: Object.fromEntries(
      Object.keys(board.defaultPinSuggestions).map((k) => [k, 'default'])
    )
  };
}

export function setPinInConfig(config, role, pinValue) {
  const clean = String(pinValue || '').trim();
  return {
    ...config,
    pins: {
      ...config.pins,
      [role]: clean
    },
    pinProvenance: {
      ...config.pinProvenance,
      [role]: clean ? 'configured' : 'missing'
    }
  };
}

function stripSensitiveFields(obj) {
  if (!obj || typeof obj !== 'object') return obj;
  if (Array.isArray(obj)) return obj.map(stripSensitiveFields);
  const clean = {};
  for (const [k, v] of Object.entries(obj)) {
    if (/password|secret|token|apikey|privatekey/i.test(k)) continue;
    clean[k] = stripSensitiveFields(v);
  }
  return clean;
}

export function exportHardwareConfigJson(config, plannerParams = null) {
  return JSON.stringify(
    {
      exportedAt: new Date().toISOString(),
      note: 'A* Robot Planner Hardware Configuration. Verify all physical wiring before flashing. Credentials are never exported.',
      hardware: stripSensitiveFields(config),
      simulationParametersProvisional: stripSensitiveFields(plannerParams)
    },
    null,
    2
  );
}

export function parseHardwareConfigJson(rawJson) {
  try {
    const parsed = JSON.parse(rawJson);
    const hw = parsed.hardware || parsed;
    if (!hw || !hw.boardId || !hw.components || !hw.pins) {
      return { ok: false, error: 'Format JSON tidak memuat boardId, components, atau pins.' };
    }
    const board = getBoardById(hw.boardId);
    if (!board) {
      return { ok: false, error: `Board '${hw.boardId}' tidak dikenal pada Board Registry.` };
    }
    return {
      ok: true,
      config: {
        ...createDefaultHardwareConfig(hw.boardId),
        ...hw,
        sensors: {
          ...createDefaultHardwareConfig(hw.boardId).sensors,
          ...(hw.sensors || {})
        },
        familyId: board.family
      }
    };
  } catch (err) {
    return { ok: false, error: `JSON tidak valid: ${err.message}` };
  }
}
