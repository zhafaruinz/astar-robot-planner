/**
 * Versioned MQTT Message Protocol v1 for A* Robot Planner.
 *
 * Namespace (robotId configurable, default '001', no wildcard '#' or '+'):
 *   astar/robot/<robotId>/cmd        (Website publish QoS 1, retain=false | ESP32 subscribe)
 *   astar/robot/<robotId>/telemetry  (ESP32 publish QoS 0/1 | Website subscribe)
 *   astar/robot/<robotId>/status     (ESP32 publish retained + LWT | Website subscribe)
 *   astar/robot/<robotId>/ack        (ESP32 publish QoS 1 | Website subscribe)
 *   astar/robot/<robotId>/event      (ESP32 publish QoS 1 | Website subscribe)
 */

export const MQTT_PROTOCOL_VERSION = '1.0';

export const DEFAULT_EMQX_CONFIG = Object.freeze({
  host: 'y0a61260.ala.asia-southeast1.emqxsl.com',
  wsPort: 8084,
  wsPath: '/mqtt',
  tlsPort: 8883,
  webUsername: 'astar_web_01',
  esp32Username: 'astar_esp32_001',
  robotId: '001',
  keepaliveSec: 20,
  defaultTtlMs: 5000,
  staleStatusThresholdMs: 15000
});

export const MQTT_COMMANDS = Object.freeze([
  'ID',
  'PING',
  'ARM',
  'DISARM',
  'STOP',
  'E-STOP',
  'GO',
  'CLEAR_FAULT',
  'CALIBRATE_IMU',
  'RESET_ENC',
  'SET_SPEED',
  'SET_OBSTACLE_STOP',
  'SET_BACKUP_TRIGGER',
  'SET_BACKUP_DISTANCE',
  'SET_TUNING',
  'SAVE_PRESET',
  'PLAN_ONBOARD',
  'SET_POSE',
  'QUEUE_POSE_CORRECTION',
  'MANUAL',
  'MISSION_BEGIN',
  'MISSION_CHUNK',
  'MISSION_COMMIT'
]);

export const MOTION_COMMANDS = Object.freeze(['ARM', 'GO', 'STOP', 'E-STOP', 'DISARM', 'MANUAL']);

export const MAX_WAYPOINTS_PER_MISSION = 48;
export const WAYPOINTS_PER_CHUNK = 6;
export const MAX_COMMAND_PAYLOAD_BYTES = 512;

const ROBOT_ID_PATTERN = /^[A-Za-z0-9_-]{1,24}$/;

export function validateRobotId(robotId) {
  const clean = String(robotId ?? '').trim();
  if (!clean || !ROBOT_ID_PATTERN.test(clean)) {
    throw new Error(`Invalid robotId '${robotId}'. Use 1–24 alphanumeric, '_' or '-' characters without wildcards.`);
  }
  return clean;
}

export function buildMqttTopics(robotId = DEFAULT_EMQX_CONFIG.robotId) {
  const id = validateRobotId(robotId);
  const base = `astar/robot/${id}`;
  return Object.freeze({
    robotId: id,
    base,
    cmd: `${base}/cmd`,
    telemetry: `${base}/telemetry`,
    status: `${base}/status`,
    ack: `${base}/ack`,
    event: `${base}/event`
  });
}

export function assertNoWildcardTopic(topic) {
  const t = String(topic || '');
  if (!t || t.includes('#') || t.includes('+')) {
    throw new Error(`Wildcard or empty MQTT topic is forbidden: '${t}'`);
  }
  return t;
}

export function buildWssUrl({ host = DEFAULT_EMQX_CONFIG.host, port = DEFAULT_EMQX_CONFIG.wsPort, path = DEFAULT_EMQX_CONFIG.wsPath } = {}) {
  const cleanHost = String(host || '').trim().replace(/^wss?:\/\//i, '').replace(/\/.*$/, '');
  if (!cleanHost) throw new Error('MQTT broker hostname is required.');
  const cleanPort = Number(port);
  if (!Number.isInteger(cleanPort) || cleanPort < 1 || cleanPort > 65535) {
    throw new Error(`Invalid WSS port: ${port}`);
  }
  const cleanPath = String(path || '/mqtt').startsWith('/') ? String(path || '/mqtt') : `/${path}`;
  return `wss://${cleanHost}:${cleanPort}${cleanPath}`;
}

export function generateClientId(prefix = 'astar_web', robotId = DEFAULT_EMQX_CONFIG.robotId) {
  const id = validateRobotId(robotId);
  const rand = Math.random().toString(16).slice(2, 10);
  return `${prefix}_${id}_${rand}`;
}

export function createCommandEnvelope({
  cmd,
  seq,
  args = {},
  cmdId = null,
  issuedAt = Date.now(),
  ttlMs = DEFAULT_EMQX_CONFIG.defaultTtlMs
}) {
  const cleanCmd = String(cmd || '').trim().toUpperCase();
  if (!MQTT_COMMANDS.includes(cleanCmd)) {
    throw new Error(`Unsupported MQTT command: '${cmd}'`);
  }
  if (!Number.isInteger(seq) || seq < 1) {
    throw new Error(`Command sequence number must be a positive integer, got: ${seq}`);
  }
  if (!Number.isFinite(ttlMs) || ttlMs < 250 || ttlMs > 60000) {
    throw new Error(`Command validity duration (ttlMs) must be between 250 and 60000 ms, got: ${ttlMs}`);
  }

  const resolvedId = cmdId || `cmd-${seq}-${Math.random().toString(16).slice(2, 8)}`;
  const envelope = {
    v: MQTT_PROTOCOL_VERSION,
    cmdId: String(resolvedId),
    cmd: cleanCmd,
    seq,
    issuedAt: Math.trunc(issuedAt),
    ttlMs: Math.trunc(ttlMs),
    args: args && typeof args === 'object' ? args : {}
  };

  const validation = validateCommandArgs(cleanCmd, envelope.args);
  if (!validation.ok) {
    throw new Error(validation.error);
  }

  const serialized = JSON.stringify(envelope);
  if (serialized.length > MAX_COMMAND_PAYLOAD_BYTES) {
    throw new Error(`Serialized command payload (${serialized.length} B) exceeds limit (${MAX_COMMAND_PAYLOAD_BYTES} B).`);
  }

  return envelope;
}

export function validateCommandArgs(cmd, args = {}) {
  if (!args || typeof args !== 'object') {
    return { ok: false, error: 'args must be an object.' };
  }
  if (cmd === 'MISSION_BEGIN') {
    if (!args.missionId || typeof args.missionId !== 'string') {
      return { ok: false, error: 'MISSION_BEGIN requires string args.missionId.' };
    }
    if (!Number.isInteger(args.totalWaypoints) || args.totalWaypoints < 1 || args.totalWaypoints > MAX_WAYPOINTS_PER_MISSION) {
      return { ok: false, error: `MISSION_BEGIN totalWaypoints must be 1..${MAX_WAYPOINTS_PER_MISSION}.` };
    }
    if (!Number.isInteger(args.totalChunks) || args.totalChunks < 1) {
      return { ok: false, error: 'MISSION_BEGIN requires positive integer args.totalChunks.' };
    }
  } else if (cmd === 'MISSION_CHUNK') {
    if (!args.missionId || typeof args.missionId !== 'string') {
      return { ok: false, error: 'MISSION_CHUNK requires string args.missionId.' };
    }
    if (!Number.isInteger(args.chunkIndex) || args.chunkIndex < 0) {
      return { ok: false, error: 'MISSION_CHUNK requires non-negative integer args.chunkIndex.' };
    }
    if (!Array.isArray(args.waypoints) || args.waypoints.length === 0 || args.waypoints.length > WAYPOINTS_PER_CHUNK) {
      return { ok: false, error: `MISSION_CHUNK requires 1..${WAYPOINTS_PER_CHUNK} waypoints.` };
    }
    for (const wp of args.waypoints) {
      if (!Array.isArray(wp) || wp.length !== 2 || !Number.isFinite(wp[0]) || !Number.isFinite(wp[1])) {
        return { ok: false, error: 'Each waypoint in MISSION_CHUNK must be [xCm, yCm] finite numbers.' };
      }
    }
  } else if (cmd === 'MISSION_COMMIT') {
    if (!args.missionId || typeof args.missionId !== 'string') {
      return { ok: false, error: 'MISSION_COMMIT requires string args.missionId.' };
    }
    if (!Number.isInteger(args.checksum)) {
      return { ok: false, error: 'MISSION_COMMIT requires integer args.checksum.' };
    }
  } else if (cmd === 'SET_SPEED') {
    const val = Number(args.cmPerSec);
    if (!Number.isFinite(val) || val < 5 || val > 120) {
      return { ok: false, error: 'SET_SPEED requires finite args.cmPerSec in [5, 120].' };
    }
  } else if (cmd === 'SET_OBSTACLE_STOP') {
    const stopCm = Number(args.stopCm);
    if (!Number.isFinite(stopCm) || stopCm < 1 || stopCm > 50 || Math.abs(stopCm * 2 - Math.round(stopCm * 2)) > 1e-6) {
      return { ok: false, error: 'SET_OBSTACLE_STOP requires finite args.stopCm in [1, 50].' };
    }
  } else if (cmd === 'SET_BACKUP_TRIGGER') {
    const backupCm = Number(args.backupCm);
    if (!Number.isFinite(backupCm) || backupCm < 1 || backupCm > 30 || Math.abs(backupCm * 2 - Math.round(backupCm * 2)) > 1e-6) {
      return { ok: false, error: 'SET_BACKUP_TRIGGER requires finite args.backupCm in [1, 30].' };
    }
  } else if (cmd === 'SET_BACKUP_DISTANCE') {
    const distanceCm = Number(args.distanceCm);
    if (!Number.isFinite(distanceCm) || distanceCm < 2 || distanceCm > 18 || Math.abs(distanceCm * 2 - Math.round(distanceCm * 2)) > 1e-6) {
      return { ok: false, error: 'SET_BACKUP_DISTANCE requires finite args.distanceCm in [2, 18].' };
    }
  } else if (cmd === 'SET_TUNING') {
    for (const k of ['kickPwm', 'cruisePwm', 'turnMinPwm', 'turnMaxPwm']) {
      const v = Number(args[k]);
      if (!Number.isInteger(v) || v < 0 || v > 255) {
        return { ok: false, error: `SET_TUNING requires integer args.${k} in [0, 255].` };
      }
    }
    if (Number(args.turnMaxPwm) < Number(args.turnMinPwm)) {
      return { ok: false, error: 'SET_TUNING requires turnMaxPwm >= turnMinPwm.' };
    }
    const ts = Number(args.turnScale);
    if (!Number.isFinite(ts) || ts < 0.1 || ts > 1.5) {
      return { ok: false, error: 'SET_TUNING requires finite args.turnScale in [0.1, 1.5].' };
    }
  } else if (cmd === 'SET_POSE') {
    const x = Number(args.xCm);
    const y = Number(args.yCm);
    if (!Number.isFinite(x) || x < 0 || x > 122 || !Number.isFinite(y) || y < 0 || y > 122) {
      return { ok: false, error: 'SET_POSE requires finite args.xCm and args.yCm in [0, 122].' };
    }
  } else if (cmd === 'QUEUE_POSE_CORRECTION') {
    const dx = Number(args.dxCm);
    const dy = Number(args.dyCm);
    if (!Number.isFinite(dx) || !Number.isFinite(dy) || Math.hypot(dx, dy) < 0.5 || Math.hypot(dx, dy) > 8) {
      return { ok: false, error: 'QUEUE_POSE_CORRECTION requires a finite non-zero delta with magnitude <= 8 cm.' };
    }
  } else if (cmd === 'MANUAL') {
    if (!Number.isInteger(args.lPwm) || args.lPwm < -255 || args.lPwm > 255) {
      return { ok: false, error: 'MANUAL requires integer args.lPwm in [-255, 255].' };
    }
    if (!Number.isInteger(args.rPwm) || args.rPwm < -255 || args.rPwm > 255) {
      return { ok: false, error: 'MANUAL requires integer args.rPwm in [-255, 255].' };
    }
    if (args.durationMs !== undefined && (!Number.isInteger(args.durationMs) || args.durationMs < 100 || args.durationMs > 2500)) {
      return { ok: false, error: 'MANUAL args.durationMs must be an integer in [100, 2500].' };
    }
  }
  return { ok: true };
}

/**
 * Validates an incoming command envelope on the receiver side (used by tests & mock ESP32).
 */
export function validateIncomingCommand(rawPayload, {
  nowMs = Date.now(),
  lastSeq = 0,
  seenCmdIds = new Set()
} = {}) {
  let obj;
  try {
    obj = typeof rawPayload === 'string' ? JSON.parse(rawPayload) : rawPayload;
  } catch {
    return { ok: false, code: 'MALFORMED_JSON', error: 'Payload is not valid JSON.' };
  }

  if (!obj || typeof obj !== 'object') {
    return { ok: false, code: 'MALFORMED_PAYLOAD', error: 'Command payload must be a JSON object.' };
  }
  if (obj.v !== MQTT_PROTOCOL_VERSION) {
    return { ok: false, code: 'UNSUPPORTED_VERSION', error: `Unsupported protocol version '${obj.v}'.` };
  }
  if (!obj.cmdId || typeof obj.cmdId !== 'string') {
    return { ok: false, code: 'MISSING_CMD_ID', error: 'Missing string cmdId.' };
  }
  if (!MQTT_COMMANDS.includes(obj.cmd)) {
    return { ok: false, code: 'UNKNOWN_COMMAND', error: `Unknown command '${obj.cmd}'.` };
  }
  if (!Number.isInteger(obj.seq) || obj.seq <= 0) {
    return { ok: false, code: 'INVALID_SEQUENCE', error: 'Sequence number must be a positive integer.' };
  }
  if (seenCmdIds.has(obj.cmdId)) {
    return { ok: false, code: 'DUPLICATE_COMMAND', error: `Duplicate cmdId '${obj.cmdId}' rejected.` };
  }
  if (obj.seq <= lastSeq) {
    return { ok: false, code: 'INVALID_SEQUENCE', error: `Non-monotonic sequence ${obj.seq} <= ${lastSeq}.` };
  }
  if (!Number.isFinite(obj.issuedAt) || !Number.isFinite(obj.ttlMs) || obj.ttlMs <= 0) {
    return { ok: false, code: 'INVALID_TIMING', error: 'Invalid issuedAt or ttlMs.' };
  }
  if (nowMs - obj.issuedAt > obj.ttlMs) {
    return { ok: false, code: 'EXPIRED_COMMAND', error: `Command expired (age ${nowMs - obj.issuedAt} ms > ttl ${obj.ttlMs} ms).` };
  }

  const argCheck = validateCommandArgs(obj.cmd, obj.args ?? {});
  if (!argCheck.ok) {
    return { ok: false, code: 'MISSING_ARGUMENTS', error: argCheck.error };
  }

  return { ok: true, command: obj };
}

export function getPublishOptionsForTopic(topicKind) {
  if (topicKind === 'cmd') {
    // NEVER retain motor or control commands
    return Object.freeze({ qos: 1, retain: false });
  }
  if (topicKind === 'ack' || topicKind === 'event') {
    return Object.freeze({ qos: 1, retain: false });
  }
  if (topicKind === 'status') {
    return Object.freeze({ qos: 1, retain: true });
  }
  // telemetry default QoS 0 for periodic updates
  return Object.freeze({ qos: 0, retain: false });
}

export function computeMissionChecksum(waypoints) {
  let sum = 0;
  for (let i = 0; i < waypoints.length; i++) {
    const x10 = Math.round(waypoints[i][0] * 10);
    const y10 = Math.round(waypoints[i][1] * 10);
    sum = (sum + (i + 1) * 31 + x10 * 7 + y10 * 13) % 65535;
  }
  return Math.abs(sum);
}

/**
 * Splits a validated A* waypoint list into chunked MQTT mission commands.
 */
export function buildMissionTransferFrames({ waypoints, startPose, missionId = null, forceOverwrite = false }) {
  if (!Array.isArray(waypoints) || waypoints.length < 2) {
    return { ok: false, error: 'A* mission requires at least 2 points (start + at least 1 target waypoint).' };
  }
  // Target waypoints exclude index 0 (start position)
  const targetWps = waypoints.slice(1).map(([x, y]) => [Number(x.toFixed(1)), Number(y.toFixed(1))]);
  if (targetWps.length > MAX_WAYPOINTS_PER_MISSION) {
    return {
      ok: false,
      error: `Waypoint count (${targetWps.length}) exceeds ESP32 mission limit (${MAX_WAYPOINTS_PER_MISSION}).`
    };
  }

  const resolvedMissionId = missionId || `msn-${Date.now().toString(36)}`;
  const chunks = [];
  for (let i = 0; i < targetWps.length; i += WAYPOINTS_PER_CHUNK) {
    chunks.push(targetWps.slice(i, i + WAYPOINTS_PER_CHUNK));
  }

  const checksum = computeMissionChecksum(targetWps);
  const frames = [
    {
      cmd: 'MISSION_BEGIN',
      args: {
        missionId: resolvedMissionId,
        totalWaypoints: targetWps.length,
        totalChunks: chunks.length,
        startX: Number((startPose?.x ?? waypoints[0][0]).toFixed(1)),
        startY: Number((startPose?.y ?? waypoints[0][1]).toFixed(1)),
        startYaw: Number((startPose?.yawDeg ?? 0).toFixed(1)),
        forceOverwrite: Boolean(forceOverwrite)
      }
    },
    ...chunks.map((chunkWps, idx) => ({
      cmd: 'MISSION_CHUNK',
      args: {
        missionId: resolvedMissionId,
        chunkIndex: idx,
        waypoints: chunkWps
      }
    })),
    {
      cmd: 'MISSION_COMMIT',
      args: {
        missionId: resolvedMissionId,
        checksum
      }
    }
  ];

  return {
    ok: true,
    missionId: resolvedMissionId,
    totalWaypoints: targetWps.length,
    totalChunks: chunks.length,
    checksum,
    frames
  };
}

export function parseMqttTelemetry(rawPayload, defaultSource = 'mqtt_hardware') {
  try {
    const obj = typeof rawPayload === 'string' ? JSON.parse(rawPayload) : rawPayload;
    if (!obj || typeof obj !== 'object') {
      return { ok: false, error: 'Telemetry payload is not a JSON object.' };
    }
    const xCm = Number(obj.xCm);
    const yCm = Number(obj.yCm);
    const yawDeg = Number(obj.yawDeg);
    if (!Number.isFinite(xCm) || !Number.isFinite(yCm) || !Number.isFinite(yawDeg)) {
      return { ok: false, error: 'Telemetry missing finite xCm, yCm, or yawDeg.' };
    }
    const source = obj.dataSource === 'mock' ? 'mock' : defaultSource;
    return {
      ok: true,
      telemetry: {
        type: 'telemetry',
        v: obj.v || MQTT_PROTOCOL_VERSION,
        tMs: Number.isFinite(Number(obj.tMs)) ? Number(obj.tMs) : 0,
        mcu: obj.mcu || 'ESP32',
        board: obj.board || 'unknown',
        fwVersion: obj.fwVersion || 'unknown',
        xCm,
        yCm,
        yawDeg,
        leftCm: Number.isFinite(Number(obj.leftCm)) ? Number(obj.leftCm) : null,
        frontCm: Number.isFinite(Number(obj.frontCm)) ? Number(obj.frontCm) : null,
        obstacleStopCm: Number.isFinite(Number(obj.obstacleStopCm)) ? Number(obj.obstacleStopCm) : null,
        obstacleBackupTriggerCm: Number.isFinite(Number(obj.obstacleBackupTriggerCm)) ? Number(obj.obstacleBackupTriggerCm) : null,
        obstacleBackupDistanceCm: Number.isFinite(Number(obj.obstacleBackupDistanceCm)) ? Number(obj.obstacleBackupDistanceCm) : null,
        backupDistanceCm: Number.isFinite(Number(obj.backupDistanceCm)) ? Number(obj.backupDistanceCm) : null,
        stageIndex: Number.isFinite(Number(obj.stageIndex)) ? Number(obj.stageIndex) : null,
        stageCount: Number.isFinite(Number(obj.stageCount)) ? Number(obj.stageCount) : null,
        postBackupProbe: obj.postBackupProbe === true,
        rightCm: Number.isFinite(Number(obj.rightCm)) ? Number(obj.rightCm) : null,
        lPwm: Number.isFinite(Number(obj.lPwm)) ? Number(obj.lPwm) : 0,
        rPwm: Number.isFinite(Number(obj.rPwm)) ? Number(obj.rPwm) : 0,
        encLeftTicks: Number.isFinite(Number(obj.encLeftTicks)) ? Number(obj.encLeftTicks) : null,
        encRightTicks: Number.isFinite(Number(obj.encRightTicks)) ? Number(obj.encRightTicks) : null,
        imuOk: typeof obj.imuOk === 'boolean' ? obj.imuOk : null,
        navState: String(obj.navState || 'DISARMED'),
        armed: Boolean(obj.armed),
        fault: String(obj.fault || 'NONE'),
        missionId: obj.missionId || null,
        dataSource: source,
        receivedAt: Date.now()
      }
    };
  } catch (err) {
    return { ok: false, error: `Invalid telemetry JSON: ${err.message}` };
  }
}

export function parseMqttAck(rawPayload) {
  try {
    const obj = typeof rawPayload === 'string' ? JSON.parse(rawPayload) : rawPayload;
    if (!obj || typeof obj !== 'object' || !obj.cmdId) {
      return { ok: false, error: 'ACK payload must be JSON containing cmdId.' };
    }
    return {
      ok: true,
      ack: {
        type: 'ack',
        v: obj.v || MQTT_PROTOCOL_VERSION,
        cmdId: String(obj.cmdId),
        cmd: String(obj.cmd || ''),
        ok: Boolean(obj.ok),
        code: String(obj.code || (obj.ok ? 'OK' : 'ERROR')),
        message: String(obj.message || ''),
        ts: Number.isFinite(Number(obj.ts)) ? Number(obj.ts) : Date.now()
      }
    };
  } catch (err) {
    return { ok: false, error: `Invalid ACK JSON: ${err.message}` };
  }
}

export function parseMqttStatus(rawPayload, { nowMs = Date.now(), staleThresholdMs = DEFAULT_EMQX_CONFIG.staleStatusThresholdMs } = {}) {
  try {
    const obj = typeof rawPayload === 'string' ? JSON.parse(rawPayload) : rawPayload;
    if (!obj || typeof obj !== 'object') {
      return { ok: false, error: 'Status payload must be a JSON object.' };
    }
    const ts = Number(obj.ts);
    const online = obj.online === true || obj.state === 'online';
    const hasEpochTs = Number.isFinite(ts) && ts > 1_600_000_000_000;
    const stale = Boolean(online && hasEpochTs && (nowMs - ts > staleThresholdMs));
    return {
      ok: true,
      status: {
        type: 'status',
        v: obj.v || MQTT_PROTOCOL_VERSION,
        online,
        state: String(obj.state || (online ? 'online' : 'offline')),
        mcu: obj.mcu || null,
        board: obj.board || null,
        fwVersion: obj.fwVersion || null,
        dataSource: obj.dataSource === 'mock' ? 'mock' : 'mqtt_hardware',
        ts: Number.isFinite(ts) ? ts : null,
        stale,
        reason: obj.reason || null
      }
    };
  } catch (err) {
    return { ok: false, error: `Invalid status JSON: ${err.message}` };
  }
}
