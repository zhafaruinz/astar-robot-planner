/**
 * Versioned Serial Communication Protocol v1.0 Parser & Command Encoder (Phase 4).
 * Compact ASCII framing designed for ATmega328P 2 KB SRAM and ESP32 alike.
 *
 * Incoming frames:
 *   V1,ID,<fwVersion>,<mcu>,<board>
 *   V1,TEL,<tMs>,<xCm>,<yCm>,<yawDeg>,<frontCm>,<lPwm>,<rPwm>,<navState>,<armed>,<fault>
 *   V1,ACK,<cmd>
 *   V1,ERR,<code>,<msg>
 *
 * Outgoing commands:
 *   ID | PING | ARM | DISARM | STOP | GO | CLEAR_FAULT
 */

export const PROTOCOL_VERSION = 'V1';

export const NAV_STATE_NAMES = [
  'DISARMED',
  'ARMED_IDLE',
  'TURNING',
  'MOVING',
  'GOAL_REACHED',
  'FAULT_STOP'
];

export const SAFETY_FAULT_NAMES = [
  'NONE',
  'ESTOP',
  'COMM_TIMEOUT',
  'OBSTACLE',
  'IMU_FAULT'
];

export const ALLOWED_COMMANDS = ['ID', 'PING', 'ARM', 'DISARM', 'STOP', 'GO', 'CLEAR_FAULT'];

export function encodeCommand(cmd) {
  const clean = String(cmd || '').trim().toUpperCase();
  if (!ALLOWED_COMMANDS.includes(clean)) {
    throw new Error(`Perintah protokol tidak dikenal: '${cmd}'`);
  }
  return `${clean}\n`;
}

function num(v) {
  const n = Number(String(v ?? '').trim());
  return Number.isFinite(n) ? n : NaN;
}

export function parseProtocolLine(rawLine) {
  const line = String(rawLine || '').trim();
  if (!line) return { type: 'empty', raw: line };

  const parts = line.split(',').map((s) => s.trim());
  if (parts[0] !== PROTOCOL_VERSION) {
    return { type: 'raw', raw: line };
  }

  const kind = parts[1];
  if (kind === 'ID' && parts.length >= 5) {
    return {
      type: 'id',
      fwVersion: parts[2],
      mcu: parts[3],
      board: parts[4],
      raw: line
    };
  }

  if (kind === 'TEL' && parts.length >= 12) {
    const tMs = num(parts[2]);
    const xCm = num(parts[3]);
    const yCm = num(parts[4]);
    const yawDeg = num(parts[5]);
    const frontCm = num(parts[6]);
    const lPwm = num(parts[7]);
    const rPwm = num(parts[8]);
    const navStateCode = num(parts[9]);
    const armedFlag = num(parts[10]);
    const faultCode = num(parts[11]);

    if (
      !Number.isFinite(tMs) || !Number.isFinite(xCm) || !Number.isFinite(yCm) ||
      !Number.isFinite(yawDeg) || !Number.isFinite(frontCm)
    ) {
      return { type: 'malformed', raw: line, error: 'Kolom numerik TEL tidak valid.' };
    }

    return {
      type: 'telemetry',
      tMs,
      xCm,
      yCm,
      yawDeg,
      frontCm,
      lPwm: Number.isFinite(lPwm) ? lPwm : 0,
      rPwm: Number.isFinite(rPwm) ? rPwm : 0,
      navStateCode,
      navState: NAV_STATE_NAMES[navStateCode] || 'UNKNOWN',
      armed: armedFlag === 1,
      faultCode,
      fault: SAFETY_FAULT_NAMES[faultCode] || 'UNKNOWN',
      raw: line
    };
  }

  if (kind === 'ACK' && parts.length >= 3) {
    return { type: 'ack', command: parts[2], raw: line };
  }

  if (kind === 'ERR' && parts.length >= 4) {
    return {
      type: 'error',
      code: num(parts[2]),
      message: parts.slice(3).join(','),
      raw: line
    };
  }

  return { type: 'malformed', raw: line, error: 'Frame V1 tidak dikenali atau kolom kurang.' };
}
