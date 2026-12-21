import { encodeCommand, parseProtocolLine } from './telemetryParser.js';
import { BaseTransportAdapter } from './transportInterface.js';

/**
 * Browser Communication Abstraction (Phase 4).
 * Supports:
 *   1. Web Serial API (feature-detected, never assumed available)
 *   2. Mock / Offline Hardware Transport (for automated testing & development without physical board)
 *
 * Safety Guarantees:
 *   - Motors are NEVER started automatically on connect.
 *   - Explicit DISARM/STOP sent on disconnect.
 *   - Communication timeout monitor triggers safe fault callback.
 */

export function isWebSerialSupported() {
  return typeof navigator !== 'undefined' && 'serial' in navigator && typeof navigator.serial?.requestPort === 'function';
}

export class HardwareSerialClient extends BaseTransportAdapter {
  constructor(options = {}) {
    super();
    this.mode = 'offline'; // 'offline' | 'webserial' | 'mock'
    this.connected = false;
    this.baudRate = options.baudRate || 115200;
    this.timeoutMs = options.timeoutMs || 2500;
    this.onEvent = options.onEvent || (() => {});

    this.port = null;
    this.reader = null;
    this.writer = null;
    this.readLoopActive = false;
    this.rxBuffer = '';
    this.lastRxMs = 0;
    this.timeoutTimer = null;

    // Mock device state (strictly labeled as mock, never reported as physical hardware)
    this.mockTimer = null;
    this.mockState = null;
  }

  connectionState() {
    return {
      connected: this.connected,
      mode: this.mode,
      baudRate: this.baudRate,
      lastMessageAt: this.lastRxMs || null
    };
  }

  async connect(options = {}) {
    if (options.mock) {
      return this.connectMock(options);
    }
    if (options.baudRate) this.setBaudRate(options.baudRate);
    return this.connectWebSerial();
  }

  async publish(_topic, payload) {
    return this.sendCommand(String(payload || '').trim());
  }

  setBaudRate(baud) {
    if (Number.isFinite(baud) && baud > 0) this.baudRate = baud;
  }

  setTimeoutMs(ms) {
    if (Number.isFinite(ms) && ms >= 500) this.timeoutMs = ms;
  }

  async connectWebSerial() {
    if (!isWebSerialSupported()) {
      return {
        ok: false,
        error: 'Web Serial API tidak tersedia pada browser ini. Gunakan Chromium/Edge desktop atau aktifkan Mock Mode / Manual Log Import.'
      };
    }

    try {
      this.port = await navigator.serial.requestPort();
      await this.port.open({ baudRate: this.baudRate });
      this.mode = 'webserial';
      this.connected = true;
      this.lastRxMs = Date.now();
      this.writer = this.port.writable.getWriter();
      this.#startTimeoutMonitor();
      this.#startWebSerialReadLoop();
      this.onEvent({ type: 'connection', connected: true, mode: 'webserial', baudRate: this.baudRate });
      // Request identification only — NEVER send ARM or GO automatically
      await this.sendCommand('ID');
      return { ok: true, mode: 'webserial' };
    } catch (err) {
      this.connected = false;
      this.mode = 'offline';
      return { ok: false, error: err?.message || 'Gagal membuka port Web Serial.' };
    }
  }

  connectMock({ boardId = 'arduino-nano-atmega328p', mcu = 'ATmega328P', startX = 109, startY = 15, startYaw = 180 } = {}) {
    this.disconnect();
    this.mode = 'mock';
    this.connected = true;
    this.lastRxMs = Date.now();

    this.mockState = {
      boardId,
      mcu,
      tMs: 0,
      x: startX,
      y: startY,
      yaw: startYaw,
      frontCm: 48.5,
      lPwm: 0,
      rPwm: 0,
      navState: 0, // NAV_DISARMED
      armed: false,
      fault: 0,
      dropHeartbeats: false
    };

    this.onEvent({ type: 'connection', connected: true, mode: 'mock', baudRate: this.baudRate });
    this.#emitRxLine(`V1,ID,4.0.0-MOCK,${mcu},${boardId}`);
    this.#startTimeoutMonitor();

    this.mockTimer = setInterval(() => {
      if (!this.connected || this.mode !== 'mock' || !this.mockState) return;
      if (this.mockState.dropHeartbeats) return; // Allows testing communication timeout!

      this.mockState.tMs += 200;
      if (this.mockState.armed && this.mockState.navState === 3) {
        this.mockState.lPwm = 140;
        this.mockState.rPwm = 140;
        this.mockState.x = Math.max(17, this.mockState.x - 1.5);
      } else {
        this.mockState.lPwm = 0;
        this.mockState.rPwm = 0;
      }

      const s = this.mockState;
      this.#emitRxLine(
        `V1,TEL,${s.tMs},${s.x.toFixed(1)},${s.y.toFixed(1)},${s.yaw.toFixed(1)},${s.frontCm.toFixed(1)},${s.lPwm},${s.rPwm},${s.navState},${s.armed ? 1 : 0},${s.fault}`
      );
    }, 200);

    return { ok: true, mode: 'mock' };
  }

  simulateMockTimeout(enabled = true) {
    if (this.mockState) {
      this.mockState.dropHeartbeats = enabled;
    }
  }

  async sendCommand(cmd) {
    if (!this.connected) {
      return { ok: false, error: 'Tidak terhubung ke board.' };
    }
    const frame = encodeCommand(cmd);
    const clean = frame.trim();
    this.onEvent({ type: 'tx', raw: clean });

    if (this.mode === 'mock' && this.mockState) {
      this.#handleMockCommand(clean);
      return { ok: true };
    }

    if (this.mode === 'webserial' && this.writer) {
      const bytes = new TextEncoder().encode(frame);
      await this.writer.write(bytes);
      return { ok: true };
    }

    return { ok: false, error: 'Transport tidak aktif.' };
  }

  async disconnect() {
    this.#stopTimeoutMonitor();

    if (this.connected && this.mode === 'webserial' && this.writer) {
      try {
        // Safe stop before closing physical link
        await this.writer.write(new TextEncoder().encode('DISARM\n'));
      } catch {
        // Ignore write error if already physically unplugged
      }
    }

    if (this.mockTimer) {
      clearInterval(this.mockTimer);
      this.mockTimer = null;
    }

    this.readLoopActive = false;
    try {
      if (this.reader) { await this.reader.cancel(); this.reader.releaseLock(); }
    } catch { /* ignore */ }
    try {
      if (this.writer) { this.writer.releaseLock(); }
    } catch { /* ignore */ }
    try {
      if (this.port) { await this.port.close(); }
    } catch { /* ignore */ }

    this.reader = null;
    this.writer = null;
    this.port = null;
    this.mockState = null;

    const wasConnected = this.connected;
    this.connected = false;
    this.mode = 'offline';

    if (wasConnected) {
      this.onEvent({ type: 'connection', connected: false, mode: 'offline', baudRate: this.baudRate });
    }
  }

  #handleMockCommand(cmd) {
    const s = this.mockState;
    if (!s) return;
    if (cmd === 'ID') {
      this.#emitRxLine(`V1,ID,4.0.0-MOCK,${s.mcu},${s.boardId}`);
    } else if (cmd === 'PING') {
      this.#emitRxLine('V1,ACK,PING');
    } else if (cmd === 'STOP') {
      s.armed = false; s.lPwm = 0; s.rPwm = 0; s.fault = 1; s.navState = 5;
      this.#emitRxLine('V1,ACK,STOP');
      this.#emitRxLine(`V1,TEL,${s.tMs},${s.x.toFixed(1)},${s.y.toFixed(1)},${s.yaw.toFixed(1)},${s.frontCm.toFixed(1)},0,0,5,0,1`);
    } else if (cmd === 'DISARM') {
      s.armed = false; s.lPwm = 0; s.rPwm = 0; s.navState = 0;
      this.#emitRxLine('V1,ACK,DISARM');
    } else if (cmd === 'CLEAR_FAULT') {
      s.fault = 0; s.armed = false; s.navState = 0;
      this.#emitRxLine('V1,ACK,CLEAR_FAULT');
    } else if (cmd === 'ARM') {
      if (s.fault === 0) {
        s.armed = true; s.navState = 1;
        this.#emitRxLine('V1,ACK,ARM');
      } else {
        this.#emitRxLine('V1,ERR,1,FAULT_ACTIVE');
      }
    } else if (cmd === 'GO') {
      if (s.armed && s.fault === 0) {
        s.navState = 3;
        this.#emitRxLine('V1,ACK,GO');
      } else {
        this.#emitRxLine('V1,ERR,2,NOT_ARMED');
      }
    }
  }

  #emitRxLine(line) {
    this.lastRxMs = Date.now();
    const parsed = parseProtocolLine(line);
    this.onEvent({ type: 'rx', parsed, raw: line });
  }

  #startTimeoutMonitor() {
    this.#stopTimeoutMonitor();
    this.timeoutTimer = setInterval(() => {
      if (!this.connected) return;
      const silenceMs = Date.now() - this.lastRxMs;
      if (silenceMs > this.timeoutMs) {
        this.onEvent({
          type: 'timeout',
          silenceMs,
          message: `Communication timeout (${silenceMs} ms tanpa telemetri). Pastikan robot dalam kondisi safe-stop.`
        });
      }
    }, 500);
  }

  #stopTimeoutMonitor() {
    if (this.timeoutTimer) {
      clearInterval(this.timeoutTimer);
      this.timeoutTimer = null;
    }
  }

  async #startWebSerialReadLoop() {
    if (!this.port || !this.port.readable) return;
    this.readLoopActive = true;
    const decoder = new TextDecoder();
    this.reader = this.port.readable.getReader();

    try {
      while (this.readLoopActive) {
        const { value, done } = await this.reader.read();
        if (done) break;
        if (value) {
          this.rxBuffer += decoder.decode(value, { stream: true });
          const lines = this.rxBuffer.split(/\r?\n/);
          this.rxBuffer = lines.pop() || '';
          for (const ln of lines) {
            if (ln.trim()) this.#emitRxLine(ln);
          }
        }
      }
    } catch (err) {
      if (this.readLoopActive) {
        this.onEvent({ type: 'error', message: `Serial read error: ${err?.message || err}` });
      }
    }
  }
}
