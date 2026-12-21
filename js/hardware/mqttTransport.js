import { BaseTransportAdapter, TRANSPORT_MODES } from './transportInterface.js';
import {
  DEFAULT_EMQX_CONFIG,
  assertNoWildcardTopic,
  buildMissionTransferFrames,
  buildMqttTopics,
  buildWssUrl,
  computeMissionChecksum,
  createCommandEnvelope,
  generateClientId,
  getPublishOptionsForTopic,
  parseMqttAck,
  parseMqttStatus,
  parseMqttTelemetry,
  validateIncomingCommand
} from './mqttProtocol.js';

/**
 * Browser MQTT-over-WSS Wireless Transport (EMQX Cloud Serverless).
 *
 * Security & Safety Guarantees:
 *   - Credentials remain in private memory fields only; NEVER persisted to IndexedDB,
 *     localStorage, project JSON, reports, or console logs.
 *   - Never connects automatically on page load.
 *   - Never automatically sends ARM or GO upon connection or reconnection.
 *   - Never retains motor/motion commands (retain: false enforced).
 *   - Subscribes strictly to explicit device topics (no '#' wildcard).
 */

export function isWebSocketSupported() {
  return typeof WebSocket !== 'undefined';
}

export class MqttWirelessTransport extends BaseTransportAdapter {
  #password = null;

  constructor(options = {}) {
    super();
    this.onEvent = options.onEvent || (() => {});
    this.mqttLoader = options.mqttLoader || (() => import('../vendor/mqtt/mqtt.esm.js'));

    this.client = null;
    this.mode = TRANSPORT_MODES.OFFLINE;
    this.connected = false;
    this.authState = 'unauthenticated'; // 'unauthenticated' | 'authenticating' | 'authenticated' | 'failed'
    this.subscriptionState = 'unsubscribed'; // 'unsubscribed' | 'subscribing' | 'subscribed' | 'error'
    this.reconnectState = { attempts: 0, active: false, nextDelayMs: 0 };

    this.host = options.host || DEFAULT_EMQX_CONFIG.host;
    this.port = options.port || DEFAULT_EMQX_CONFIG.wsPort;
    this.path = options.path || DEFAULT_EMQX_CONFIG.wsPath;
    this.username = options.username || DEFAULT_EMQX_CONFIG.webUsername;
    this.robotId = options.robotId || DEFAULT_EMQX_CONFIG.robotId;
    this.clientId = null;
    this.topics = buildMqttTopics(this.robotId);

    // Seed sequence at 100ms resolution (fits 32-bit signed long on ESP32) so rapid reloads stay monotonic
    this.seq = Math.max(0, Math.floor(Date.now() / 100) - 17000000000);
    this.pendingAcks = new Map(); // cmdId -> { cmdId, cmd, seq, sentAt, timeoutMs, status, timer }
    this.completedAcks = new Map(); // cmdId -> { status, settledAt, ack }
    this.lastCommandState = null;
    this.defaultAckTimeoutMs = options.ackTimeoutMs ?? 3000;
    this.telemetryStaleMs = options.telemetryStaleMs ?? 3500;
    this.lastLatencyMs = null;
    this.lastMessageAt = null;
    this.lastTelemetryAt = null;
    this.lastTelemetry = null;
    this.lastStatus = null;
    this.reconnectTimer = null;
    this.manualDisconnect = false;
  }

  getTelemetryHealth(nowMs = Date.now()) {
    if (!this.lastTelemetryAt) return 'missing';
    return (nowMs - this.lastTelemetryAt <= this.telemetryStaleMs) ? 'fresh' : 'stale';
  }

  getDeviceState(nowMs = Date.now()) {
    if (!this.connected) return 'offline';
    const telHealth = this.getTelemetryHealth(nowMs);
    if (telHealth === 'fresh') return 'online';
    if (this.lastStatus) {
      if (!this.lastStatus.online) return 'offline';
      if (this.lastStatus.stale) return 'stale';
      return telHealth === 'stale' ? 'stale' : 'online';
    }
    return telHealth === 'stale' ? 'stale' : 'offline';
  }

  getBrokerState() {
    if (this.connected) return 'connected';
    if (this.reconnectState.active) return 'reconnecting';
    if (this.authState === 'authenticating') return 'connecting';
    return 'disconnected';
  }

  getRobotState() {
    if (!this.lastTelemetry) return 'UNKNOWN';
    if (this.lastTelemetry.fault === 'ESTOP') return 'ESTOP';
    return this.lastTelemetry.navState || (this.lastTelemetry.armed ? 'ARMED_IDLE' : 'DISARMED');
  }

  connectionState(nowMs = Date.now()) {
    const brokerState = this.getBrokerState();
    const telemetryHealth = this.getTelemetryHealth(nowMs);
    const deviceState = this.getDeviceState(nowMs);
    const robotState = this.getRobotState();
    // Deliberately excludes #password so credentials can never leak via state inspection
    return {
      connected: this.connected,
      mode: this.mode,
      host: this.host,
      port: this.port,
      path: this.path,
      robotId: this.robotId,
      username: this.username,
      clientId: this.clientId,
      authState: this.authState,
      subscriptionState: this.subscriptionState,
      brokerState,
      deviceState,
      telemetryHealth,
      robotState,
      reconnectAttempts: this.reconnectState.attempts,
      reconnecting: this.reconnectState.active,
      nextReconnectDelayMs: this.reconnectState.nextDelayMs,
      lastLatencyMs: this.lastLatencyMs,
      lastMessageAt: this.lastMessageAt,
      lastTelemetryAt: this.lastTelemetryAt,
      pendingAckCount: this.pendingAcks.size,
      lastCommandState: this.lastCommandState ? { ...this.lastCommandState } : null,
      deviceOnline: deviceState === 'online',
      deviceStatusStale: deviceState === 'stale' || Boolean(this.lastStatus?.stale)
    };
  }

  async connect({
    host = this.host,
    port = this.port,
    path = this.path,
    robotId = this.robotId,
    username = this.username,
    password = ''
  } = {}) {
    if (!isWebSocketSupported()) {
      const error = 'Browser ini tidak mendukung WebSocket (WSS) untuk koneksi MQTT.';
      this.#emit({ type: 'error', message: error });
      return { ok: false, error };
    }
    if (!String(username || '').trim()) {
      const error = 'Username MQTT wajib diisi sebelum menghubungkan ke broker.';
      return { ok: false, error };
    }
    if (!String(password || '')) {
      const error = 'Password MQTT wajib diisi di memori sesi (tidak disimpan ke disk).';
      return { ok: false, error };
    }

    await this.disconnect({ clearCredentials: false, silent: true });

    let wssUrl;
    try {
      this.host = String(host).trim();
      this.port = Number(port) || DEFAULT_EMQX_CONFIG.wsPort;
      this.path = String(path || DEFAULT_EMQX_CONFIG.wsPath);
      this.username = String(username).trim();
      this.topics = buildMqttTopics(robotId);
      this.robotId = this.topics.robotId;
      wssUrl = buildWssUrl({ host: this.host, port: this.port, path: this.path });
    } catch (err) {
      return { ok: false, error: err.message };
    }

    this.#password = String(password);
    this.clientId = generateClientId('astar_web', this.robotId);
    this.manualDisconnect = false;
    this.authState = 'authenticating';
    this.subscriptionState = 'unsubscribed';
    this.reconnectState = { attempts: 0, active: false, nextDelayMs: 0 };

    let mqttModule;
    try {
      mqttModule = await this.mqttLoader();
    } catch (err) {
      this.authState = 'failed';
      this.#password = null;
      return { ok: false, error: `Gagal memuat pustaka MQTT.js lokal: ${err.message}` };
    }

    const mqttApi = mqttModule?.default || mqttModule;
    if (typeof mqttApi?.connect !== 'function') {
      this.authState = 'failed';
      this.#password = null;
      return { ok: false, error: 'Bundel MQTT.js lokal tidak mengekspor connect().' };
    }

    return new Promise((resolve) => {
      let settled = false;
      const finish = (res) => {
        if (!settled) {
          settled = true;
          resolve(res);
        }
      };

      const client = mqttApi.connect(wssUrl, {
        clientId: this.clientId,
        username: this.username,
        password: this.#password,
        clean: true,
        keepalive: DEFAULT_EMQX_CONFIG.keepaliveSec,
        connectTimeout: 10000,
        // We manage exponential backoff reconnection explicitly for deterministic diagnostics
        reconnectPeriod: 0
      });

      this.client = client;

      client.on('connect', async () => {
        this.connected = true;
        this.mode = TRANSPORT_MODES.MQTT_WIRELESS;
        this.authState = 'authenticated';
        this.seq = Math.max(this.seq, Math.floor(Date.now() / 100) - 17000000000);
        this.reconnectState = { attempts: 0, active: false, nextDelayMs: 0 };
        this.#clearReconnectTimer();

        this.#emit({
          type: 'connection',
          connected: true,
          mode: this.mode,
          state: this.connectionState(),
          message: `Connected to ${this.host}:${this.port} as ${this.clientId} (robot ${this.robotId})`
        });

        await this.#subscribeRobotTopics();
        // Identify device only — NEVER send ARM or GO automatically
        await this.sendCommand('ID');
        finish({ ok: true, mode: this.mode, clientId: this.clientId });
      });

      client.on('message', (topic, payloadBuf, packet) => {
        const raw = typeof payloadBuf === 'string' ? payloadBuf : payloadBuf.toString('utf8');
        this.#handleIncomingMessage(topic, raw, Boolean(packet?.retain));
      });

      client.on('error', (err) => {
        const safeMsg = this.#sanitizeErrorMessage(err?.message || 'MQTT broker error');
        if (!this.connected) {
          this.authState = 'failed';
        }
        this.#emit({ type: 'error', message: safeMsg });
        this._emitError(new Error(safeMsg));
        finish({ ok: false, error: safeMsg });
      });

      client.on('close', () => {
        const wasConnected = this.connected;
        this.connected = false;
        this.subscriptionState = 'unsubscribed';
        this.#clearAllPendingAcks('cancelled', 'Koneksi broker terputus sebelum ACK diterima.');
        if (this.manualDisconnect) {
          this.mode = TRANSPORT_MODES.OFFLINE;
          this.authState = 'unauthenticated';
          return;
        }
        if (wasConnected) {
          this.#emit({
            type: 'connection',
            connected: false,
            mode: this.mode,
            state: this.connectionState(),
            message: 'MQTT connection closed unexpectedly. Scheduling exponential backoff reconnect.'
          });
          this.#scheduleReconnect();
        } else {
          finish({ ok: false, error: 'Koneksi MQTT WSS ditutup sebelum berhasil terhubung.' });
        }
      });
    });
  }

  async #subscribeRobotTopics() {
    this.subscriptionState = 'subscribing';
    const subTargets = [
      { topic: this.topics.telemetry, qos: 0 },
      { topic: this.topics.status, qos: 1 },
      { topic: this.topics.ack, qos: 1 },
      { topic: this.topics.event, qos: 1 }
    ];
    let allOk = true;
    for (const target of subTargets) {
      const res = await this.subscribe(target.topic, { qos: target.qos });
      if (!res.ok) allOk = false;
    }
    this.subscriptionState = allOk ? 'subscribed' : 'error';
    this.#emit({
      type: 'subscription',
      subscriptionState: this.subscriptionState,
      topics: subTargets.map((t) => t.topic)
    });
  }

  async subscribe(topic, options = { qos: 1 }) {
    assertNoWildcardTopic(topic);
    if (!this.client || !this.connected) {
      return { ok: false, error: 'MQTT client tidak terhubung.' };
    }
    return new Promise((resolve) => {
      this.client.subscribe(topic, { qos: options.qos ?? 1 }, (err) => {
        if (err) {
          resolve({ ok: false, error: this.#sanitizeErrorMessage(err.message) });
        } else {
          resolve({ ok: true, topic });
        }
      });
    });
  }

  async publish(topic, payload, options = { qos: 1, retain: false }) {
    assertNoWildcardTopic(topic);
    if (!this.client || !this.connected) {
      return { ok: false, error: 'MQTT client tidak terhubung.' };
    }
    const text = typeof payload === 'string' ? payload : JSON.stringify(payload);
    // Safety rule: NEVER retain commands published to /cmd
    const safeRetain = topic.endsWith('/cmd') ? false : Boolean(options.retain);
    const qos = options.qos ?? 1;
    return new Promise((resolve) => {
      this.client.publish(topic, text, { qos, retain: safeRetain }, (err) => {
        if (err) {
          resolve({ ok: false, error: this.#sanitizeErrorMessage(err.message) });
        } else {
          resolve({ ok: true, topic, qos, retain: safeRetain });
        }
      });
    });
  }

  async sendCommand(cmd, args = {}, {
    ttlMs = DEFAULT_EMQX_CONFIG.defaultTtlMs,
    ackTimeoutMs = this.defaultAckTimeoutMs
  } = {}) {
    if (!this.connected) {
      return { ok: false, error: 'MQTT tidak terhubung ke broker.' };
    }
    this.seq += 1;
    let envelope;
    try {
      envelope = createCommandEnvelope({ cmd, seq: this.seq, args, ttlMs });
    } catch (err) {
      return { ok: false, error: err.message };
    }

    const opts = getPublishOptionsForTopic('cmd');
    const serialized = JSON.stringify(envelope);
    const sentAt = Date.now();
    const resolvedTimeout = Math.max(250, Number(ackTimeoutMs) || this.defaultAckTimeoutMs);
    const timer = setTimeout(() => this.#handleAckTimeout(envelope.cmdId), resolvedTimeout);
    if (typeof timer?.unref === 'function') timer.unref();

    const pendingEntry = {
      cmdId: envelope.cmdId,
      cmd: envelope.cmd,
      seq: envelope.seq,
      sentAt,
      timeoutMs: resolvedTimeout,
      status: 'sending',
      timer
    };
    this.pendingAcks.set(envelope.cmdId, pendingEntry);
    if (envelope.cmd !== 'PING') {
      this.lastCommandState = {
        cmdId: envelope.cmdId,
        cmd: envelope.cmd,
        status: 'sending',
        latencyMs: null,
        code: 'SENDING',
        message: 'Menunggu ACK perangkat...',
        updatedAt: sentAt
      };
    }
    this.#emit({
      type: 'command_state',
      state: {
        cmdId: envelope.cmdId,
        cmd: envelope.cmd,
        status: 'sending',
        sentAt,
        timeoutMs: resolvedTimeout
      }
    });
    this.#emit({ type: 'tx', topic: this.topics.cmd, raw: serialized, envelope });

    const pub = await this.publish(this.topics.cmd, serialized, opts);
    if (!pub.ok) {
      clearTimeout(timer);
      this.pendingAcks.delete(envelope.cmdId);
      this.#recordCompletedAck(envelope.cmdId, 'rejected', null);
      if (envelope.cmd !== 'PING') {
        this.lastCommandState = {
          cmdId: envelope.cmdId,
          cmd: envelope.cmd,
          status: 'rejected',
          latencyMs: null,
          code: 'PUBLISH_FAILED',
          message: pub.error,
          updatedAt: Date.now()
        };
      }
      this.#emit({
        type: 'command_state',
        state: {
          cmdId: envelope.cmdId,
          cmd: envelope.cmd,
          status: 'rejected',
          code: 'PUBLISH_FAILED',
          message: pub.error
        }
      });
      return pub;
    }
    return {
      ok: true,
      published: true,
      ackPending: true,
      cmdId: envelope.cmdId,
      seq: envelope.seq,
      envelope
    };
  }

  #recordCompletedAck(cmdId, status, ack) {
    this.completedAcks.set(cmdId, { status, settledAt: Date.now(), ack });
    if (this.completedAcks.size > 64) {
      const oldestKey = this.completedAcks.keys().next().value;
      if (oldestKey !== undefined) this.completedAcks.delete(oldestKey);
    }
  }

  #handleAckTimeout(cmdId) {
    const pending = this.pendingAcks.get(cmdId);
    if (!pending) return;
    this.pendingAcks.delete(cmdId);
    this.#recordCompletedAck(cmdId, 'timeout', null);
    const now = Date.now();
    const state = {
      cmdId: pending.cmdId,
      cmd: pending.cmd,
      status: 'timeout',
      latencyMs: now - pending.sentAt,
      code: 'ACK_TIMEOUT',
      message: `Perangkat tidak merespons ACK dalam ${pending.timeoutMs} ms.`,
      updatedAt: now
    };
    if (pending.cmd !== 'PING') {
      this.lastCommandState = state;
    }
    this.#emit({ type: 'command_state', state });
  }

  #clearAllPendingAcks(status = 'cancelled', reason = 'Dibatalkan saat disconnect.') {
    const now = Date.now();
    for (const [cmdId, pending] of this.pendingAcks.entries()) {
      clearTimeout(pending.timer);
      this.#recordCompletedAck(cmdId, status, null);
      this.#emit({
        type: 'command_state',
        state: {
          cmdId: pending.cmdId,
          cmd: pending.cmd,
          status,
          latencyMs: now - pending.sentAt,
          code: status.toUpperCase(),
          message: reason,
          updatedAt: now
        }
      });
    }
    this.pendingAcks.clear();
  }

  async transferMission({ waypoints, startPose, forceOverwrite = false, ackTimeoutMs = 1500 }) {
    const plan = buildMissionTransferFrames({ waypoints, startPose, forceOverwrite });
    if (!plan.ok) return plan;
    const sentCmdIds = [];
    for (const frame of plan.frames) {
      const ackPromise = this.#waitForAck(ackTimeoutMs);
      const res = await this.sendCommand(frame.cmd, frame.args, { ttlMs: 8000 });
      if (!res.ok) {
        ackPromise.cancel();
        return { ok: false, error: res.error, missionId: plan.missionId };
      }
      sentCmdIds.push(res.cmdId);
      // Pace frames to protect PubSubClient's shared RX/TX packet buffer on ESP32
      const ack = await ackPromise.wait(res.cmdId);
      if (ack && !ack.ok) {
        return { ok: false, error: `${ack.code}: ${ack.message}`, missionId: plan.missionId };
      }
    }
    return {
      ok: true,
      missionId: plan.missionId,
      totalWaypoints: plan.totalWaypoints,
      totalChunks: plan.totalChunks,
      checksum: plan.checksum,
      cmdIds: sentCmdIds
    };
  }

  #waitForAck(timeoutMs) {
    let settled = false;
    let timer = null;
    let targetCmdId = null;
    let resolver = null;

    const unsub = this.onMessage((msg) => {
      if (settled || msg.topic !== this.topics.ack) return;
      const parsed = parseMqttAck(msg.raw);
      if (parsed.ok && (!targetCmdId || parsed.ack.cmdId === targetCmdId)) {
        settled = true;
        if (timer) clearTimeout(timer);
        unsub();
        resolver?.(parsed.ack);
      }
    });

    return {
      wait: (cmdId) => {
        targetCmdId = cmdId;
        return new Promise((resolve) => {
          resolver = resolve;
          timer = setTimeout(() => {
            if (!settled) {
              settled = true;
              unsub();
              resolve(null);
            }
          }, timeoutMs);
        });
      },
      cancel: () => {
        settled = true;
        if (timer) clearTimeout(timer);
        unsub();
      }
    };
  }

  async disconnect({ clearCredentials = true, sendSafeDisarm = true, silent = false } = {}) {
    this.manualDisconnect = true;
    this.#clearReconnectTimer();

    if (this.connected && sendSafeDisarm) {
      try {
        await this.sendCommand('DISARM');
      } catch {
        // Ignore publish error during teardown
      }
    }

    if (this.client) {
      try {
        this.client.end(true);
      } catch {
        // Ignore close errors
      }
      this.client = null;
    }

    if (clearCredentials) {
      this.#password = null;
    }

    const wasConnected = this.connected || this.mode !== TRANSPORT_MODES.OFFLINE;
    this.connected = false;
    this.mode = TRANSPORT_MODES.OFFLINE;
    this.authState = 'unauthenticated';
    this.subscriptionState = 'unsubscribed';
    this.reconnectState = { attempts: 0, active: false, nextDelayMs: 0 };
    this.#clearAllPendingAcks('cancelled', 'Koneksi MQTT diputus sebelum ACK diterima.');
    this.lastTelemetry = null;
    this.lastTelemetryAt = null;
    this.lastStatus = null;

    if (wasConnected && !silent) {
      this.#emit({
        type: 'connection',
        connected: false,
        mode: TRANSPORT_MODES.OFFLINE,
        state: this.connectionState(),
        message: 'Disconnected from MQTT broker (safe-stop, memory credentials cleared).'
      });
    }
    return { ok: true };
  }

  #handleIncomingMessage(topic, raw, retained) {
    this.lastMessageAt = Date.now();
    this._emitMessage({ topic, raw, retained, receivedAt: this.lastMessageAt });

    if (topic === this.topics.telemetry) {
      const res = parseMqttTelemetry(raw, 'mqtt_hardware');
      if (res.ok) {
        this.lastTelemetry = res.telemetry;
        this.lastTelemetryAt = Date.now();
        this.#emit({ type: 'rx', topic, raw, parsed: res.telemetry });
      } else {
        this.#emit({ type: 'error', message: `Malformed telemetry: ${res.error}` });
      }
      return;
    }

    if (topic === this.topics.ack) {
      const res = parseMqttAck(raw);
      if (!res.ok) {
        this.#emit({ type: 'error', message: `Malformed ACK: ${res.error}` });
        return;
      }
      const { ack } = res;
      const pending = this.pendingAcks.get(ack.cmdId);
      if (pending) {
        clearTimeout(pending.timer);
        const latencyMs = Math.max(0, Date.now() - pending.sentAt);
        this.lastLatencyMs = latencyMs;
        this.pendingAcks.delete(ack.cmdId);
        const status = ack.ok ? 'acknowledged' : 'rejected';
        this.#recordCompletedAck(ack.cmdId, status, ack);
        const cmdState = {
          cmdId: ack.cmdId,
          cmd: ack.cmd || pending.cmd,
          status,
          latencyMs,
          code: ack.code,
          message: ack.message,
          updatedAt: Date.now()
        };
        if (pending.cmd !== 'PING' || !ack.ok) {
          this.lastCommandState = cmdState;
        }
        this.#emit({ type: 'command_state', state: cmdState });
        this.#emit({
          type: 'ack',
          topic,
          raw,
          parsed: ack,
          latencyMs
        });
        return;
      }

      const prev = this.completedAcks.get(ack.cmdId);
      if (prev) {
        if (prev.status === 'timeout') {
          this.#emit({
            type: 'late_ack',
            topic,
            raw,
            parsed: ack,
            message: `ACK terlambat diterima untuk ${ack.cmdId} (${ack.code}) setelah timeout.`
          });
        } else {
          this.#emit({
            type: 'duplicate_ack',
            topic,
            raw,
            parsed: ack,
            message: `ACK duplikat diabaikan untuk ${ack.cmdId} (${ack.code}).`
          });
        }
        return;
      }

      // Unsolicited/unknown cmdId ACK (e.g. from another client or before local tracking)
      this.#emit({
        type: 'ack',
        topic,
        raw,
        parsed: ack,
        latencyMs: null,
        unmatched: true
      });
      return;
    }

    if (topic === this.topics.status) {
      const res = parseMqttStatus(raw, { nowMs: Date.now() });
      if (res.ok) {
        this.lastStatus = res.status;
        this.#emit({
          type: 'status',
          topic,
          raw,
          retained,
          parsed: res.status
        });
        if (res.status.mcu && res.status.board) {
          this.#emit({
            type: 'rx',
            topic,
            raw,
            parsed: {
              type: 'id',
              mcu: res.status.mcu,
              board: res.status.board,
              fwVersion: res.status.fwVersion || 'unknown'
            }
          });
        }
      }
      return;
    }

    if (topic === this.topics.event) {
      let parsed = null;
      try { parsed = JSON.parse(raw); } catch { parsed = { raw }; }
      this.#emit({ type: 'device_event', topic, raw, parsed });
    }
  }

  #scheduleReconnect() {
    if (this.manualDisconnect || !this.#password) return;
    this.reconnectState.attempts += 1;
    const delayMs = Math.min(30000, 1000 * Math.pow(2, this.reconnectState.attempts - 1));
    this.reconnectState.active = true;
    this.reconnectState.nextDelayMs = delayMs;

    this.#emit({
      type: 'reconnect',
      attempts: this.reconnectState.attempts,
      delayMs,
      message: `Reconnecting in ${(delayMs / 1000).toFixed(0)}s (attempt ${this.reconnectState.attempts})...`
    });

    this.#clearReconnectTimer();
    this.reconnectTimer = setTimeout(() => {
      if (this.manualDisconnect || !this.#password) return;
      this.connect({
        host: this.host,
        port: this.port,
        path: this.path,
        robotId: this.robotId,
        username: this.username,
        password: this.#password
      });
    }, delayMs);
  }

  #clearReconnectTimer() {
    if (this.reconnectTimer) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
  }

  #sanitizeErrorMessage(msg) {
    let clean = String(msg || 'Unknown MQTT error');
    if (this.#password) {
      clean = clean.split(this.#password).join('[REDACTED]');
    }
    return clean;
  }

  #emit(evt) {
    this.onEvent(evt);
  }
}

/**
 * Offline Mock MQTT Transport & Simulated ESP32 Device.
 * Implements the exact v1 MQTT protocol, strict validation (sequence, duplicate, TTL, args),
 * chunked mission transfer with active-mission protection, and local safety rules.
 * Strictly classified as dataSource: 'mock' — never reported as physical hardware.
 */
export class MockMqttTransport extends BaseTransportAdapter {
  constructor(options = {}) {
    super();
    this.onEvent = options.onEvent || (() => {});
    this.mode = TRANSPORT_MODES.OFFLINE;
    this.connected = false;
    this.robotId = options.robotId || DEFAULT_EMQX_CONFIG.robotId;
    this.topics = buildMqttTopics(this.robotId);
    this.clientId = null;
    this.host = options.host || DEFAULT_EMQX_CONFIG.host;
    this.port = options.port || DEFAULT_EMQX_CONFIG.wsPort;
    this.username = options.username || DEFAULT_EMQX_CONFIG.webUsername;

    this.seq = 0;
    this.lastSeqReceived = 0;
    this.seenCmdIds = new Set();
    this.lastLatencyMs = 12;
    this.lastMessageAt = null;
    this.lastTelemetryAt = null;
    this.lastCommandState = null;
    this.telemetryStaleMs = options.telemetryStaleMs ?? 3500;
    this.telemetryTimer = null;
    this.subscriptions = new Set();

    this.device = null;
  }

  connectionState(nowMs = Date.now()) {
    const telemetryHealth = !this.lastTelemetryAt
      ? 'missing'
      : ((nowMs - this.lastTelemetryAt <= this.telemetryStaleMs) ? 'fresh' : 'stale');
    const robotState = !this.device
      ? 'UNKNOWN'
      : (this.device.fault === 'ESTOP' ? 'ESTOP' : this.device.navState);
    return {
      connected: this.connected,
      mode: this.mode,
      host: `${this.host} (MOCK)`,
      port: this.port,
      robotId: this.robotId,
      username: this.username,
      clientId: this.clientId,
      authState: this.connected ? 'authenticated' : 'unauthenticated',
      subscriptionState: this.connected ? 'subscribed' : 'unsubscribed',
      brokerState: this.connected ? 'connected' : 'disconnected',
      deviceState: this.connected ? 'online' : 'offline',
      telemetryHealth: this.connected ? telemetryHealth : 'missing',
      robotState,
      reconnectAttempts: 0,
      reconnecting: false,
      nextReconnectDelayMs: 0,
      lastLatencyMs: this.connected ? this.lastLatencyMs : null,
      lastMessageAt: this.lastMessageAt,
      lastTelemetryAt: this.lastTelemetryAt,
      pendingAckCount: 0,
      lastCommandState: this.lastCommandState ? { ...this.lastCommandState } : null,
      deviceOnline: this.connected,
      deviceStatusStale: false
    };
  }

  async connect({
    robotId = this.robotId,
    boardId = 'esp32-devkit-v1',
    mcu = 'ESP32',
    startX = 109,
    startY = 15,
    startYaw = 180,
    telemetryIntervalMs = 250
  } = {}) {
    await this.disconnect({ silent: true });
    this.topics = buildMqttTopics(robotId);
    this.robotId = this.topics.robotId;
    this.clientId = generateClientId('astar_web_mock', this.robotId);
    this.connected = true;
    this.mode = TRANSPORT_MODES.MOCK_MQTT;
    this.lastSeqReceived = 0;
    this.seenCmdIds.clear();
    this.subscriptions = new Set([
      this.topics.telemetry,
      this.topics.status,
      this.topics.ack,
      this.topics.event
    ]);

    this.device = {
      mcu,
      board: boardId,
      fwVersion: '4.1.0-MQTT-MOCK',
      tMs: 0,
      xCm: startX,
      yCm: startY,
      yawDeg: startYaw,
      leftCm: 38.0,
      frontCm: 46.0,
      obstacleStopCm: 10.0,
      obstacleBackupTriggerCm: 5.0,
      obstacleBackupDistanceCm: 2.0,
      straightCmPerSec: 23.0,
      tuning: { kickPwm: 155, cruisePwm: 115, turnScale: 0.6, turnMinPwm: 115, turnMaxPwm: 120 },
      savedPreset: null,
      backupDistanceCm: 0.0,
      stageIndex: 0,
      stageCount: 0,
      postBackupProbe: false,
      rightCm: 41.0,
      lPwm: 0,
      rPwm: 0,
      encLeftTicks: 0,
      encRightTicks: 0,
      imuOk: true,
      navState: 'DISARMED',
      armed: false,
      fault: 'NONE',
      activeMission: null,
      stagingMission: null,
      pendingPoseCorrection: null
    };

    this.onEvent({
      type: 'connection',
      connected: true,
      mode: this.mode,
      state: this.connectionState(),
      message: `Connected to Mock MQTT Broker (robot ${this.robotId}, DATA: MOCK)`
    });

    this.#emitStatus(true, 'boot');
    this.#emitTelemetry();

    if (telemetryIntervalMs > 0) {
      this.telemetryTimer = setInterval(() => {
        if (!this.connected || !this.device) return;
        this.device.tMs += telemetryIntervalMs;
        if (this.device.armed && this.device.navState === 'MOVING') {
          this.device.lPwm = 145;
          this.device.rPwm = 145;
          this.device.xCm = Math.max(15, this.device.xCm - 1.2);
          this.device.encLeftTicks += 12;
          this.device.encRightTicks += 12;
        } else {
          this.device.lPwm = 0;
          this.device.rPwm = 0;
        }
        this.#emitTelemetry();
      }, telemetryIntervalMs);
    }

    return { ok: true, mode: this.mode, clientId: this.clientId };
  }

  async subscribe(topic) {
    assertNoWildcardTopic(topic);
    this.subscriptions.add(topic);
    return { ok: true, topic };
  }

  async publish(topic, payload, options = { qos: 1, retain: false }) {
    assertNoWildcardTopic(topic);
    if (!this.connected) return { ok: false, error: 'Mock MQTT not connected.' };
    if (topic === this.topics.cmd) {
      const text = typeof payload === 'string' ? payload : JSON.stringify(payload);
      return this.#processDeviceCommand(text);
    }
    return { ok: true, topic, qos: options.qos ?? 1, retain: Boolean(options.retain) };
  }

  async sendCommand(cmd, args = {}, { ttlMs = DEFAULT_EMQX_CONFIG.defaultTtlMs, issuedAt = Date.now(), cmdId = null, seq = null } = {}) {
    if (!this.connected) {
      return { ok: false, error: 'Mock MQTT tidak terhubung.' };
    }
    const resolvedSeq = seq ?? (++this.seq);
    const envelope = createCommandEnvelope({ cmd, seq: resolvedSeq, args, ttlMs, issuedAt, cmdId });
    const raw = JSON.stringify(envelope);
    this.onEvent({ type: 'tx', topic: this.topics.cmd, raw, envelope });
    const deviceRes = this.#processDeviceCommand(raw);
    const cmdStatus = deviceRes.ok ? 'acknowledged' : 'rejected';
    if (envelope.cmd !== 'PING' || !deviceRes.ok) {
      this.lastCommandState = {
        cmdId: envelope.cmdId,
        cmd: envelope.cmd,
        status: cmdStatus,
        latencyMs: this.lastLatencyMs,
        code: deviceRes.ack?.code || (deviceRes.ok ? 'OK' : 'REJECTED'),
        message: deviceRes.ack?.message || deviceRes.error || '',
        updatedAt: Date.now()
      };
    }
    this.onEvent({ type: 'command_state', state: this.lastCommandState });
    return { ok: deviceRes.ok, cmdId: envelope.cmdId, seq: envelope.seq, ack: deviceRes.ack, error: deviceRes.error };
  }

  async transferMission({ waypoints, startPose, forceOverwrite = false }) {
    const plan = buildMissionTransferFrames({ waypoints, startPose, forceOverwrite });
    if (!plan.ok) return plan;
    for (const frame of plan.frames) {
      const res = await this.sendCommand(frame.cmd, frame.args);
      if (!res.ok) return { ok: false, error: res.error || res.ack?.message, missionId: plan.missionId };
    }
    return {
      ok: true,
      missionId: plan.missionId,
      totalWaypoints: plan.totalWaypoints,
      totalChunks: plan.totalChunks,
      checksum: plan.checksum
    };
  }

  async disconnect({ silent = false } = {}) {
    if (this.telemetryTimer) {
      clearInterval(this.telemetryTimer);
      this.telemetryTimer = null;
    }
    if (this.device) {
      // Safe stop on disconnect; reconnection never resumes movement
      this.device.armed = false;
      this.device.lPwm = 0;
      this.device.rPwm = 0;
      this.device.navState = 'DISARMED';
    }
    const wasConnected = this.connected;
    this.connected = false;
    this.mode = TRANSPORT_MODES.OFFLINE;
    this.subscriptions.clear();

    if (wasConnected && !silent) {
      this.onEvent({
        type: 'connection',
        connected: false,
        mode: TRANSPORT_MODES.OFFLINE,
        state: this.connectionState(),
        message: 'Disconnected from Mock MQTT broker (safe-stop).'
      });
    }
    return { ok: true };
  }

  #processDeviceCommand(rawJson) {
    const check = validateIncomingCommand(rawJson, {
      nowMs: Date.now(),
      lastSeq: this.lastSeqReceived,
      seenCmdIds: this.seenCmdIds
    });

    if (!check.ok) {
      let cmdId = 'unknown';
      try { cmdId = JSON.parse(rawJson)?.cmdId || 'unknown'; } catch { /* ignore */ }
      const ack = this.#emitAck(cmdId, 'REJECTED', false, check.code, check.error);
      return { ok: false, error: check.error, ack };
    }

    const { cmdId, cmd, seq, args } = check.command;
    this.lastSeqReceived = seq;
    this.seenCmdIds.add(cmdId);
    const d = this.device;

    if (cmd === 'ID') {
      this.#emitStatus(true, 'id_request');
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'OK', `${d.mcu}/${d.board} FW ${d.fwVersion}`) };
    }
    if (cmd === 'PING') {
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'PONG', 'alive') };
    }
    if (cmd === 'E-STOP' || cmd === 'STOP') {
      d.armed = false; d.lPwm = 0; d.rPwm = 0; d.fault = 'ESTOP'; d.navState = 'FAULT_STOP';
      this.#emitTelemetry();
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'ESTOP_ACTIVE', 'Motors halted immediately.') };
    }
    if (cmd === 'DISARM') {
      d.armed = false; d.lPwm = 0; d.rPwm = 0; d.navState = 'DISARMED';
      this.#emitTelemetry();
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'DISARMED', 'Motors disarmed.') };
    }
    if (cmd === 'CLEAR_FAULT') {
      d.fault = 'NONE'; d.armed = false; d.navState = 'DISARMED';
      this.#emitTelemetry();
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'FAULT_CLEARED', 'Fault cleared; robot remains disarmed.') };
    }
    if (cmd === 'CALIBRATE_IMU') {
      if (d.navState === 'MOVING' || d.navState === 'TURNING' || d.navState === 'MANUAL') {
        return { ok: false, error: 'ROBOT_MOVING', ack: this.#emitAck(cmdId, cmd, false, 'ROBOT_MOVING', 'Stop robot before IMU calibration.') };
      }
      const targetYaw = Number.isFinite(Number(args?.targetYawDeg)) ? Number(args.targetYawDeg) : 180.0;
      d.yawDeg = targetYaw;
      d.imuOk = true;
      this.#emitTelemetry();
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'IMU_CALIBRATED', `IMU zeroed to ${targetYaw.toFixed(1)} deg.`) };
    }
    if (cmd === 'RESET_ENC') {
      if (d.navState === 'MOVING' || d.navState === 'TURNING' || d.navState === 'MANUAL') {
        return { ok: false, error: 'ROBOT_MOVING', ack: this.#emitAck(cmdId, cmd, false, 'ROBOT_MOVING', 'Stop robot before resetting encoders.') };
      }
      d.encLeftTicks = 0;
      d.encRightTicks = 0;
      this.#emitTelemetry();
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'ENC_RESET', 'Encoder ticks reset to 0.') };
    }
    if (cmd === 'SET_SPEED') {
      if (d.navState === 'MOVING' || d.navState === 'TURNING' || d.navState === 'MANUAL') {
        return { ok: false, error: 'ROBOT_MOVING', ack: this.#emitAck(cmdId, cmd, false, 'ROBOT_MOVING', 'Stop robot before changing straight speed.') };
      }
      const cmPerSec = Number(args?.cmPerSec);
      if (!Number.isFinite(cmPerSec) || cmPerSec < 5 || cmPerSec > 120) {
        return { ok: false, error: 'INVALID_SPEED', ack: this.#emitAck(cmdId, cmd, false, 'INVALID_SPEED', 'cmPerSec must be in [5, 120].') };
      }
      d.straightCmPerSec = Number(cmPerSec.toFixed(1));
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'SPEED_OK', `Straight speed set to ${d.straightCmPerSec} cm/s.`) };
    }
    if (cmd === 'SET_OBSTACLE_STOP') {
      if (d.navState === 'MOVING' || d.navState === 'TURNING' || d.navState === 'BACKUP' || d.navState === 'MANUAL') {
        return { ok: false, error: 'ROBOT_MOVING', ack: this.#emitAck(cmdId, cmd, false, 'ROBOT_MOVING', 'Stop robot before changing the ultrasonic halt distance.') };
      }
      const stopCm = Number(args?.stopCm);
      if (!Number.isFinite(stopCm) || stopCm < 1 || stopCm > 50 || Math.abs(stopCm * 2 - Math.round(stopCm * 2)) > 1e-6) {
        return { ok: false, error: 'INVALID_OBSTACLE_STOP', ack: this.#emitAck(cmdId, cmd, false, 'INVALID_OBSTACLE_STOP', 'stopCm must be in [1, 50].') };
      }
      d.obstacleStopCm = Number(stopCm.toFixed(1));
      this.#emitTelemetry();
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'OBSTACLE_STOP_OK', `Front ultrasonic halt distance set to ${d.obstacleStopCm.toFixed(1)} cm.`) };
    }
    if (cmd === 'SET_BACKUP_TRIGGER') {
      if (d.navState === 'MOVING' || d.navState === 'TURNING' || d.navState === 'BACKUP' || d.navState === 'MANUAL') {
        return { ok: false, error: 'ROBOT_MOVING', ack: this.#emitAck(cmdId, cmd, false, 'ROBOT_MOVING', 'Stop robot before changing the reverse trigger distance.') };
      }
      const backupCm = Number(args?.backupCm);
      if (!Number.isFinite(backupCm) || backupCm < 1 || backupCm > 30 || Math.abs(backupCm * 2 - Math.round(backupCm * 2)) > 1e-6) {
        return { ok: false, error: 'INVALID_BACKUP_TRIGGER', ack: this.#emitAck(cmdId, cmd, false, 'INVALID_BACKUP_TRIGGER', 'backupCm must be in [1, 30].') };
      }
      d.obstacleBackupTriggerCm = Number(backupCm.toFixed(1));
      this.#emitTelemetry();
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'BACKUP_TRIGGER_OK', `Reverse trigger set to ${d.obstacleBackupTriggerCm.toFixed(1)} cm.`) };
    }
    if (cmd === 'SET_BACKUP_DISTANCE') {
      if (d.navState === 'MOVING' || d.navState === 'TURNING' || d.navState === 'BACKUP' || d.navState === 'MANUAL') {
        return { ok: false, error: 'ROBOT_MOVING', ack: this.#emitAck(cmdId, cmd, false, 'ROBOT_MOVING', 'Stop robot before changing the reverse travel distance.') };
      }
      const distanceCm = Number(args?.distanceCm);
      if (!Number.isFinite(distanceCm) || distanceCm < 2 || distanceCm > 18 || Math.abs(distanceCm * 2 - Math.round(distanceCm * 2)) > 1e-6) {
        return { ok: false, error: 'INVALID_BACKUP_DISTANCE', ack: this.#emitAck(cmdId, cmd, false, 'INVALID_BACKUP_DISTANCE', 'distanceCm must be in [2, 18].') };
      }
      d.obstacleBackupDistanceCm = Number(distanceCm.toFixed(1));
      this.#emitTelemetry();
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'BACKUP_DISTANCE_OK', `Reverse travel target set to ${d.obstacleBackupDistanceCm.toFixed(1)} cm.`) };
    }
    if (cmd === 'SET_TUNING') {
      if (d.navState === 'MOVING' || d.navState === 'TURNING' || d.navState === 'MANUAL') {
        return { ok: false, error: 'ROBOT_MOVING', ack: this.#emitAck(cmdId, cmd, false, 'ROBOT_MOVING', 'Stop robot before updating motor tuning.') };
      }
      d.tuning = {
        kickPwm: Number(args.kickPwm),
        cruisePwm: Number(args.cruisePwm),
        turnScale: Number(Number(args.turnScale).toFixed(2)),
        turnMinPwm: Number(args.turnMinPwm),
        turnMaxPwm: Number(args.turnMaxPwm)
      };
      const t = d.tuning;
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'TUNING_OK', `kick=${t.kickPwm} cruise=${t.cruisePwm} scale=${t.turnScale} turn=${t.turnMinPwm}-${t.turnMaxPwm}`) };
    }
    if (cmd === 'SAVE_PRESET') {
      if (d.navState === 'MOVING' || d.navState === 'TURNING' || d.navState === 'BACKUP' || d.navState === 'MANUAL') {
        return { ok: false, error: 'ROBOT_MOVING', ack: this.#emitAck(cmdId, cmd, false, 'ROBOT_MOVING', 'Stop robot before saving preset to NVS.') };
      }
      d.savedPreset = {
        straightCmPerSec: d.straightCmPerSec,
        obstacleStopCm: d.obstacleStopCm,
        obstacleBackupTriggerCm: d.obstacleBackupTriggerCm,
        obstacleBackupDistanceCm: d.obstacleBackupDistanceCm,
        ...(d.tuning || {})
      };
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'PRESET_SAVED', 'Active tuning preset saved permanently to NVS.') };
    }
    if (cmd === 'PLAN_ONBOARD') {
      if (d.navState === 'MOVING' || d.navState === 'TURNING' || d.navState === 'BACKUP' || d.navState === 'MANUAL') {
        return { ok: false, error: 'ROBOT_MOVING', ack: this.#emitAck(cmdId, cmd, false, 'ROBOT_MOVING', 'Stop robot before running onboard A*.') };
      }
      const goalKey = String(args?.goal || 'g1').toLowerCase() === 'g2' ? 'g2' : 'g1';
      const wps = goalKey === 'g2'
        ? [[75, 15], [75, 53], [105, 53], [105, 107]]
        : [[75, 15], [75, 53], [105, 53], [105, 107], [17, 107]];
      const distCm = goalKey === 'g2' ? 156.0 : 244.0;
      const expanded = goalKey === 'g2' ? 412 : 684;
      const elapsedMs = goalKey === 'g2' ? 14 : 22;
      const wpList = wps.map(([x, y]) => `(${x},${y})`).join('->');
      const summary = `goal=${goalKey.toUpperCase()} wps=${wps.length} dist=${distCm.toFixed(1)}cm exp=${expanded} t=${elapsedMs}ms path=${wpList}`;
      d.missionId = `onboard-${goalKey}`;
      d.stageCount = wps.length;
      d.stageIndex = 0;
      this.onEvent({
        type: 'event',
        topic: this.topics.event,
        raw: JSON.stringify({ v: '1.0', event: 'ONBOARD_PLAN', detail: summary, tMs: Date.now() }),
        parsed: { type: 'event', event: 'ONBOARD_PLAN', detail: summary, tMs: Date.now() }
      });
      this.#emitTelemetry();
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'ONBOARD_PLAN_OK', summary) };
    }
    if (cmd === 'QUEUE_POSE_CORRECTION') {
      if (d.navState !== 'TURNING') {
        return { ok: false, error: 'NOT_TURNING', ack: this.#emitAck(cmdId, cmd, false, 'NOT_TURNING', 'Pose correction is accepted only during a navigation pivot.') };
      }
      if (d.pendingPoseCorrection) {
        return { ok: false, error: 'CORRECTION_PENDING', ack: this.#emitAck(cmdId, cmd, false, 'CORRECTION_PENDING', 'A pose correction is already queued for this turn.') };
      }
      d.pendingPoseCorrection = { dxCm: Number(args.dxCm), dyCm: Number(args.dyCm) };
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'CORRECTION_QUEUED', 'Pose correction queued for the next straight segment.') };
    }
    if (cmd === 'SET_POSE') {
      if (d.navState === 'MOVING' || d.navState === 'TURNING' || d.navState === 'MANUAL') {
        return { ok: false, error: 'ROBOT_MOVING', ack: this.#emitAck(cmdId, cmd, false, 'ROBOT_MOVING', 'Stop robot before syncing pose.') };
      }
      d.xCm = Number(Number(args.xCm).toFixed(1));
      d.yCm = Number(Number(args.yCm).toFixed(1));
      this.#emitTelemetry();
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'POSE_OK', `Pose set to (${d.xCm}, ${d.yCm}) cm`) };
    }
    if (cmd === 'ARM') {
      if (d.fault !== 'NONE') {
        return { ok: false, error: 'FAULT_ACTIVE', ack: this.#emitAck(cmdId, cmd, false, 'FAULT_ACTIVE', 'Cannot ARM while fault is active.') };
      }
      d.armed = true; d.navState = 'ARMED_IDLE';
      this.#emitTelemetry();
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'ARMED', 'Robot armed (idle).') };
    }
    if (cmd === 'GO') {
      if (!d.armed || d.fault !== 'NONE') {
        return { ok: false, error: 'NOT_ARMED', ack: this.#emitAck(cmdId, cmd, false, 'NOT_ARMED', 'GO requires ARMED state with no fault.') };
      }
      d.navState = 'MOVING';
      this.#emitTelemetry();
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'NAV_STARTED', 'Local navigation started.') };
    }
    if (cmd === 'MANUAL') {
      if (!d.armed || d.fault !== 'NONE') {
        return { ok: false, error: 'NOT_ARMED', ack: this.#emitAck(cmdId, cmd, false, 'NOT_ARMED', 'MANUAL requires ARMED state with no fault.') };
      }
      d.lPwm = args.lPwm;
      d.rPwm = args.rPwm;
      d.navState = (args.lPwm === 0 && args.rPwm === 0) ? 'ARMED_IDLE' : 'MANUAL';
      this.#emitTelemetry();
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'MANUAL_OK', `L=${args.lPwm} R=${args.rPwm}`) };
    }
    if (cmd === 'MISSION_BEGIN') {
      if ((d.navState === 'MOVING' || d.navState === 'TURNING' || d.navState === 'MANUAL') && !args.forceOverwrite) {
        return { ok: false, error: 'MISSION_ACTIVE', ack: this.#emitAck(cmdId, cmd, false, 'MISSION_ACTIVE', 'Cannot overwrite active mission without explicit authorization.') };
      }
      d.stagingMission = {
        missionId: args.missionId,
        totalWaypoints: args.totalWaypoints,
        totalChunks: args.totalChunks,
        nextChunk: 0,
        chunks: new Map()
      };
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'MISSION_READY', `Staging ${args.missionId}`) };
    }
    if (cmd === 'MISSION_CHUNK') {
      if (!d.stagingMission || d.stagingMission.missionId !== args.missionId) {
        return { ok: false, error: 'MISSION_ID_MISMATCH', ack: this.#emitAck(cmdId, cmd, false, 'MISSION_ID_MISMATCH', 'Unknown or mismatched missionId.') };
      }
      if (args.chunkIndex !== d.stagingMission.nextChunk || args.chunkIndex >= d.stagingMission.totalChunks) {
        return { ok: false, error: 'INVALID_CHUNK_ORDER', ack: this.#emitAck(cmdId, cmd, false, 'INVALID_CHUNK_ORDER', `Expected chunk ${d.stagingMission.nextChunk}, got ${args.chunkIndex}.`) };
      }
      d.stagingMission.chunks.set(args.chunkIndex, args.waypoints);
      d.stagingMission.nextChunk += 1;
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'CHUNK_OK', `Chunk ${args.chunkIndex + 1}/${d.stagingMission.totalChunks}`) };
    }
    if (cmd === 'MISSION_COMMIT') {
      if (!d.stagingMission || d.stagingMission.missionId !== args.missionId) {
        return { ok: false, error: 'NO_STAGING_MISSION', ack: this.#emitAck(cmdId, cmd, false, 'NO_STAGING_MISSION', 'Unknown missionId.') };
      }
      const allWps = [];
      for (let i = 0; i < d.stagingMission.totalChunks; i++) {
        const c = d.stagingMission.chunks.get(i);
        if (!c) {
          return { ok: false, error: 'MISSING_CHUNK', ack: this.#emitAck(cmdId, cmd, false, 'MISSING_CHUNK', `Missing chunk ${i}.`) };
        }
        allWps.push(...c);
      }
      const expected = computeMissionChecksum(allWps);
      if (expected !== args.checksum || allWps.length !== d.stagingMission.totalWaypoints) {
        return { ok: false, error: 'CHECKSUM_MISMATCH', ack: this.#emitAck(cmdId, cmd, false, 'CHECKSUM_MISMATCH', 'Mission checksum verification failed.') };
      }
      d.activeMission = { missionId: args.missionId, waypoints: allWps };
      d.stagingMission = null;
      return { ok: true, ack: this.#emitAck(cmdId, cmd, true, 'MISSION_COMMITTED', `Committed ${allWps.length} waypoints.`) };
    }

    return { ok: false, error: 'UNHANDLED', ack: this.#emitAck(cmdId, cmd, false, 'UNHANDLED', 'Unhandled command.') };
  }

  #emitAck(cmdId, cmd, ok, code, message) {
    this.lastMessageAt = Date.now();
    const ackObj = { v: '1.0', cmdId, cmd, ok, code, message, ts: this.lastMessageAt };
    const raw = JSON.stringify(ackObj);
    const parsed = parseMqttAck(raw).ack;
    this._emitMessage({ topic: this.topics.ack, raw, retained: false, receivedAt: this.lastMessageAt });
    this.onEvent({ type: 'ack', topic: this.topics.ack, raw, parsed, latencyMs: this.lastLatencyMs });
    return parsed;
  }

  #emitStatus(online, reason) {
    if (!this.device) return;
    this.lastMessageAt = Date.now();
    const statusObj = {
      v: '1.0',
      online,
      state: online ? 'online' : 'offline',
      mcu: this.device.mcu,
      board: this.device.board,
      fwVersion: this.device.fwVersion,
      dataSource: 'mock',
      ts: this.lastMessageAt,
      reason
    };
    const raw = JSON.stringify(statusObj);
    const parsed = parseMqttStatus(raw).status;
    this._emitMessage({ topic: this.topics.status, raw, retained: true, receivedAt: this.lastMessageAt });
    this.onEvent({ type: 'status', topic: this.topics.status, raw, retained: true, parsed });
    this.onEvent({
      type: 'rx',
      topic: this.topics.status,
      raw,
      parsed: { type: 'id', mcu: this.device.mcu, board: this.device.board, fwVersion: this.device.fwVersion }
    });
  }

  #emitTelemetry() {
    if (!this.device) return;
    this.lastMessageAt = Date.now();
    this.lastTelemetryAt = this.lastMessageAt;
    const d = this.device;
    const telObj = {
      v: '1.0',
      tMs: d.tMs,
      mcu: d.mcu,
      board: d.board,
      fwVersion: d.fwVersion,
      xCm: Number(d.xCm.toFixed(1)),
      yCm: Number(d.yCm.toFixed(1)),
      yawDeg: Number(d.yawDeg.toFixed(1)),
      leftCm: Number((d.leftCm ?? 38.0).toFixed(1)),
      frontCm: Number(d.frontCm.toFixed(1)),
      obstacleStopCm: Number((d.obstacleStopCm ?? 16).toFixed(1)),
      obstacleBackupTriggerCm: Number((d.obstacleBackupTriggerCm ?? 5).toFixed(1)),
      obstacleBackupDistanceCm: Number((d.obstacleBackupDistanceCm ?? 5).toFixed(1)),
      backupDistanceCm: Number((d.backupDistanceCm ?? 0).toFixed(1)),
      stageIndex: d.stageIndex ?? 0,
      stageCount: d.stageCount ?? d.activeMission?.waypoints?.length ?? 0,
      postBackupProbe: d.postBackupProbe === true,
      rightCm: Number((d.rightCm ?? 41.0).toFixed(1)),
      lPwm: d.lPwm,
      rPwm: d.rPwm,
      encLeftTicks: d.encLeftTicks,
      encRightTicks: d.encRightTicks,
      imuOk: d.imuOk,
      navState: d.navState,
      armed: d.armed,
      fault: d.fault,
      missionId: d.activeMission?.missionId || null,
      dataSource: 'mock'
    };
    const raw = JSON.stringify(telObj);
    const parsed = parseMqttTelemetry(raw, 'mock').telemetry;
    this._emitMessage({ topic: this.topics.telemetry, raw, retained: false, receivedAt: this.lastMessageAt });
    this.onEvent({ type: 'rx', topic: this.topics.telemetry, raw, parsed });
  }
}
