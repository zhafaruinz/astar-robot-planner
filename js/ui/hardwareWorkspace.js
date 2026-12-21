import { MCU_FAMILIES, getBoardById, listBoards } from '../hardware/boardRegistry.js';
import { getComponentById, listComponents } from '../hardware/componentRegistry.js';
import { validateHardwareConfiguration } from '../hardware/compatibilityValidator.js';
import {
  PROVENANCE_LABELS,
  createDefaultHardwareConfig,
  exportHardwareConfigJson,
  setPinInConfig,
  switchBoardInConfig
} from '../hardware/configurationManager.js';
import { generateMultiMcuFirmware } from '../hardware/firmwareGenerator.js';
import { HardwareSerialClient, isWebSerialSupported } from '../hardware/serialTransport.js';
import { MockMqttTransport, MqttWirelessTransport } from '../hardware/mqttTransport.js';
import { buildMqttTopics } from '../hardware/mqttProtocol.js';
import { downloadTextFile } from '../export/reportGenerator.js';
import { showToast } from './controls.js';

const $ = (id) => document.getElementById(id);

export class HardwareWorkspaceController {
  constructor({ getPlanContext, toastRegion, onStateChange = null, onGoStarted = null, onManualTrackChange = null }) {
    this.getPlanContext = getPlanContext;
    this.toastRegion = toastRegion;
    this.onStateChange = onStateChange;
    this.onGoStarted = onGoStarted;
    this.onManualTrackChange = onManualTrackChange;
    this.config = createDefaultHardwareConfig('arduino-nano-atmega328p');
    this.lastValidation = null;
    this.lastGenerated = null;
    this.consoleLines = [];
    this.consoleEntries = []; // { ts, category, text }
    this.consoleFilter = 'all';
    this.latestId = null;
    this.latestTelemetry = null;
    this.manualTrack = [];
    this.manualRecState = 'idle'; // 'idle' | 'recording' | 'paused' | 'stopped'
    this.manualRecAccumMs = 0;
    this.manualRecStartedAt = null;
    this.manualTrackDistCm = 0;
    this.lastManualDir = '';
    this.latestAck = null;
    this.latestCommandState = null;
    this.latestMqttStatus = null;
    this.mqttTelLogCount = 0;
    this.activeLiveTab = 'web'; // 'web' | 'onboard'
    this.onboardGoal = 'g1';    // 'g1' | 'g2'
    this.activeTransportKind = 'serial'; // 'serial' | 'mqtt' | 'mqtt_mock'
    this.mqttHeartbeatTimer = null;
    this.telemetryWatchTimer = null;
    this.connectionState = { connected: false, mode: 'offline', baudRate: 115200 };

    this.serialClient = new HardwareSerialClient({
      baudRate: this.config.safety.baudRate,
      timeoutMs: this.config.safety.commTimeoutMs,
      onEvent: (evt) => this.#handleSerialEvent(evt)
    });

    this.mqttClient = new MqttWirelessTransport({
      onEvent: (evt) => this.#handleMqttEvent(evt)
    });

    this.mockMqttClient = new MockMqttTransport({
      onEvent: (evt) => this.#handleMqttEvent(evt)
    });

    this.#initSelectors();
    this.#bindEvents();
    this.refresh();
  }

  #initSelectors() {
    // MCU Family select
    const famSel = $('hw-family');
    famSel.innerHTML = MCU_FAMILIES.map(
      (f) => `<option value="${f.id}">${f.name}${f.status !== 'supported' ? ' (Planned)' : ''}</option>`
    ).join('');
    famSel.value = this.config.familyId;

    this.#populateBoardSelect();
    this.#populateComponentSelects();

    // Feature-detect Web Serial
    const webBtn = $('btn-hw-webserial');
    if (!isWebSerialSupported()) {
      webBtn.disabled = true;
      webBtn.title = 'Web Serial API tidak didukung di browser ini. Gunakan Mock Mode atau Manual Log Import.';
    }
  }

  #populateBoardSelect() {
    const boardSel = $('hw-board');
    const boards = listBoards(this.config.familyId);
    if (boards.length === 0) {
      boardSel.innerHTML = '<option value="">Belum ada board profile (Extension Ready)</option>';
      boardSel.disabled = true;
    } else {
      boardSel.disabled = false;
      boardSel.innerHTML = boards.map((b) => `<option value="${b.id}">${b.name}</option>`).join('');
      if (!boards.some((b) => b.id === this.config.boardId)) {
        this.config = switchBoardInConfig(this.config, boards[0].id);
      }
      boardSel.value = this.config.boardId;
    }

    // Bootloader / FQBN selector
    const board = getBoardById(this.config.boardId);
    const fqbnSel = $('hw-fqbn');
    if (board && board.alternateFqbns && board.alternateFqbns.length > 0) {
      fqbnSel.innerHTML = board.alternateFqbns
        .map((opt) => `<option value="${opt.fqbn}">${opt.label}</option>`)
        .join('');
      fqbnSel.value = this.config.fqbn || board.fqbn;
      fqbnSel.disabled = false;
    } else if (board) {
      fqbnSel.innerHTML = `<option value="${board.fqbn}">${board.fqbn}</option>`;
      fqbnSel.value = board.fqbn;
      fqbnSel.disabled = true;
    } else {
      fqbnSel.innerHTML = '<option value="">N/A</option>';
      fqbnSel.disabled = true;
    }
  }

  #populateComponentSelects() {
    const map = [
      ['hw-comp-driver', 'motor_driver', 'motorDriver'],
      ['hw-comp-encoder', 'encoder', 'encoder'],
      ['hw-comp-imu', 'imu', 'imu'],
      ['hw-comp-distance', 'distance_sensor', 'distanceSensor'],
      ['hw-comp-comm', 'communication', 'communication']
    ];

    for (const [elId, cat, key] of map) {
      const sel = $(elId);
      const items = listComponents(cat);
      sel.innerHTML = items
        .map((c) => {
          const suffix = c.driverStatus !== 'implemented' ? ' [Extension]' : '';
          return `<option value="${c.id}">${c.name}${suffix}</option>`;
        })
        .join('');
      sel.value = this.config.components[key];
    }
  }

  #renderPinEditor() {
    const container = $('hw-pin-editor');
    const board = getBoardById(this.config.boardId);
    if (!board) {
      container.innerHTML = '<p class="field-error">Pilih board yang didukung untuk mengedit pin.</p>';
      return;
    }

    const compIds = Object.values(this.config.components).filter(Boolean);
    const requiredPins = [];
    for (const id of compIds) {
      const comp = getComponentById(id);
      if (comp && comp.pinRequirements) {
        requiredPins.push(...comp.pinRequirements);
      }
    }

    const pinOptions = [...board.pins.digital, ...(board.pins.analogOnly || [])];
    container.innerHTML = '';

    for (const req of requiredPins) {
      const row = document.createElement('div');
      row.className = 'field-group';

      const prov = this.config.pinProvenance[req.role] || 'assumption';
      const label = document.createElement('label');
      label.className = 'field-label';
      label.setAttribute('for', `pin-${req.role}`);
      label.textContent = req.label;
      if (prov === 'user_configured') {
        const tag = document.createElement('span');
        tag.className = 'tag-assumption';
        tag.textContent = 'custom';
        label.appendChild(tag);
      }

      const sel = document.createElement('select');
      sel.id = `pin-${req.role}`;
      sel.className = 'select-control mono';
      sel.innerHTML = `<option value="">-- Belum dipetakan --</option>` +
        pinOptions.map((pn) => `<option value="${pn}">${pn}</option>`).join('');
      sel.value = this.config.pins[req.role] || '';

      sel.addEventListener('change', () => {
        this.config = setPinInConfig(this.config, req.role, sel.value);
        this.refresh();
      });

      row.append(label, sel);
      container.appendChild(row);
    }
  }

  #bindEvents() {
    $('hw-family').addEventListener('change', (e) => {
      this.config.familyId = e.target.value;
      const boards = listBoards(this.config.familyId);
      if (boards.length > 0) {
        this.config = switchBoardInConfig(this.config, boards[0].id);
      } else {
        this.config.boardId = '';
        this.config.fqbn = '';
      }
      this.#populateBoardSelect();
      this.refresh();
    });

    $('hw-board').addEventListener('change', (e) => {
      this.config = switchBoardInConfig(this.config, e.target.value);
      this.#populateBoardSelect();
      this.refresh();
    });

    $('hw-fqbn').addEventListener('change', (e) => {
      this.config.fqbn = e.target.value;
      this.refresh();
    });

    const syncSensors = () => {
      if (!this.config.sensors) {
        this.config.sensors = { ultrasonicLeftDeg: 40, ultrasonicCenterDeg: 0, ultrasonicRightDeg: -40, encoderMode: 'dual' };
      }
      if ($('hw-encoder-mode')) this.config.sensors.encoderMode = $('hw-encoder-mode').value || 'dual';
      if ($('hw-us-left-deg')) this.config.sensors.ultrasonicLeftDeg = Number($('hw-us-left-deg').value);
      if ($('hw-us-right-deg')) this.config.sensors.ultrasonicRightDeg = Number($('hw-us-right-deg').value);
      this.refresh();
    };
    $('hw-encoder-mode')?.addEventListener('change', syncSensors);
    $('hw-us-left-deg')?.addEventListener('change', syncSensors);
    $('hw-us-right-deg')?.addEventListener('change', syncSensors);

    const compBindings = [
      ['hw-comp-driver', 'motorDriver'],
      ['hw-comp-encoder', 'encoder'],
      ['hw-comp-imu', 'imu'],
      ['hw-comp-distance', 'distanceSensor'],
      ['hw-comp-comm', 'communication']
    ];
    for (const [elId, key] of compBindings) {
      $(elId).addEventListener('change', (e) => {
        this.config.components[key] = e.target.value;
        this.refresh();
      });
    }

    $('btn-hw-export-json').addEventListener('click', () => {
      const ctx = this.getPlanContext();
      const json = exportHardwareConfigJson(this.config, ctx.params);
      downloadTextFile(`hardware_config_${this.config.boardId || 'custom'}.json`, json);
      showToast(this.toastRegion, { message: 'Konfigurasi hardware (.json) berhasil diunduh.' });
    });

    $('btn-export-ino').addEventListener('click', () => {
      this.handleGenerateFirmware(true);
    });

    $('btn-hw-webserial').addEventListener('click', async () => {
      await this.#disconnectAllTransports({ silent: true });
      this.activeTransportKind = 'serial';
      this.serialClient.setBaudRate(Number($('hw-baud').value) || 115200);
      const res = await this.serialClient.connectWebSerial();
      if (!res.ok) {
        showToast(this.toastRegion, { message: res.error, tone: 'warning' });
      }
    });

    $('btn-hw-mock').addEventListener('click', async () => {
      await this.#disconnectAllTransports({ silent: true });
      this.activeTransportKind = 'serial';
      const board = getBoardById(this.config.boardId);
      const ctx = this.getPlanContext();
      this.serialClient.setBaudRate(Number($('hw-baud').value) || 115200);
      this.serialClient.connectMock({
        boardId: board ? board.id : 'arduino-nano-atmega328p',
        mcu: board ? board.mcu : 'ATmega328P',
        startX: ctx.start.x,
        startY: ctx.start.y,
        startYaw: [0, 90, 180, -90][ctx.startHeading] ?? 0
      });
    });

    $('btn-hw-disconnect').addEventListener('click', async () => {
      await this.#disconnectAllTransports();
    });

    // Transport mode switcher (USB Serial | MQTT Wireless | Mock | Offline)
    const modeSel = $('hw-transport-mode');
    if (modeSel) {
      modeSel.addEventListener('change', async (e) => {
        const mode = e.target.value;
        const board = getBoardById(this.config.boardId);
        if (mode === 'mqtt' && board && board.family !== 'esp32') {
          showToast(this.toastRegion, {
            message: `Board ${board.name} tidak mendukung MQTT Wireless. Pilih board keluarga ESP32 di workspace Hardware terlebih dahulu.`,
            tone: 'warning'
          });
          modeSel.value = 'serial';
          this.#syncBoardTransportCompatibility();
          this.#renderConnectionAndTelemetry();
          return;
        }
        const serialPanel = $('monitor-serial-controls');
        const mqttPanel = $('monitor-mqtt-panel');
        if (mode === 'mqtt') {
          if (serialPanel) serialPanel.hidden = true;
          if (mqttPanel) mqttPanel.hidden = false;
          if ($('monitor-wasd-panel')) $('monitor-wasd-panel').hidden = false;
        } else if (mode === 'offline') {
          await this.#disconnectAllTransports();
          if (serialPanel) serialPanel.hidden = false;
          if (mqttPanel) mqttPanel.hidden = true;
          if ($('monitor-wasd-panel')) $('monitor-wasd-panel').hidden = true;
        } else {
          if (serialPanel) serialPanel.hidden = false;
          if (mqttPanel) mqttPanel.hidden = true;
          if ($('monitor-wasd-panel')) $('monitor-wasd-panel').hidden = true;
          if (mode === 'mock' && !this.connectionState.connected) {
            $('btn-hw-mock')?.click();
          }
        }
        this.#renderConnectionAndTelemetry();
      });
    }

    // MQTT Wireless controls (never auto-connect; credentials stay in memory only)
    $('btn-mqtt-connect')?.addEventListener('click', async () => {
      const board = getBoardById(this.config.boardId);
      if (board && board.family !== 'esp32') {
        showToast(this.toastRegion, {
          message: `Board ${board.name} tidak mendukung MQTT Wireless. Gunakan USB Serial atau ganti board ke ESP32.`,
          tone: 'error'
        });
        return;
      }
      await this.#disconnectAllTransports({ silent: true });
      this.activeTransportKind = 'mqtt';
      const host = $('mqtt-host')?.value?.trim();
      const port = Number($('mqtt-port')?.value) || 8084;
      const path = $('mqtt-path')?.value?.trim() || '/mqtt';
      const robotId = $('mqtt-robot-id')?.value?.trim() || '001';
      const username = $('mqtt-username')?.value?.trim() || '';
      const password = $('mqtt-password')?.value || '';

      const res = await this.mqttClient.connect({ host, port, path, robotId, username, password });
      if (!res.ok) {
        showToast(this.toastRegion, { message: res.error, tone: 'error' });
      } else {
        showToast(this.toastRegion, { message: `Terhubung ke broker MQTT WSS (${host}) untuk robot ${robotId}. Menunggu status & telemetry perangkat (motor tetap disarmed).` });
      }
      this.#renderConnectionAndTelemetry();
    });

    $('btn-mqtt-mock')?.addEventListener('click', async () => {
      await this.#disconnectAllTransports({ silent: true });
      this.activeTransportKind = 'mqtt_mock';
      const board = getBoardById(this.config.boardId);
      const ctx = this.getPlanContext();
      const robotId = $('mqtt-robot-id')?.value?.trim() || '001';
      await this.mockMqttClient.connect({
        robotId,
        boardId: board && board.family === 'esp32' ? board.id : 'esp32-devkit',
        mcu: board && board.family === 'esp32' ? board.mcu : 'ESP32',
        startX: ctx.start.x,
        startY: ctx.start.y,
        startYaw: [0, 90, 180, -90][ctx.startHeading] ?? 0
      });
      this.#renderConnectionAndTelemetry();
    });

    $('btn-mqtt-disconnect')?.addEventListener('click', async () => {
      await this.#disconnectAllTransports();
      const pwdEl = $('mqtt-password');
      if (pwdEl) pwdEl.value = '';
    });

    $('btn-mqtt-transfer-mission')?.addEventListener('click', async () => {
      const ctx = this.getPlanContext();
      if (!ctx.planResult || !ctx.planResult.wp || ctx.planResult.wp.length < 2) {
        showToast(this.toastRegion, { message: 'Belum ada jalur A* aktif untuk dikirim.', tone: 'warning' });
        return;
      }
      const adapter = this.#getActiveMqttAdapter();
      if (!adapter) return;
      const res = await adapter.transferMission({
        waypoints: ctx.planResult.wp,
        startPose: {
          x: ctx.start.x,
          y: ctx.start.y,
          yawDeg: [0, 90, 180, -90][ctx.startHeading] ?? 0
        }
      });
      if (res.ok) {
        showToast(this.toastRegion, {
          message: `Misi ${res.missionId} (${res.totalWaypoints} waypoint, ${res.totalChunks} chunk) terkirim. Kirim ARM lalu GO secara eksplisit.`
        });
      } else {
        showToast(this.toastRegion, { message: `Transfer misi ditolak: ${res.error}`, tone: 'error' });
      }
    });

    // Explicit Safety & Motion Commands (never triggered automatically)
    $('btn-hw-arm').addEventListener('click', () => this.#sendActiveCommand('ARM'));
    $('btn-hw-disarm').addEventListener('click', () => this.#sendActiveCommand('DISARM'));
    $('btn-hw-estop').addEventListener('click', () => this.#sendActiveCommand(this.#isMqttActive() ? 'E-STOP' : 'STOP'));
    $('btn-hw-go').addEventListener('click', async () => {
      const res = await this.#sendActiveCommand('GO');
      if (res && res.ok !== false && typeof this.onGoStarted === 'function') {
        this.onGoStarted();
      }
    });
    $('btn-hw-clear-fault').addEventListener('click', () => this.#sendActiveCommand('CLEAR_FAULT'));
    $('btn-hw-cal-imu')?.addEventListener('click', async () => {
      const adapter = this.#getActiveMqttAdapter();
      if (!adapter) return;
      const startHeadingIdx = typeof this.getPlanContext === 'function' ? this.getPlanContext()?.startHeading : 2;
      const headingMap = [0, 90, 180, -90];
      const targetYawDeg = headingMap[startHeadingIdx] ?? 180;
      showToast(this.toastRegion, { message: 'Mengkalibrasi MPU6050 (~1 detik). Pastikan robot diam total…', tone: 'info' });
      const res = await adapter.sendCommand('CALIBRATE_IMU', { targetYawDeg });
      if (res && !res.ok) {
        showToast(this.toastRegion, { message: `Kalibrasi IMU gagal: ${res.error}`, tone: 'error' });
      }
    });
    $('btn-hw-reset-enc')?.addEventListener('click', async () => {
      const adapter = this.#getActiveMqttAdapter();
      if (!adapter) return;
      const res = await adapter.sendCommand('RESET_ENC');
      if (res && !res.ok) {
        showToast(this.toastRegion, { message: `Reset Encoder gagal: ${res.error}`, tone: 'error' });
      } else {
        this._prevEncSample = null;
        this._wheelVel = { vL: 0, vR: 0, vAvg: 0 };
      }
    });

    // Unified Preset, Apply-All, Permanent ESP32 NVS Save & 1-Click "Siap Jalan"
    const PRESET_STORAGE_KEY = 'astar.robot.tuningPreset.v1';
    const TUNING_PRESETS = {
      optimal: { cmPerSec: 23, kickPwm: 155, cruisePwm: 115, turnScale: 0.60, turnMinPwm: 115, turnMaxPwm: 120, stopCm: 10, backupCm: 5, distanceCm: 2 },
      slow:    { cmPerSec: 18, kickPwm: 140, cruisePwm: 95,  turnScale: 0.55, turnMinPwm: 105, turnMaxPwm: 112, stopCm: 12, backupCm: 5, distanceCm: 3 },
      fast:    { cmPerSec: 30, kickPwm: 175, cruisePwm: 135, turnScale: 0.65, turnMinPwm: 125, turnMaxPwm: 135, stopCm: 12, backupCm: 5, distanceCm: 2 }
    };

    const loadSavedLocalPreset = () => {
      try {
        const raw = window.localStorage?.getItem(PRESET_STORAGE_KEY);
        if (!raw) return null;
        const p = JSON.parse(raw);
        if (!p || typeof p !== 'object' || !Number.isFinite(Number(p.cmPerSec))) return null;
        return p;
      } catch {
        return null;
      }
    };

    const saveLocalPreset = (p) => {
      try {
        window.localStorage?.setItem(PRESET_STORAGE_KEY, JSON.stringify(p));
        const savedChip = $('btn-preset-saved');
        if (savedChip) savedChip.hidden = false;
      } catch { /* ignore storage quota errors */ }
    };

    const readHalfStep = (id, min, max, fallback) => {
      const el = $(id);
      const raw = el && el.value !== '' ? Number(el.value) : NaN;
      const clamped = Number.isFinite(raw) ? Math.min(max, Math.max(min, Math.round(raw * 2) / 2)) : fallback;
      if (el) el.value = String(Number(clamped.toFixed(1)));
      return Number(clamped.toFixed(1));
    };

    const readIntRange = (id, min, max, fallback) => {
      const el = $(id);
      const raw = el && el.value !== '' ? Number(el.value) : NaN;
      const clamped = Number.isFinite(raw) ? Math.min(max, Math.max(min, Math.round(raw))) : fallback;
      if (el) el.value = String(clamped);
      return clamped;
    };

    const readAllTuningParams = () => {
      const cmPerSec = readHalfStep('hw-straight-speed', 5, 120, 23);
      const stopCm = readHalfStep('hw-obstacle-stop-cm', 1, 50, 10);
      const backupCm = readHalfStep('hw-backup-trigger-cm', 1, 30, 5);
      const distanceCm = readHalfStep('hw-backup-distance-cm', 2, 18, 2);
      const kickPwm = readIntRange('tune-kick-pwm', 0, 255, 155);
      const cruisePwm = readIntRange('tune-cruise-pwm', 0, 255, 115);
      const turnMinPwm = readIntRange('tune-turn-min', 0, 255, 115);
      const turnMaxPwm = Math.max(turnMinPwm, readIntRange('tune-turn-max', 0, 255, 120));
      if ($('tune-turn-max')) $('tune-turn-max').value = String(turnMaxPwm);
      const scEl = $('tune-turn-scale');
      const rawSc = scEl && scEl.value !== '' ? Number(scEl.value) : NaN;
      const turnScale = Number.isFinite(rawSc) ? Math.min(1.5, Math.max(0.1, Number(rawSc.toFixed(2)))) : 0.6;
      if (scEl) scEl.value = turnScale.toFixed(2);
      return { cmPerSec, stopCm, backupCm, distanceCm, kickPwm, cruisePwm, turnScale, turnMinPwm, turnMaxPwm };
    };

    const updateTuningSummaryPill = () => {
      const pill = $('tuning-summary-pill');
      if (!pill) return;
      const cm = $('hw-straight-speed')?.value || '23';
      const k = $('tune-kick-pwm')?.value || '155';
      const cr = $('tune-cruise-pwm')?.value || '115';
      const tMin = $('tune-turn-min')?.value || '115';
      const tMax = $('tune-turn-max')?.value || '120';
      const halt = $('hw-obstacle-stop-cm')?.value || '10';
      pill.textContent = `${cm} cm/s · PWM ${k}/${cr} · Turn ${tMin}–${tMax} · Halt ${halt} cm`;
    };

    const writeTuningToInputs = (p, activeChipKey = null) => {
      if (!p) return;
      const setVal = (id, v) => { const el = $(id); if (el && v !== undefined) { el.value = String(v); el.dataset.userEdited = 'true'; } };
      setVal('hw-straight-speed', p.cmPerSec);
      setVal('tune-kick-pwm', p.kickPwm);
      setVal('tune-cruise-pwm', p.cruisePwm);
      setVal('tune-turn-scale', Number(p.turnScale).toFixed(2));
      setVal('tune-turn-min', p.turnMinPwm);
      setVal('tune-turn-max', p.turnMaxPwm);
      setVal('hw-obstacle-stop-cm', p.stopCm);
      setVal('hw-backup-trigger-cm', p.backupCm);
      setVal('hw-backup-distance-cm', p.distanceCm);
      document.querySelectorAll('[data-tuning-preset]').forEach((chip) => {
        chip.setAttribute('aria-pressed', chip.dataset.tuningPreset === activeChipKey ? 'true' : 'false');
      });
      updateTuningSummaryPill();
    };

    // Hydrate saved browser preset on startup if present
    const existingSavedPreset = loadSavedLocalPreset();
    if (existingSavedPreset) {
      const savedChip = $('btn-preset-saved');
      if (savedChip) savedChip.hidden = false;
      writeTuningToInputs(existingSavedPreset, 'saved');
    } else {
      updateTuningSummaryPill();
    }

    for (const id of [
      'hw-straight-speed', 'hw-obstacle-stop-cm', 'hw-backup-trigger-cm', 'hw-backup-distance-cm',
      'tune-kick-pwm', 'tune-cruise-pwm', 'tune-turn-scale', 'tune-turn-min', 'tune-turn-max'
    ]) {
      $(id)?.addEventListener('input', (event) => {
        event.currentTarget.dataset.userEdited = 'true';
        document.querySelectorAll('[data-tuning-preset]').forEach((chip) => chip.setAttribute('aria-pressed', 'false'));
        updateTuningSummaryPill();
      });
    }

    document.querySelectorAll('[data-tuning-preset]').forEach((chip) => {
      chip.addEventListener('click', () => {
        const key = chip.dataset.tuningPreset;
        const preset = key === 'saved' ? loadSavedLocalPreset() : TUNING_PRESETS[key];
        if (!preset) return;
        writeTuningToInputs(preset, key);
        showToast(this.toastRegion, { message: `Preset "${chip.textContent.trim()}" dimuat ke form. Klik Terapkan Semua atau Siap Jalan.`, tone: 'info' });
      });
    });

    const sendAllTuningToDevice = async (adapter) => {
      const p = readAllTuningParams();
      updateTuningSummaryPill();
      const steps = [
        ['Skala', () => adapter.sendCommand('SET_SPEED', { cmPerSec: p.cmPerSec })],
        ['Tuning PWM', () => adapter.sendCommand('SET_TUNING', {
          kickPwm: p.kickPwm, cruisePwm: p.cruisePwm, turnScale: p.turnScale, turnMinPwm: p.turnMinPwm, turnMaxPwm: p.turnMaxPwm
        })],
        ['Halt Depan', () => adapter.sendCommand('SET_OBSTACLE_STOP', { stopCm: p.stopCm })],
        ['Rev Trigger', () => adapter.sendCommand('SET_BACKUP_TRIGGER', { backupCm: p.backupCm })],
        ['Rev Jarak', () => adapter.sendCommand('SET_BACKUP_DISTANCE', { distanceCm: p.distanceCm })]
      ];
      for (const [label, fn] of steps) {
        const res = await fn();
        if (res && !res.ok) {
          return { ok: false, failedAt: label, error: res.error || 'Gagal mengirim perintah' };
        }
      }
      for (const id of ['hw-obstacle-stop-cm', 'hw-backup-trigger-cm', 'hw-backup-distance-cm']) {
        if ($(id)) delete $(id).dataset.userEdited;
      }
      this._lastDeviceObstacleStopCm = p.stopCm;
      this._lastDeviceBackupTriggerCm = p.backupCm;
      this._lastDeviceBackupDistanceCm = p.distanceCm;
      return { ok: true, params: p };
    };

    $('btn-hw-apply-all')?.addEventListener('click', async () => {
      const adapter = this.#getActiveMqttAdapter();
      if (!adapter) return;
      const r = await sendAllTuningToDevice(adapter);
      if (!r.ok) {
        showToast(this.toastRegion, { message: `Terapkan Semua gagal di ${r.failedAt}: ${r.error}`, tone: 'error' });
      } else {
        showToast(this.toastRegion, { message: `Semua parameter diterapkan (${r.params.cmPerSec} cm/s · PWM ${r.params.kickPwm}/${r.params.cruisePwm} · Halt ${r.params.stopCm} cm).`, tone: 'success' });
      }
    });

    $('btn-hw-save-preset')?.addEventListener('click', async () => {
      const p = readAllTuningParams();
      saveLocalPreset(p);
      document.querySelectorAll('[data-tuning-preset]').forEach((chip) => {
        chip.setAttribute('aria-pressed', chip.dataset.tuningPreset === 'saved' ? 'true' : 'false');
      });
      const adapter = this.#getActiveMqttAdapter();
      if (!adapter) {
        showToast(this.toastRegion, { message: 'Preset disimpan di browser (hubungkan MQTT untuk simpan ke Flash ESP32).', tone: 'info' });
        return;
      }
      const applied = await sendAllTuningToDevice(adapter);
      if (!applied.ok) {
        showToast(this.toastRegion, { message: `Disimpan di browser, tetapi gagal kirim ${applied.failedAt}: ${applied.error}`, tone: 'error' });
        return;
      }
      const saved = await adapter.sendCommand('SAVE_PRESET');
      if (saved && !saved.ok) {
        showToast(this.toastRegion, { message: `Disimpan di browser, gagal simpan Flash ESP32: ${saved.error}`, tone: 'error' });
      } else {
        showToast(this.toastRegion, { message: 'Preset tersimpan permanen di browser & Flash NVS ESP32.', tone: 'success' });
      }
    });

    // Live Control sub-tabs: Kontrol Misi Web vs Otonom Onboard (A* ESP32)
    const syncLiveTabUi = () => {
      const isOnboard = this.activeLiveTab === 'onboard';
      document.querySelectorAll('[data-live-tab]').forEach((btn) => {
        btn.setAttribute('aria-selected', String(btn.dataset.liveTab === this.activeLiveTab));
      });
      const onboardPanel = $('live-onboard-panel');
      if (onboardPanel) onboardPanel.hidden = !isOnboard;
      const wasdPanel = $('monitor-wasd-panel');
      if (wasdPanel && isOnboard) wasdPanel.hidden = true;
      else if (wasdPanel && !isOnboard) {
        const isMqtt = this.activeTransportKind === 'mqtt' || this.activeTransportKind === 'mqtt_mock' || $('hw-transport-mode')?.value === 'mqtt';
        wasdPanel.hidden = !isMqtt;
      }
    };
    document.querySelectorAll('[data-live-tab]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.activeLiveTab = btn.dataset.liveTab === 'onboard' ? 'onboard' : 'web';
        syncLiveTabUi();
      });
    });

    // Onboard Goal 1 / Goal 2 selector pills
    document.querySelectorAll('[data-onboard-goal]').forEach((chip) => {
      chip.addEventListener('click', () => {
        this.onboardGoal = chip.dataset.onboardGoal === 'g2' ? 'g2' : 'g1';
        document.querySelectorAll('[data-onboard-goal]').forEach((c) => {
          c.setAttribute('aria-pressed', String(c.dataset.onboardGoal === this.onboardGoal));
        });
        if ($('onboard-kpi-goal')) {
          $('onboard-kpi-goal').textContent = this.onboardGoal === 'g2' ? 'G2 (106, 106)' : 'G1 (16, 106)';
        }
      });
    });

    // Run 3D A* onboard ESP32
    $('btn-onboard-plan')?.addEventListener('click', async () => {
      const adapter = this.#getActiveMqttAdapter();
      if (!adapter) {
        showToast(this.toastRegion, { message: 'Hubungkan MQTT (atau Mock MQTT) terlebih dahulu.', tone: 'warning' });
        return;
      }
      const btn = $('btn-onboard-plan');
      if (btn) { btn.disabled = true; btn.textContent = 'Menghitung A* di ESP32…'; }
      try {
        const res = await adapter.sendCommand('PLAN_ONBOARD', { goal: this.onboardGoal }, { ttlMs: 8000, ackTimeoutMs: 6000 });
        if (res && !res.ok) {
          showToast(this.toastRegion, { message: `PLAN_ONBOARD gagal: ${res.error}`, tone: 'error' });
        } else if (res?.ack?.message) {
          this.#renderOnboardPlanSummary(res.ack.message);
          showToast(this.toastRegion, { message: `ESP32 selesai menghitung A* (${this.onboardGoal.toUpperCase()}).`, tone: 'success' });
        }
      } finally {
        if (btn) { btn.textContent = 'Hitung A* di ESP32 (PLAN)'; }
        this.#renderConnectionAndTelemetry();
      }
    });

    // Tactile drag-resize handle for Troubleshoot Console (mouse + touch)
    const consoleHandle = $('hw-console-resize-handle');
    const consolePre = $('hw-serial-console');
    if (consoleHandle && consolePre) {
      let dragStartY = 0;
      let dragStartH = 0;
      const onMove = (ev) => {
        const nextH = Math.min(Math.round(window.innerHeight * 0.78), Math.max(120, dragStartH + (ev.clientY - dragStartY)));
        consolePre.style.height = `${nextH}px`;
        consolePre.classList.toggle('is-expanded', nextH >= 420);
        const sizeBtn = $('btn-console-size');
        if (sizeBtn) sizeBtn.textContent = nextH >= 420 ? 'Ringkas' : 'Perluas';
      };
      const onUp = (ev) => {
        consoleHandle.classList.remove('is-dragging');
        if (consoleHandle.hasPointerCapture?.(ev.pointerId)) consoleHandle.releasePointerCapture(ev.pointerId);
        window.removeEventListener('pointermove', onMove);
        window.removeEventListener('pointerup', onUp);
        window.removeEventListener('pointercancel', onUp);
      };
      consoleHandle.addEventListener('pointerdown', (ev) => {
        ev.preventDefault();
        dragStartY = ev.clientY;
        dragStartH = consolePre.getBoundingClientRect().height;
        consoleHandle.classList.add('is-dragging');
        consoleHandle.setPointerCapture?.(ev.pointerId);
        window.addEventListener('pointermove', onMove);
        window.addEventListener('pointerup', onUp);
        window.addEventListener('pointercancel', onUp);
      });
    }

    $('btn-hw-prepare-all')?.addEventListener('click', async () => {
      const adapter = this.#getActiveMqttAdapter();
      if (!adapter || this._preparingAll) return;
      this._preparingAll = true;
      const btn = $('btn-hw-prepare-all');
      const origText = btn ? btn.textContent : 'Siap Jalan';
      const setStepText = (t) => { if (btn) btn.textContent = t; };
      try {
        if (btn) btn.disabled = true;
        setStepText('1/4 Kalibrasi IMU…');
        const startHeadingIdx = typeof this.getPlanContext === 'function' ? this.getPlanContext()?.startHeading : 2;
        const headingMap = [0, 90, 180, -90];
        const targetYawDeg = headingMap[startHeadingIdx] ?? 180;
        const rImu = await adapter.sendCommand('CALIBRATE_IMU', { targetYawDeg });
        if (rImu && !rImu.ok) {
          showToast(this.toastRegion, { message: `Siap Jalan berhenti di Kalibrasi IMU: ${rImu.error}`, tone: 'error' });
          return;
        }

        setStepText('2/4 Reset Encoder…');
        const rEnc = await adapter.sendCommand('RESET_ENC');
        if (rEnc && !rEnc.ok) {
          showToast(this.toastRegion, { message: `Siap Jalan berhenti di Reset Encoder: ${rEnc.error}`, tone: 'error' });
          return;
        }
        this._prevEncSample = null;
        this._wheelVel = { vL: 0, vR: 0, vAvg: 0 };

        setStepText('3/4 Terapkan Preset…');
        const rTune = await sendAllTuningToDevice(adapter);
        if (!rTune.ok) {
          showToast(this.toastRegion, { message: `Siap Jalan berhenti di ${rTune.failedAt}: ${rTune.error}`, tone: 'error' });
          return;
        }
        saveLocalPreset(rTune.params);

        setStepText('4/4 Simpan NVS…');
        const rSave = await adapter.sendCommand('SAVE_PRESET');
        if (rSave && !rSave.ok) {
          showToast(this.toastRegion, { message: `Kalibrasi & tuning selesai, tetapi gagal simpan NVS ESP32: ${rSave.error}`, tone: 'warning' });
          return;
        }

        showToast(this.toastRegion, { message: 'Siap Jalan selesai: IMU terkalibrasi, Encoder 0, preset tersimpan di ESP32. Klik ARM → GO.', tone: 'success' });
      } finally {
        this._preparingAll = false;
        if (btn) btn.textContent = origText;
        this.#renderConnectionAndTelemetry();
      }
    });

    // Manual WASD drive test controls (MQTT mode only, requires ARMED + Fresh telemetry)
    let wasdHoldTimer = null;
    let wasdHoldDir = null;

    const getWasdMode = () => $('wasd-mode')?.value === 'hold' ? 'hold' : 'momentary';
    const getWasdDurationMs = () => {
      const el = $('wasd-duration-ms');
      const raw = el && el.value !== '' ? Number(el.value) : NaN;
      const clamped = Number.isFinite(raw) ? Math.min(2500, Math.max(100, Math.round(raw))) : 250;
      if (el) el.value = String(clamped);
      return clamped;
    };

    const syncWasdModeUi = () => {
      const isHold = getWasdMode() === 'hold';
      const durWrap = $('wasd-duration-wrap');
      if (durWrap) durWrap.hidden = isHold;
      const hint = $('wasd-mode-hint');
      if (hint) {
        hint.innerHTML = isHold
          ? 'Mode <strong>Hold (Tahan)</strong>: tahan tombol atau <code>W/A/S/D</code> untuk bergerak, lepas untuk berhenti (aman auto-stop 1,2 dtk).'
          : 'Mode <strong>Momentary</strong>: klik/tekan <code>W/A/S/D</code> bergerak sesuai durasi (<code>Spasi/X</code> stop). Aktif setelah <strong>ARM</strong> dan telemetry <strong>Fresh</strong>.';
      }
      stopHold();
    };

    const driveManual = async (dir, overrideDurationMs = null) => {
      const gating = this.#computeSafetyGating();
      const adapter = this.#getActiveMqttAdapter();
      if (!adapter || !gating.canManual) {
        if (dir !== 'stop') {
          showToast(this.toastRegion, {
            message: gating.disabledReason || 'Hubungkan MQTT, pastikan telemetry Fresh, lalu klik ARM sebelum pakai WASD.',
            tone: 'warning'
          });
        }
        return;
      }
      const pwmEl = $('wasd-pwm');
      const rawPwm = pwmEl && pwmEl.value !== '' ? Number(pwmEl.value) : NaN;
      const pwm = Number.isFinite(rawPwm) ? Math.min(255, Math.max(0, Math.round(rawPwm))) : 180;
      if (pwmEl) pwmEl.value = String(pwm);
      const durMs = overrideDurationMs ?? getWasdDurationMs();
      const map = {
        w: { lPwm: pwm, rPwm: pwm, durationMs: durMs },
        s: { lPwm: -pwm, rPwm: -pwm, durationMs: durMs },
        a: { lPwm: -pwm, rPwm: pwm, durationMs: durMs },
        d: { lPwm: pwm, rPwm: -pwm, durationMs: durMs },
        stop: { lPwm: 0, rPwm: 0, durationMs: 200 }
      };
      const args = map[dir];
      if (!args) return;
      this.lastManualDir = dir;
      const res = await adapter.sendCommand('MANUAL', args);
      if (res && !res.ok) {
        showToast(this.toastRegion, { message: `Perintah MANUAL gagal: ${res.error}`, tone: 'error' });
      }
    };

    const startHold = (dir) => {
      if (wasdHoldDir === dir) return;
      if (wasdHoldTimer) clearInterval(wasdHoldTimer);
      wasdHoldDir = dir;
      driveManual(dir, 1200);
      wasdHoldTimer = setInterval(() => {
        if (wasdHoldDir === dir) driveManual(dir, 1200);
      }, 700);
    };

    const stopHold = (sendStop = false) => {
      const wasActive = Boolean(wasdHoldDir || wasdHoldTimer);
      if (wasdHoldTimer) {
        clearInterval(wasdHoldTimer);
        wasdHoldTimer = null;
      }
      wasdHoldDir = null;
      if (sendStop && wasActive) {
        driveManual('stop');
      }
    };

    $('wasd-mode')?.addEventListener('change', syncWasdModeUi);
    $('wasd-duration-ms')?.addEventListener('change', getWasdDurationMs);
    $('wasd-pwm')?.addEventListener('change', (e) => {
      const raw = e.target.value !== '' ? Number(e.target.value) : NaN;
      e.target.value = String(Number.isFinite(raw) ? Math.min(255, Math.max(0, Math.round(raw))) : 180);
    });

    for (const dir of ['w', 'a', 's', 'd']) {
      const btn = $(`btn-wasd-${dir}`);
      if (!btn) continue;
      btn.addEventListener('click', () => {
        if (getWasdMode() === 'momentary') driveManual(dir);
      });
      btn.addEventListener('pointerdown', (e) => {
        if (getWasdMode() !== 'hold') return;
        e.preventDefault();
        startHold(dir);
      });
      btn.addEventListener('pointerup', () => { if (getWasdMode() === 'hold') stopHold(true); });
      btn.addEventListener('pointerleave', () => { if (getWasdMode() === 'hold') stopHold(true); });
      btn.addEventListener('pointercancel', () => { if (getWasdMode() === 'hold') stopHold(true); });
      btn.addEventListener('contextmenu', (e) => { if (getWasdMode() === 'hold') e.preventDefault(); });
    }
    $('btn-wasd-stop')?.addEventListener('click', () => {
      stopHold(false);
      driveManual('stop');
    });

    const getManualRecElapsedMs = () => {
      if (this.manualRecState === 'recording' && this.manualRecStartedAt) {
        return this.manualRecAccumMs + (Date.now() - this.manualRecStartedAt);
      }
      return this.manualRecAccumMs;
    };

    const syncManualRecUi = () => {
      const startBtn = $('btn-wasd-rec-start');
      const pauseBtn = $('btn-wasd-rec-pause');
      const stopBtn = $('btn-wasd-rec-stop');
      const clearBtn = $('btn-wasd-rec-clear');
      const exportBtn = $('btn-wasd-rec-export');
      const statusEl = $('wasd-rec-status');
      const isRec = this.manualRecState === 'recording';
      const isPaused = this.manualRecState === 'paused';
      const hasPts = this.manualTrack.length > 0;

      if (startBtn) startBtn.textContent = (isRec || isPaused) ? 'Ulang Rekam' : 'Rekam';
      if (pauseBtn) {
        pauseBtn.disabled = !(isRec || isPaused);
        pauseBtn.textContent = isPaused ? 'Lanjut' : 'Jeda';
      }
      if (stopBtn) stopBtn.disabled = !(isRec || isPaused);
      if (clearBtn) clearBtn.disabled = !hasPts;
      if (exportBtn) exportBtn.disabled = !hasPts;

      if (statusEl) {
        const sec = (getManualRecElapsedMs() / 1000).toFixed(1);
        const label = isRec ? 'Merekam' : isPaused ? 'Dijeda' : this.manualRecState === 'stopped' ? 'Selesai' : 'Siap merekam';
        statusEl.dataset.recState = this.manualRecState;
        statusEl.textContent = `${label} · ${this.manualTrack.length} titik · ${sec} dtk · ${this.manualTrackDistCm.toFixed(1)} cm`;
      }
    };

    const recordManualSample = (tel) => {
      if (this.manualRecState !== 'recording' || !tel) return;
      if (!Number.isFinite(tel.xCm) || !Number.isFinite(tel.yCm)) return;
      const tMs = Math.round(getManualRecElapsedMs());
      const prev = this.manualTrack[this.manualTrack.length - 1];
      const dist = prev ? Math.hypot(tel.xCm - prev.xCm, tel.yCm - prev.yCm) : 0;
      const yawDiff = prev ? Math.abs((tel.yawDeg || 0) - (prev.yawDeg || 0)) : 999;
      if (prev && dist < 0.2 && yawDiff < 1.0 && (tMs - prev.tMs) < 250) {
        syncManualRecUi();
        return;
      }
      this.manualTrackDistCm += dist;
      this.manualTrack.push({
        tMs,
        xCm: Number(tel.xCm.toFixed(2)),
        yCm: Number(tel.yCm.toFixed(2)),
        yawDeg: Number((tel.yawDeg || 0).toFixed(1)),
        leftCm: Number.isFinite(Number(tel.leftCm)) ? Number(Number(tel.leftCm).toFixed(1)) : '',
        frontCm: Number.isFinite(Number(tel.frontCm)) ? Number(Number(tel.frontCm).toFixed(1)) : '',
        rightCm: Number.isFinite(Number(tel.rightCm)) ? Number(Number(tel.rightCm).toFixed(1)) : '',
        lPwm: tel.lPwm ?? 0,
        rPwm: tel.rPwm ?? 0,
        dir: this.lastManualDir || ''
      });
      if (this.manualTrack.length > 2000) this.manualTrack.shift();
      syncManualRecUi();
      this.onManualTrackChange?.(this.manualTrack, this.manualRecState);
    };
    this._recordManualSample = recordManualSample;

    $('btn-wasd-rec-start')?.addEventListener('click', () => {
      this.manualTrack = [];
      this.manualRecAccumMs = 0;
      this.manualRecStartedAt = Date.now();
      this.manualTrackDistCm = 0;
      this.manualRecState = 'recording';
      if (this.latestTelemetry) recordManualSample(this.latestTelemetry);
      syncManualRecUi();
      this.onManualTrackChange?.(this.manualTrack, this.manualRecState);
    });

    $('btn-wasd-rec-pause')?.addEventListener('click', () => {
      if (this.manualRecState === 'recording') {
        this.manualRecAccumMs += Date.now() - (this.manualRecStartedAt || Date.now());
        this.manualRecStartedAt = null;
        this.manualRecState = 'paused';
      } else if (this.manualRecState === 'paused') {
        this.manualRecStartedAt = Date.now();
        this.manualRecState = 'recording';
        if (this.latestTelemetry) recordManualSample(this.latestTelemetry);
      }
      syncManualRecUi();
      this.onManualTrackChange?.(this.manualTrack, this.manualRecState);
    });

    $('btn-wasd-rec-stop')?.addEventListener('click', () => {
      if (this.manualRecState === 'recording') {
        this.manualRecAccumMs += Date.now() - (this.manualRecStartedAt || Date.now());
        this.manualRecStartedAt = null;
      }
      this.manualRecState = 'stopped';
      stopHold(true);
      syncManualRecUi();
      this.onManualTrackChange?.(this.manualTrack, this.manualRecState);
    });

    $('btn-wasd-rec-clear')?.addEventListener('click', () => {
      this.manualTrack = [];
      this.manualRecAccumMs = 0;
      this.manualRecStartedAt = null;
      this.manualTrackDistCm = 0;
      this.manualRecState = 'idle';
      syncManualRecUi();
      this.onManualTrackChange?.(this.manualTrack, this.manualRecState);
    });

    $('btn-wasd-rec-export')?.addEventListener('click', () => {
      if (!this.manualTrack.length) return;
      const header = 'tMs,xCm,yCm,yawDeg,leftCm,frontCm,rightCm,lPwm,rPwm,dir';
      const rows = this.manualTrack.map((p) =>
        `${p.tMs},${p.xCm},${p.yCm},${p.yawDeg},${p.leftCm},${p.frontCm},${p.rightCm},${p.lPwm},${p.rPwm},${p.dir}`
      );
      const blob = new Blob([[header, ...rows].join('\n')], { type: 'text/csv;charset=utf-8' });
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url;
      a.download = `wasd-track-${new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-')}.csv`;
      a.click();
      URL.revokeObjectURL(url);
      showToast(this.toastRegion, { message: `Jejak manual diekspor (${this.manualTrack.length} titik).`, tone: 'success' });
    });

    document.addEventListener('keydown', (e) => {
      const monitorView = $('view-monitor');
      if (!monitorView || monitorView.hidden) return;
      const tag = document.activeElement?.tagName;
      if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;
      if (e.ctrlKey || e.metaKey || e.altKey || e.repeat) return;
      const adapter = this.#getActiveMqttAdapter();
      if (!adapter || !this.latestTelemetry?.armed) return;
      const k = e.key.toLowerCase();
      if (k === 'w' || k === 'a' || k === 's' || k === 'd') {
        e.preventDefault();
        if (getWasdMode() === 'hold') startHold(k);
        else driveManual(k);
      } else if (k === 'x' || e.key === ' ') {
        e.preventDefault();
        stopHold(false);
        driveManual('stop');
      }
    });

    document.addEventListener('keyup', (e) => {
      if (getWasdMode() !== 'hold') return;
      const k = e.key.toLowerCase();
      if (k === wasdHoldDir) {
        stopHold(true);
      }
    });

    window.addEventListener('blur', () => {
      if (wasdHoldDir) stopHold(true);
    });

    // Troubleshoot Console Controls (filter, resize toggle, copy bundle, clear)
    $('hw-console-filter')?.addEventListener('change', (e) => {
      this.consoleFilter = e.target.value || 'all';
      this.#renderConsole();
    });

    $('btn-console-size')?.addEventListener('click', (e) => {
      const pre = $('hw-serial-console');
      if (!pre) return;
      pre.style.height = '';
      const expanded = pre.classList.toggle('is-expanded');
      e.target.textContent = expanded ? 'Ringkas' : 'Perluas';
    });

    $('btn-console-copy')?.addEventListener('click', async () => {
      const bundle = this.#buildTroubleshootText();
      try {
        if (navigator.clipboard?.writeText) {
          await navigator.clipboard.writeText(bundle);
        } else {
          const ta = document.createElement('textarea');
          ta.value = bundle;
          ta.style.position = 'fixed';
          ta.style.opacity = '0';
          document.body.appendChild(ta);
          ta.select();
          document.execCommand('copy');
          ta.remove();
        }
        showToast(this.toastRegion, { message: 'Log troubleshoot disalin ke clipboard (tanpa kredensial).' });
      } catch {
        showToast(this.toastRegion, { message: 'Gagal menyalin ke clipboard browser.', tone: 'warning' });
      }
    });

    $('btn-console-clear')?.addEventListener('click', () => {
      this.consoleLines = [];
      this.consoleEntries = [];
      this.#renderConsole();
      if (typeof this.onStateChange === 'function') this.onStateChange();
    });
  }

  handleGenerateFirmware(triggerDownload = true) {
    const ctx = this.getPlanContext();
    const res = generateMultiMcuFirmware({
      hwConfig: this.config,
      planResult: ctx.planResult,
      params: ctx.params,
      startHeading: ctx.startHeading
    });
    this.lastGenerated = res;

    const exportNotice = $('export-notice');
    const buildBox = $('hw-build-info');

    if (!res.ok) {
      exportNotice.hidden = false;
      exportNotice.querySelector('.notice-text').textContent = res.error;
      buildBox.textContent = 'Generasi firmware diblokir / belum tersedia.';
      showToast(this.toastRegion, { message: res.error, tone: 'error' });
      return res;
    }

    exportNotice.hidden = true;
    buildBox.textContent = res.buildInstructions.join('\n');

    if (triggerDownload) {
      downloadTextFile(res.filename, res.code);
      showToast(this.toastRegion, {
        message: `Firmware ${res.filename} (${res.fqbn}) berhasil dihasilkan. Verifikasi rangkaian sebelum upload.`,
        tone: res.validation.status === 'WARNING' ? 'warning' : 'info'
      });
    }
    return res;
  }

  refresh() {
    this.#renderPinEditor();
    const ctx = this.getPlanContext();
    const waypointCount = ctx.planResult ? Math.max(0, ctx.planResult.wp.length - 1) : 0;
    this.lastValidation = validateHardwareConfiguration(this.config, { waypointCount });
    this.#renderValidationReport(this.lastValidation);
    this.#syncBoardTransportCompatibility();
    this.#renderConnectionAndTelemetry();
  }

  #syncBoardTransportCompatibility() {
    const board = getBoardById(this.config.boardId);
    const supportsMqtt = !board || board.family === 'esp32';
    const modeSel = $('hw-transport-mode');
    const mqttOpt = modeSel?.querySelector('option[value="mqtt"]');
    const compatBox = $('monitor-transport-compat');
    const connectBtn = $('btn-mqtt-connect');

    if (mqttOpt) {
      mqttOpt.disabled = !supportsMqtt;
      mqttOpt.textContent = supportsMqtt
        ? 'MQTT Wireless (WSS)'
        : 'MQTT Wireless (WSS — khusus ESP32)';
    }
    if (connectBtn) {
      connectBtn.disabled = !supportsMqtt;
    }

    if (!supportsMqtt && modeSel && modeSel.value === 'mqtt') {
      modeSel.value = 'serial';
      if ($('monitor-serial-controls')) $('monitor-serial-controls').hidden = false;
      if ($('monitor-mqtt-panel')) $('monitor-mqtt-panel').hidden = true;
      if ($('monitor-wasd-panel')) $('monitor-wasd-panel').hidden = true;
    }

    if (compatBox) {
      if (!supportsMqtt && board) {
        compatBox.hidden = false;
        compatBox.className = 'notice-box is-warning';
        compatBox.textContent = `Board aktif (${board.name}) hanya mendukung USB Serial dan Mock (Offline). Untuk MQTT Wireless, pilih board keluarga ESP32 di workspace Hardware.`;
      } else {
        compatBox.hidden = true;
        compatBox.textContent = '';
      }
    }
  }

  #renderValidationReport(val) {
    const box = $('hw-validation-box');
    const statusBadge = $('hw-validation-status');
    const listEl = $('hw-validation-list');
    const resEl = $('hw-resource-summary');
    const genBtn = $('btn-export-ino');

    statusBadge.textContent = val.status;
    statusBadge.dataset.state = val.status === 'BLOCKED' ? 'error' : (val.status === 'WARNING' ? 'warning' : 'ok');

    box.className = val.status === 'BLOCKED'
      ? 'notice-box is-error'
      : (val.status === 'WARNING' ? 'notice-box is-warning' : 'notice-box is-success');

    const items = [];
    for (const b of val.blockers) items.push(`[BLOCKED] ${b.message}`);
    for (const w of val.warnings) items.push(`[WARNING] ${w.message}`);
    for (const i of val.infos) items.push(`[INFO] ${i.message}`);
    listEl.innerHTML = items.map((txt) => `<li>${txt}</li>`).join('');

    const libs = val.libraries.length > 0
      ? val.libraries.map((l) => l.name).join(', ')
      : 'Built-in core only';

    if (val.resourceEstimate) {
      const r = val.resourceEstimate;
      resEl.textContent =
        `Flash Limit: ${(r.flashLimitBytes / 1024).toFixed(0)} KB • ` +
        `SRAM Limit: ${(r.sramLimitBytes / 1024).toFixed(1)} KB • ` +
        `Est. SRAM: ~${r.estimatedSramBytes} B (${r.sramPercentEstimate}%, estimasi profil board) • ` +
        `Waypoint Storage: ${r.waypointStorage} • Libraries: ${libs}`;

      const metersEl = $('hw-resource-meters');
      if (metersEl) {
        const sramPct = Math.min(100, Math.max(0, Number(r.sramPercentEstimate) || 0));
        const sramTone = sramPct >= 80 ? 'danger' : (sramPct >= 60 ? 'warning' : 'ok');
        const estFlashPct = Math.min(100, Math.round((11000 / Math.max(1, r.flashLimitBytes)) * 100));
        metersEl.innerHTML = `
          <div class="meter-row">
            <div class="meter-labels">
              <span>Estimasi SRAM (Profil Board)</span>
              <span class="mono">~${r.estimatedSramBytes} B / ${(r.sramLimitBytes / 1024).toFixed(1)} KB (${sramPct}%)</span>
            </div>
            <div class="meter-track"><div class="meter-fill" data-tone="${sramTone}" style="width:${sramPct}%"></div></div>
          </div>
          <div class="meter-row">
            <div class="meter-labels">
              <span>Referensi Flash Baseline</span>
              <span class="mono">Kapasitas ${(r.flashLimitBytes / 1024).toFixed(0)} KB</span>
            </div>
            <div class="meter-track"><div class="meter-fill" data-tone="ok" style="width:${Math.max(4, estFlashPct)}%"></div></div>
          </div>
        `;
      }
    } else {
      resEl.textContent = `Libraries: ${libs}`;
      const metersEl = $('hw-resource-meters');
      if (metersEl) metersEl.innerHTML = '';
    }

    genBtn.disabled = !val.canGenerateFirmware;
    const board = getBoardById(this.config.boardId);
    genBtn.textContent = board
      ? `Generate Firmware ${board.mcu} (.ino)`
      : 'Generate Firmware (.ino)';

    const archBadge = $('hw-board-arch');
    if (archBadge) {
      const fam = (board?.family || this.config.familyId || 'MCU').toUpperCase();
      archBadge.textContent = board ? `${fam} · ${board.mcu}` : 'Extension Target';
    }
    const topMcu = $('topbar-mcu-chip');
    if (topMcu) {
      topMcu.textContent = board ? `${board.mcu} · ${board.name.split('(')[0].trim()}` : 'No Board';
    }
    if (typeof this.onStateChange === 'function') {
      this.onStateChange();
    }
  }

  #isMqttActive() {
    return this.activeTransportKind === 'mqtt' || this.activeTransportKind === 'mqtt_mock';
  }

  #getActiveMqttAdapter() {
    if (this.activeTransportKind === 'mqtt' && this.mqttClient.connected) return this.mqttClient;
    if (this.activeTransportKind === 'mqtt_mock' && this.mockMqttClient.connected) return this.mockMqttClient;
    return null;
  }

  async #disconnectAllTransports({ silent = false } = {}) {
    this.#stopMqttHeartbeat();
    this.#stopTelemetryWatch();
    await this.serialClient.disconnect();
    await this.mqttClient.disconnect({ clearCredentials: true, sendSafeDisarm: true, silent });
    await this.mockMqttClient.disconnect({ silent });
    this.latestTelemetry = null;
    this.latestAck = null;
    this.latestCommandState = null;
    this.latestMqttStatus = null;
    this.connectionState = { connected: false, mode: 'offline', baudRate: this.serialClient.baudRate };
    if (!silent) this.#renderConnectionAndTelemetry();
  }

  #syncTelemetryWatch() {
    const shouldWatch = Boolean(this.connectionState.connected);
    if (shouldWatch && !this.telemetryWatchTimer) {
      this.telemetryWatchTimer = setInterval(() => {
        if (!this.connectionState.connected) {
          this.#stopTelemetryWatch();
          return;
        }
        this.#renderConnectionAndTelemetry();
      }, 1000);
    } else if (!shouldWatch && this.telemetryWatchTimer) {
      this.#stopTelemetryWatch();
    }
  }

  #stopTelemetryWatch() {
    if (this.telemetryWatchTimer) {
      clearInterval(this.telemetryWatchTimer);
      this.telemetryWatchTimer = null;
    }
  }

  #syncMqttHeartbeat() {
    const shouldPing = (
      (this.activeTransportKind === 'mqtt' && this.mqttClient.connected) ||
      (this.activeTransportKind === 'mqtt_mock' && this.mockMqttClient.connected)
    ) && Boolean(this.latestTelemetry?.armed);

    if (shouldPing && !this.mqttHeartbeatTimer) {
      this.mqttHeartbeatTimer = setInterval(() => {
        const adapter = this.#getActiveMqttAdapter();
        if (!adapter || !this.latestTelemetry?.armed) {
          this.#stopMqttHeartbeat();
          return;
        }
        adapter.sendCommand('PING');
      }, 1500);
    } else if (!shouldPing && this.mqttHeartbeatTimer) {
      this.#stopMqttHeartbeat();
    }
  }

  #stopMqttHeartbeat() {
    if (this.mqttHeartbeatTimer) {
      clearInterval(this.mqttHeartbeatTimer);
      this.mqttHeartbeatTimer = null;
    }
  }

  async #sendActiveCommand(cmd) {
    if (this.activeTransportKind === 'mqtt' && this.mqttClient.connected) {
      return this.mqttClient.sendCommand(cmd);
    }
    if (this.activeTransportKind === 'mqtt_mock' && this.mockMqttClient.connected) {
      return this.mockMqttClient.sendCommand(cmd);
    }
    return this.serialClient.sendCommand(cmd);
  }

  #handleMqttEvent(evt) {
    if (evt.type === 'connection') {
      this.connectionState = {
        connected: evt.connected,
        mode: evt.mode,
        baudRate: null,
        mqttState: evt.state || null
      };
      if (!evt.connected) {
        this.latestTelemetry = null;
        this._lastDeviceObstacleStopCm = null;
      }
      this.#appendConsole(`[MQTT] ${evt.message || (evt.connected ? 'Connected' : 'Disconnected')}`, 'sys');
    } else if (evt.type === 'tx') {
      if (evt.envelope?.cmd !== 'PING') {
        this.#appendConsole(`MQTT TX [${evt.topic}] > ${evt.raw}`, 'cmd');
      }
    } else if (evt.type === 'rx') {
      if (evt.parsed?.type === 'id') {
        this.latestId = evt.parsed;
        this.#appendConsole(`MQTT RX [${evt.topic}] < ${evt.raw}`, 'status');
      } else if (evt.parsed?.type === 'telemetry') {
        const nextTel = evt.parsed;
        if (Number.isFinite(nextTel.encLeftTicks) && Number.isFinite(nextTel.encRightTicks) && Number.isFinite(nextTel.tMs)) {
          const ctxParams = typeof this.getPlanContext === 'function' ? this.getPlanContext()?.params : null;
          const wheelRadiusCm = Number(ctxParams?.rr) || 3.25;
          const ppr = Math.max(1, Number(ctxParams?.ppr) || 20);
          const cmPerTick = (2 * Math.PI * wheelRadiusCm) / ppr;
          const prev = this._prevEncSample;
          if (prev && nextTel.tMs > prev.tMs) {
            const dt = (nextTel.tMs - prev.tMs) / 1000;
            const dL = nextTel.encLeftTicks - prev.encL;
            const dR = nextTel.encRightTicks - prev.encR;
            if (dL >= 0 && dR >= 0 && dt <= 5.0) {
              const vL = (dL / dt) * cmPerTick;
              const vR = (dR / dt) * cmPerTick;
              this._wheelVel = { vL, vR, vAvg: 0.5 * (vL + vR) };
            }
          }
          this._prevEncSample = { tMs: nextTel.tMs, encL: nextTel.encLeftTicks, encR: nextTel.encRightTicks };
        }
        this.latestTelemetry = nextTel;
        if (Number.isFinite(nextTel.obstacleStopCm)) {
          const obstacleInput = $('hw-obstacle-stop-cm');
          if (obstacleInput && !obstacleInput.dataset.userEdited && document.activeElement !== obstacleInput && nextTel.obstacleStopCm !== this._lastDeviceObstacleStopCm) {
            obstacleInput.value = String(Number(nextTel.obstacleStopCm.toFixed(1)));
          }
          if (!obstacleInput?.dataset.userEdited && document.activeElement !== obstacleInput) this._lastDeviceObstacleStopCm = nextTel.obstacleStopCm;
        }
        if (Number.isFinite(nextTel.obstacleBackupTriggerCm)) {
          const backupInput = $('hw-backup-trigger-cm');
          if (backupInput && !backupInput.dataset.userEdited && document.activeElement !== backupInput && nextTel.obstacleBackupTriggerCm !== this._lastDeviceBackupTriggerCm) {
            backupInput.value = String(Number(nextTel.obstacleBackupTriggerCm.toFixed(1)));
          }
          if (!backupInput?.dataset.userEdited && document.activeElement !== backupInput) this._lastDeviceBackupTriggerCm = nextTel.obstacleBackupTriggerCm;
        }
        if (Number.isFinite(nextTel.obstacleBackupDistanceCm)) {
          const distanceInput = $('hw-backup-distance-cm');
          if (distanceInput && !distanceInput.dataset.userEdited && document.activeElement !== distanceInput && nextTel.obstacleBackupDistanceCm !== this._lastDeviceBackupDistanceCm) {
            distanceInput.value = String(Number(nextTel.obstacleBackupDistanceCm.toFixed(1)));
          }
          if (!distanceInput?.dataset.userEdited && document.activeElement !== distanceInput) this._lastDeviceBackupDistanceCm = nextTel.obstacleBackupDistanceCm;
        }
        if ($('state-stage')) {
          $('state-stage').textContent = Number.isFinite(nextTel.stageCount) && nextTel.stageCount > 0
            ? (Number.isFinite(nextTel.stageIndex) && nextTel.stageIndex >= 1
              ? `STAGE ${nextTel.stageIndex}/${nextTel.stageCount}${nextTel.postBackupProbe ? ' · RECOVERY PROBE' : ''}`
              : `${nextTel.stageCount} STAGES READY`)
            : '—';
        }
        this._recordManualSample?.(nextTel);
        // Log telemetry every 10th frame (~2.5s) so TX/ACK/STATUS/EVENT lines stay visible
        this.mqttTelLogCount = (this.mqttTelLogCount + 1) % 10;
        if (this.mqttTelLogCount === 1) {
          this.#appendConsole(`MQTT RX [${evt.topic}] < ${evt.raw}`, 'telemetry');
        }
      } else {
        this.#appendConsole(`MQTT RX [${evt.topic}] < ${evt.raw}`, 'telemetry');
      }
    } else if (evt.type === 'ack') {
      const isHeartbeatPong = evt.parsed.cmd === 'PING' && evt.parsed.ok;
      if (!isHeartbeatPong || !this.latestAck) {
        this.latestAck = evt.parsed;
      }
      if (!isHeartbeatPong) {
        const latStr = Number.isFinite(evt.latencyMs) ? ` (${evt.latencyMs} ms)` : '';
        this.#appendConsole(
          `MQTT ACK [${evt.parsed.cmdId}] ${evt.parsed.ok ? 'OK' : 'REJECTED'}: ${evt.parsed.code}${evt.parsed.message ? ` — ${evt.parsed.message}` : ''}${latStr}`,
          evt.parsed.ok ? 'ack' : 'error'
        );
      }
      if (evt.parsed?.cmd === 'PLAN_ONBOARD' && evt.parsed?.ok && evt.parsed?.message) {
        this.#renderOnboardPlanSummary(evt.parsed.message);
      }
    } else if (evt.type === 'command_state') {
      if (evt.state && (evt.state.cmd !== 'PING' || evt.state.status !== 'acknowledged')) {
        this.latestCommandState = evt.state;
      }
      if (evt.state?.status === 'timeout') {
        this.#appendConsole(`[ACK TIMEOUT] ${evt.state.cmd} (${evt.state.cmdId}): ${evt.state.message}`, 'error');
        showToast(this.toastRegion, { message: `Timeout perintah ${evt.state.cmd}: perangkat tidak membalas ACK.`, tone: 'warning' });
      } else if (evt.state?.status === 'rejected' && evt.state.code === 'PUBLISH_FAILED') {
        this.#appendConsole(`[PUBLISH GAGAL] ${evt.state.cmd}: ${evt.state.message}`, 'error');
        showToast(this.toastRegion, { message: `Gagal mengirim ${evt.state.cmd}: ${evt.state.message}`, tone: 'error' });
      }
    } else if (evt.type === 'late_ack') {
      this.#appendConsole(`[ACK TERLAMBAT] ${evt.message}`, 'status');
    } else if (evt.type === 'duplicate_ack') {
      this.#appendConsole(`[ACK DUPLIKAT] ${evt.message}`, 'status');
    } else if (evt.type === 'status') {
      this.latestMqttStatus = evt.parsed;
      const staleNote = evt.parsed.stale ? ' [STALE RETAINED]' : '';
      this.#appendConsole(`MQTT STATUS [${evt.topic}] ${evt.parsed.state}${evt.parsed.reason ? ` (${evt.parsed.reason})` : ''}${staleNote}`, 'status');
    } else if (evt.type === 'reconnect') {
      this.#appendConsole(`[MQTT RECONNECT] ${evt.message}`, 'error');
    } else if (evt.type === 'device_event' || evt.type === 'event') {
      this.#appendConsole(`MQTT EVENT [${evt.topic}] ${evt.raw}`, 'safety');
      if (evt.parsed?.event === 'ONBOARD_PLAN' && evt.parsed?.detail) {
        this.#renderOnboardPlanSummary(evt.parsed.detail);
      }
    } else if (evt.type === 'error') {
      this.#appendConsole(`[MQTT ERR] ${evt.message}`, 'error');
    }
    this.#syncMqttHeartbeat();
    this.#syncTelemetryWatch();
    this.#renderConnectionAndTelemetry();
  }

  #handleSerialEvent(evt) {
    if (evt.type === 'connection') {
      this.connectionState = { connected: evt.connected, mode: evt.mode, baudRate: evt.baudRate };
      if (!evt.connected) {
        this.latestTelemetry = null;
      }
      this.#appendConsole(evt.connected ? `[SYS] Connected (${evt.mode} @ ${evt.baudRate})` : '[SYS] Disconnected (safe-stop)', 'sys');
    } else if (evt.type === 'tx') {
      this.#appendConsole(`TX > ${evt.raw}`, 'cmd');
    } else if (evt.type === 'rx') {
      const cat = evt.parsed.type === 'telemetry' ? 'telemetry' : (evt.parsed.type === 'error' ? 'error' : 'ack');
      this.#appendConsole(`RX < ${evt.raw}`, cat);
      if (evt.parsed.type === 'id') this.latestId = evt.parsed;
      if (evt.parsed.type === 'telemetry') this.latestTelemetry = evt.parsed;
    } else if (evt.type === 'timeout') {
      this.#appendConsole(`[TIMEOUT] ${evt.message}`, 'error');
      showToast(this.toastRegion, { message: evt.message, tone: 'error' });
    } else if (evt.type === 'error') {
      this.#appendConsole(`[ERR] ${evt.message}`, 'error');
    }
    this.#renderConnectionAndTelemetry();
  }

  #formatTimestamp() {
    const d = new Date();
    const hh = String(d.getHours()).padStart(2, '0');
    const mm = String(d.getMinutes()).padStart(2, '0');
    const ss = String(d.getSeconds()).padStart(2, '0');
    const ms = String(d.getMilliseconds()).padStart(3, '0');
    return `${hh}:${mm}:${ss}.${ms}`;
  }

  #appendConsole(line, category = 'sys') {
    const ts = this.#formatTimestamp();
    const formatted = `[${ts}] ${line}`;
    this.consoleEntries.push({ ts, category, text: formatted });
    if (this.consoleEntries.length > 300) this.consoleEntries.shift();

    this.consoleLines.push(formatted);
    if (this.consoleLines.length > 100) this.consoleLines.shift();
    this.#renderConsole();
  }

  #matchesConsoleFilter(entry) {
    if (this.consoleFilter === 'all') return true;
    if (this.consoleFilter === 'cmd_ack') {
      return entry.category === 'cmd' || entry.category === 'ack' || entry.category === 'status' || entry.category === 'sys';
    }
    if (this.consoleFilter === 'safety_err') {
      return entry.category === 'error' || entry.category === 'safety' || entry.category === 'status';
    }
    if (this.consoleFilter === 'telemetry') {
      return entry.category === 'telemetry';
    }
    return true;
  }

  #renderConsole() {
    const pre = $('hw-serial-console');
    if (!pre) return;
    const filtered = this.consoleEntries.filter((e) => this.#matchesConsoleFilter(e));
    if (filtered.length === 0) {
      pre.textContent = this.consoleEntries.length === 0
        ? 'Console siap (Offline). Motor tidak pernah dijalankan otomatis saat koneksi.'
        : `Tidak ada log untuk filter '${this.consoleFilter}'.`;
      return;
    }
    pre.textContent = filtered.map((e) => e.text).join('\n');
    pre.scrollTop = pre.scrollHeight;
  }

  #buildTroubleshootText() {
    const diag = this.getDiagnostics();
    const header = [
      '=== A* ROBOT PLANNER TROUBLESHOOT LOG ===',
      `ExportedAt : ${new Date().toISOString()}`,
      `Transport  : ${diag.connection?.mode || 'offline'} (connected=${Boolean(diag.connection?.connected)})`,
      `Board/MCU  : ${diag.latestId ? `${diag.latestId.mcu} / ${diag.latestId.board} (FW ${diag.latestId.fwVersion})` : 'unidentified'}`,
      `MQTT State : ${diag.mqtt ? `host=${diag.mqtt.host}, robotId=${diag.mqtt.robotId}, auth=${diag.mqtt.authState}, sub=${diag.mqtt.subscriptionState}, latency=${diag.mqtt.lastLatencyMs ?? '--'}ms` : 'N/A'}`,
      `Last ACK   : ${diag.latestAck ? `${diag.latestAck.cmd} (${diag.latestAck.cmdId}) ok=${diag.latestAck.ok} code=${diag.latestAck.code} msg=${diag.latestAck.message}` : 'none'}`,
      `Last Tel   : ${diag.latestTelemetry ? `state=${diag.latestTelemetry.navState}, armed=${diag.latestTelemetry.armed}, fault=${diag.latestTelemetry.fault}, pwm=${diag.latestTelemetry.lPwm}/${diag.latestTelemetry.rPwm}, reverse=${diag.latestTelemetry.backupDistanceCm?.toFixed?.(1) ?? '--'}/${diag.latestTelemetry.obstacleBackupDistanceCm?.toFixed?.(1) ?? '--'}cm, probe=${diag.latestTelemetry.postBackupProbe}, front=${diag.latestTelemetry.frontCm ?? '--'}cm, enc=${diag.latestTelemetry.encLeftTicks ?? '-'}/${diag.latestTelemetry.encRightTicks ?? '-'}, imuOk=${diag.latestTelemetry.imuOk}, yaw=${diag.latestTelemetry.yawDeg}` : 'none'}`,
      `Filter     : ${this.consoleFilter} (${this.consoleEntries.length} total entries)`,
      '--- LOG STREAM ---'
    ];
    const lines = this.consoleEntries
      .filter((e) => this.#matchesConsoleFilter(e))
      .map((e) => e.text);
    return [...header, ...lines].join('\n');
  }

  #computeSafetyGating() {
    const conn = this.connectionState.connected;
    const mode = this.connectionState.mode;
    const isMqttConn = conn && (mode === 'mqtt' || mode === 'mqtt_mock');
    const adapter = isMqttConn ? this.#getActiveMqttAdapter() : null;
    const mqttSt = adapter ? adapter.connectionState() : null;

    const tel = this.latestTelemetry;
    const now = Date.now();
    let brokerState = conn ? 'connected' : 'disconnected';
    let deviceState = conn ? 'online' : 'offline';
    let telemetryHealth = tel ? ((now - (tel.receivedAt || 0) <= 3500) ? 'fresh' : 'stale') : 'missing';

    if (isMqttConn && mqttSt) {
      brokerState = mqttSt.brokerState;
      deviceState = mqttSt.deviceState;
      telemetryHealth = mqttSt.telemetryHealth;
    }

    const fault = tel?.fault || 'NONE';
    const armed = Boolean(tel?.armed);
    const imuOk = tel ? tel.imuOk : null;
    const robotState = !tel
      ? (conn ? 'UNKNOWN' : 'DISARMED')
      : (fault === 'ESTOP' ? 'ESTOP' : (tel.navState || (armed ? 'ARMED_IDLE' : 'DISARMED')));

    const deviceReady = isMqttConn
      ? (deviceState === 'online' && telemetryHealth === 'fresh')
      : conn;

    const canArm = deviceReady && fault === 'NONE';
    const canGo = deviceReady && armed && fault === 'NONE' && imuOk !== false;
    const canManual = isMqttConn && deviceReady && armed && fault === 'NONE';
    const canDisarm = conn;
    const canEstop = conn; // Always independent of telemetry freshness/device state
    const canClearFault = conn && (!isMqttConn || deviceState === 'online');
    const canCalibrateImu = isMqttConn && deviceState === 'online' && !['MOVING', 'TURNING', 'BACKUP', 'MANUAL'].includes(robotState);

    let disabledReason = '';
    if (!conn) {
      disabledReason = 'Belum terhubung. Pilih Web Serial, MQTT Wireless (ESP32), atau Mock (Offline).';
    } else if (isMqttConn && deviceState !== 'online') {
      disabledReason = 'Broker terhubung, tetapi perangkat ESP32 sedang offline — ARM & GO dinonaktifkan.';
    } else if (isMqttConn && telemetryHealth === 'missing') {
      disabledReason = 'Menunggu frame telemetry pertama dari ESP32 — ARM & GO dinonaktifkan.';
    } else if (isMqttConn && telemetryHealth === 'stale') {
      disabledReason = 'Telemetry stale (> 3,5 detik tanpa pembaruan) — perintah gerak dikunci untuk keselamatan.';
    } else if (fault !== 'NONE') {
      disabledReason = `Fault aktif (${fault}) — klik Reset Fault sebelum mengaktifkan ARM.`;
    } else if (!armed) {
      disabledReason = 'Perangkat siap (DISARMED). Klik ARM secara eksplisit untuk mengaktifkan GO atau WASD.';
    } else if (imuOk === false) {
      disabledReason = 'Robot ARMED (IMU offline): Uji Gerak Manual (WASD) tersedia, tetapi navigasi otonom GO dikunci.';
    } else {
      disabledReason = 'Perangkat ARMED & telemetry Fresh — siap menerima perintah GO atau Uji Gerak Manual (WASD).';
    }

    return {
      conn,
      mode,
      isMqttConn,
      mqttSt,
      brokerState,
      deviceState,
      telemetryHealth,
      robotState,
      canArm,
      canGo,
      canManual,
      canDisarm,
      canEstop,
      canClearFault,
      canCalibrateImu,
      disabledReason
    };
  }

  #renderConnectionAndTelemetry() {
    const g = this.#computeSafetyGating();
    const { conn, mode, isMqttConn } = g;
    const isMock = mode === 'mock' || mode === 'mqtt_mock';

    $('btn-hw-disconnect').disabled = !conn;
    if ($('btn-mqtt-disconnect')) $('btn-mqtt-disconnect').disabled = !isMqttConn;
    if ($('btn-mqtt-transfer-mission')) $('btn-mqtt-transfer-mission').disabled = !(isMqttConn && g.deviceState === 'online');
    $('btn-hw-arm').disabled = !g.canArm;
    $('btn-hw-disarm').disabled = !g.canDisarm;
    $('btn-hw-estop').disabled = !g.canEstop;
    $('btn-hw-go').disabled = !g.canGo;
    $('btn-hw-clear-fault').disabled = !g.canClearFault;
    if ($('btn-hw-cal-imu')) $('btn-hw-cal-imu').disabled = !g.canCalibrateImu;
    if ($('btn-hw-reset-enc')) $('btn-hw-reset-enc').disabled = !g.canCalibrateImu;
    if ($('btn-hw-prepare-all')) $('btn-hw-prepare-all').disabled = !g.canCalibrateImu || Boolean(this._preparingAll);
    if ($('btn-hw-apply-all')) $('btn-hw-apply-all').disabled = !g.canCalibrateImu;
    if ($('btn-hw-save-preset')) $('btn-hw-save-preset').disabled = ['MOVING', 'TURNING', 'BACKUP', 'MANUAL'].includes(g.robotState);
    if ($('btn-onboard-plan')) $('btn-onboard-plan').disabled = !(isMqttConn && g.deviceState === 'online' && !['MOVING', 'TURNING', 'BACKUP', 'MANUAL'].includes(g.robotState));

    for (const id of ['btn-wasd-w', 'btn-wasd-a', 'btn-wasd-s', 'btn-wasd-d', 'btn-wasd-stop']) {
      const el = $(id);
      if (el) el.disabled = !g.canManual;
    }

    // Update explicit 4-state strip
    const brokerLabels = { connected: 'Terhubung', connecting: 'Menghubungkan', reconnecting: 'Rekoneksi', disconnected: 'Terputus' };
    const deviceLabels = { online: 'Online', stale: 'Stale', offline: 'Offline' };
    const telLabels = { fresh: 'Fresh', stale: 'Stale', missing: 'Belum Ada' };
    if ($('state-broker')) $('state-broker').textContent = isMqttConn || this.activeTransportKind === 'mqtt' ? (brokerLabels[g.brokerState] || g.brokerState) : (conn ? 'Lokal (Serial)' : 'Terputus');
    if ($('state-device')) $('state-device').textContent = deviceLabels[g.deviceState] || g.deviceState;
    if ($('state-telemetry')) $('state-telemetry').textContent = telLabels[g.telemetryHealth] || g.telemetryHealth;
    if ($('state-robot')) $('state-robot').textContent = g.robotState;

    const reasonEl = $('monitor-safety-reason');
    if (reasonEl) reasonEl.textContent = g.disabledReason;

    const badge = $('hw-conn-status');
    let connLabel = 'Offline';
    if (conn) {
      if (mode === 'mqtt') connLabel = 'MQTT WSS (Live)';
      else if (mode === 'mqtt_mock') connLabel = 'MQTT MOCK (Offline)';
      else if (mode === 'mock') connLabel = `MOCK (Offline) @ ${this.connectionState.baudRate}`;
      else connLabel = `Web Serial @ ${this.connectionState.baudRate}`;
    }
    badge.textContent = connLabel;
    badge.dataset.state = conn ? (isMock ? 'warning' : 'ok') : 'idle';

    // Sync topbar connection pill & monitor source provenance badge
    const topConn = $('topbar-conn-chip');
    const topConnText = $('topbar-conn-text');
    if (topConn && topConnText) {
      topConn.dataset.state = badge.dataset.state;
      topConnText.textContent = conn
        ? (mode === 'mqtt' ? 'MQTT WSS' : (isMock ? 'MOCK' : 'Web Serial'))
        : 'Offline';
    }

    const srcBadge = $('monitor-source-badge');
    if (srcBadge) {
      if (!conn) {
        srcBadge.dataset.source = 'untested';
        srcBadge.textContent = 'DISCONNECTED';
      } else if (isMock) {
        srcBadge.dataset.source = 'mock';
        srcBadge.textContent = mode === 'mqtt_mock' ? 'DATA: MOCK MQTT' : 'DATA: MOCK (OFFLINE)';
      } else if (mode === 'mqtt') {
        srcBadge.dataset.source = 'planned';
        srcBadge.textContent = 'MQTT WIRELESS LIVE';
      } else {
        srcBadge.dataset.source = 'planned';
        srcBadge.textContent = 'WEB SERIAL LIVE';
      }
    }

    const offlineBanner = $('monitor-offline-banner');
    if (offlineBanner) {
      offlineBanner.hidden = conn;
    }

    // Update MQTT diagnostics table
    const mqttDiag = $('mqtt-diagnostics-body');
    if (mqttDiag) {
      const adapter = this.activeTransportKind === 'mqtt_mock' ? this.mockMqttClient : this.mqttClient;
      const st = adapter.connectionState();
      const robotIdInput = $('mqtt-robot-id')?.value?.trim() || st.robotId || '001';
      let topicsPreview = `astar/robot/${robotIdInput}/{telemetry,status,ack,event}`;
      try {
        const t = buildMqttTopics(robotIdInput);
        topicsPreview = `${t.base}/{telemetry,status,ack,event}`;
      } catch { /* keep fallback */ }

      const statusMap = {
        sending: 'Mengirim...',
        acknowledged: 'Diterima (ACK)',
        rejected: 'Ditolak',
        timeout: 'Timeout',
        cancelled: 'Dibatalkan'
      };
      const cmdSt = this.latestCommandState || st.lastCommandState;
      let ackSummary = '--';
      if (cmdSt) {
        const label = statusMap[cmdSt.status] || cmdSt.status;
        const lat = cmdSt.latencyMs != null ? ` · ${cmdSt.latencyMs} ms` : '';
        const codeTag = cmdSt.code ? ` [${cmdSt.code}]` : '';
        ackSummary = `${cmdSt.cmd} (${cmdSt.cmdId}) — ${label}${codeTag}${lat}`;
      } else if (this.latestAck) {
        ackSummary = `${this.latestAck.cmd} (${this.latestAck.cmdId}) -> ${this.latestAck.code}${st.lastLatencyMs != null ? ` · ${st.lastLatencyMs} ms` : ''}`;
      }
      const lastMsgStr = st.lastMessageAt ? new Date(st.lastMessageAt).toLocaleTimeString() : '--';
      const reconnStr = st.reconnecting
        ? `Rekoneksi (#${st.reconnectAttempts}, ${(st.nextReconnectDelayMs / 1000).toFixed(0)} dtk)`
        : (st.connected ? 'Stabil' : 'Idle');
      const staleStr = st.deviceStatusStale ? ' (RETAINED STALE)' : '';

      mqttDiag.innerHTML = `
        <tr><th>Broker / Auth</th><td>${st.connected ? `Terhubung (${st.host})` : 'Terputus'} · auth=${st.authState}${staleStr}</td></tr>
        <tr><th>Perangkat / Telemetry</th><td>${deviceLabels[st.deviceState] || st.deviceState} · ${telLabels[st.telemetryHealth] || st.telemetryHealth}${st.pendingAckCount > 0 ? ` · ${st.pendingAckCount} pending ACK` : ''}</td></tr>
        <tr><th>Langganan / Topik</th><td>${st.subscriptionState} · ${topicsPreview}</td></tr>
        <tr><th>Status Perintah (ACK)</th><td>${ackSummary}</td></tr>
        <tr><th>Pesan Terakhir / Rekoneksi</th><td>${lastMsgStr} · ${reconnStr}</td></tr>
      `;
    }

    if (typeof this.onStateChange === 'function') {
      this.onStateChange();
    }

    const body = $('hw-telemetry-body');
    const idStr = this.latestId
      ? `${this.latestId.mcu} / ${this.latestId.board} (FW ${this.latestId.fwVersion})`
      : 'Belum teridentifikasi';

    if (!this.latestTelemetry) {
      body.innerHTML = `
        <tr><th>Identitas Board</th><td>${idStr}</td></tr>
        <tr><th>Telemetri</th><td>Menunggu frame telemetri…</td></tr>
      `;
      return;
    }

    const t = this.latestTelemetry;
    const frontStr = Number.isFinite(t.frontCm) ? `${t.frontCm.toFixed(1)} cm` : 'N/A';
    const usStr = (Number.isFinite(t.leftCm) || Number.isFinite(t.rightCm))
      ? `L=${Number.isFinite(t.leftCm) ? t.leftCm.toFixed(1) : '--'} / F=${Number.isFinite(t.frontCm) ? t.frontCm.toFixed(1) : '--'} / R=${Number.isFinite(t.rightCm) ? t.rightCm.toFixed(1) : '--'} cm`
      : `Front=${frontStr}`;
    const encStr = (Number.isFinite(t.encLeftTicks) && Number.isFinite(t.encRightTicks))
      ? `L=${t.encLeftTicks} / R=${t.encRightTicks}`
      : 'Not reported';
    const ctxParams = typeof this.getPlanContext === 'function' ? this.getPlanContext()?.params : null;
    const wheelR = Number(ctxParams?.rr) || 3.25;
    const ppr = Math.max(1, Number(ctxParams?.ppr) || 20);
    const cmPerTick = (2 * Math.PI * wheelR) / ppr;
    const distStr = (Number.isFinite(t.encLeftTicks) && Number.isFinite(t.encRightTicks))
      ? `${(0.5 * (t.encLeftTicks + t.encRightTicks) * cmPerTick).toFixed(1)} cm`
      : '--';
    const vel = this._wheelVel || { vL: 0, vR: 0, vAvg: 0 };
    const velStr = `v=${vel.vAvg.toFixed(1)} cm/s (L=${vel.vL.toFixed(1)}, R=${vel.vR.toFixed(1)})`;
    const imuStr = typeof t.imuOk === 'boolean' ? (t.imuOk ? 'OK' : 'FAULT') : 'Not reported';
    const srcLabel = t.dataSource || (isMock ? 'mock' : 'serial');

    body.innerHTML = `
      <tr><th>Identitas Board</th><td>${idStr} · Source: ${srcLabel}</td></tr>
      <tr><th>Pose &amp; Ultrasonic</th><td>(${t.xCm.toFixed(1)}, ${t.yCm.toFixed(1)}) cm | θ=${t.yawDeg.toFixed(1)}° | ${usStr}</td></tr>
      <tr><th>Motor PWM (L / R)</th><td>${t.lPwm} / ${t.rPwm} | Enc: ${encStr} | IMU: ${imuStr}</td></tr>
      <tr><th>Jarak &amp; Kecepatan</th><td>${distStr} | ${velStr} (D=${(wheelR * 2).toFixed(2)} cm, PPR=${ppr})</td></tr>
      <tr><th>State / Safety</th><td>${t.navState} | Armed=${t.armed ? 'YES' : 'NO'} | Fault=${t.fault}${t.missionId ? ` | Mission=${t.missionId}` : ''}</td></tr>
      <tr><th>Reverse Recovery</th><td>${Number.isFinite(t.backupDistanceCm) ? `${t.backupDistanceCm.toFixed(1)} cm` : '--'} / target ${Number.isFinite(t.obstacleBackupDistanceCm) ? `${t.obstacleBackupDistanceCm.toFixed(1)} cm` : '--'} | Probe=${t.postBackupProbe ? 'ACTIVE' : 'NO'} | PWM=${t.lPwm}/${t.rPwm}</td></tr>
    `;
  }

  async sendSetPose(xCm, yCm) {
    const adapter = this.#getActiveMqttAdapter();
    if (!adapter) return { ok: false, skipped: true };
    const x = Math.min(122, Math.max(0, Number(Number(xCm).toFixed(1))));
    const y = Math.min(122, Math.max(0, Number(Number(yCm).toFixed(1))));
    return adapter.sendCommand('SET_POSE', { xCm: x, yCm: y });
  }

  async sendPoseCorrection(dxCm, dyCm) {
    const adapter = this.#getActiveMqttAdapter();
    if (!adapter) return { ok: false, skipped: true, error: 'Live MQTT transport is not active.' };
    const dx = Number(Number(dxCm).toFixed(2));
    const dy = Number(Number(dyCm).toFixed(2));
    return adapter.sendCommand('QUEUE_POSE_CORRECTION', { dxCm: dx, dyCm: dy }, { ttlMs: 2500, ackTimeoutMs: 1200 });
  }

  #renderOnboardPlanSummary(detail) {
    const raw = String(detail || '').trim();
    if (!raw) return;
    const pick = (re) => (raw.match(re)?.[1] || '--');
    const goal = pick(/goal=([A-Z0-9]+)/i);
    const wps = pick(/wps=(\d+)/i);
    const dist = pick(/dist=([\d.]+cm)/i);
    const exp = pick(/exp=(\d+)/i);
    const timeMs = pick(/t=(\d+ms)/i);
    const pathStr = pick(/path=(.+)$/i);
    if ($('onboard-kpi-goal') && goal !== '--') {
      $('onboard-kpi-goal').textContent = goal === 'G2' ? 'G2 (106, 106)' : 'G1 (16, 106)';
    }
    if ($('onboard-kpi-wps')) $('onboard-kpi-wps').textContent = wps !== '--' ? `${wps} titik` : '--';
    if ($('onboard-kpi-dist')) $('onboard-kpi-dist').textContent = dist;
    if ($('onboard-kpi-perf')) $('onboard-kpi-perf').textContent = exp !== '--' ? `${exp} state · ${timeMs}` : timeMs;
    const out = $('onboard-plan-output');
    if (out) {
      out.textContent = `[ESP32 ONBOARD 3D A*] Goal=${goal} | Waypoints=${wps} | Jarak=${dist} | Expanded=${exp} (${timeMs})\nRute: ${pathStr !== '--' ? pathStr : raw}`;
    }
  }

  getDiagnostics() {
    const activeMqtt = this.#getActiveMqttAdapter();
    return {
      config: this.config,
      validation: this.lastValidation,
      connection: this.connectionState,
      mqtt: activeMqtt ? activeMqtt.connectionState() : null,
      latestId: this.latestId,
      latestTelemetry: this.latestTelemetry,
      latestAck: this.latestAck,
      lastGeneratedOk: this.lastGenerated ? this.lastGenerated.ok : null
    };
  }
}
