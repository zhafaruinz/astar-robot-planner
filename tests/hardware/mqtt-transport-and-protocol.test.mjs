import assert from 'node:assert/strict';
import { EventEmitter } from 'node:events';
import {
  DEFAULT_GOAL,
  DEFAULT_HEADING,
  DEFAULT_START,
  getDefaultParams
} from '../../js/core/constants.js';
import {
  computeBlockedGrid,
  computeSafetyRadius,
  createPresetWall,
  gridSizeForCell,
  snapPoint
} from '../../js/core/grid.js';
import { findPath } from '../../js/core/astar.js';
import { analyzeTrajectory } from '../../js/core/kinematics.js';
import { assertTransportContract } from '../../js/hardware/transportInterface.js';
import {
  DEFAULT_EMQX_CONFIG,
  assertNoWildcardTopic,
  buildMissionTransferFrames,
  buildMqttTopics,
  buildWssUrl,
  createCommandEnvelope,
  getPublishOptionsForTopic,
  parseMqttAck,
  parseMqttStatus,
  parseMqttTelemetry,
  validateIncomingCommand
} from '../../js/hardware/mqttProtocol.js';
import { MockMqttTransport, MqttWirelessTransport } from '../../js/hardware/mqttTransport.js';
import { HardwareSerialClient } from '../../js/hardware/serialTransport.js';
import { createDefaultHardwareConfig, exportHardwareConfigJson } from '../../js/hardware/configurationManager.js';
import { validateHardwareConfiguration } from '../../js/hardware/compatibilityValidator.js';
import { generateMultiMcuFirmware } from '../../js/hardware/firmwareGenerator.js';
import { buildProjectRecord } from '../../js/data/projectSchema.js';

function getBaselinePlan() {
  const params = getDefaultParams();
  const cell = 2;
  const N = gridSizeForCell(cell);
  const wall = createPresetWall(cell);
  const blocked = computeBlockedGrid(wall, N, cell, computeSafetyRadius(params.rw, params.rl, params.mg));
  const start = snapPoint(DEFAULT_START, cell, N);
  const goal = snapPoint(DEFAULT_GOAL, cell, N);
  const search = findPath({ N, cell, blocked, start, goal, startHeading: DEFAULT_HEADING, turnPenalty: params.tp });
  return { planResult: analyzeTrajectory(search.cells, cell, DEFAULT_HEADING, params), params };
}

const results = [];
async function test(name, fn) {
  await fn();
  results.push({ name, status: 'PASS' });
}

await test('1. MQTT topic construction, WSS URL builder, and wildcard prohibition', () => {
  const t = buildMqttTopics('001');
  assert.equal(t.cmd, 'astar/robot/001/cmd');
  assert.equal(t.telemetry, 'astar/robot/001/telemetry');
  assert.equal(t.status, 'astar/robot/001/status');
  assert.equal(t.ack, 'astar/robot/001/ack');
  assert.equal(t.event, 'astar/robot/001/event');

  const custom = buildMqttTopics('esp32-lab_2');
  assert.equal(custom.cmd, 'astar/robot/esp32-lab_2/cmd');

  assert.throws(() => buildMqttTopics('#'));
  assert.throws(() => buildMqttTopics('001/+'));
  assert.throws(() => assertNoWildcardTopic('astar/robot/#'));
  assert.throws(() => assertNoWildcardTopic('astar/robot/+/cmd'));

  assert.equal(
    buildWssUrl(),
    'wss://y0a61260.ala.asia-southeast1.emqxsl.com:8084/mqtt'
  );
});

await test('2. Command serialization, QoS rules, and no-retain enforcement on /cmd', () => {
  const env = createCommandEnvelope({ cmd: 'arm', seq: 1, ttlMs: 4000, issuedAt: 1000000 });
  assert.equal(env.v, '1.0');
  assert.equal(env.cmd, 'ARM');
  assert.equal(env.seq, 1);
  assert.equal(env.ttlMs, 4000);
  assert.ok(env.cmdId.startsWith('cmd-1-'));

  assert.throws(() => createCommandEnvelope({ cmd: 'FLY_AWAY', seq: 1 }));
  assert.throws(() => createCommandEnvelope({ cmd: 'ARM', seq: 0 }));
  assert.throws(() => createCommandEnvelope({ cmd: 'MISSION_BEGIN', seq: 1, args: {} }));

  const cmdOpts = getPublishOptionsForTopic('cmd');
  assert.equal(cmdOpts.qos, 1);
  assert.equal(cmdOpts.retain, false);

  const ackOpts = getPublishOptionsForTopic('ack');
  assert.equal(ackOpts.qos, 1);
  assert.equal(ackOpts.retain, false);

  const statusOpts = getPublishOptionsForTopic('status');
  assert.equal(statusOpts.retain, true);
});

await test('3. Incoming command validation: malformed, sequence, duplicate, expired, missing args', () => {
  const now = 2000000;
  const seen = new Set(['cmd-dup']);

  assert.equal(validateIncomingCommand('{bad json', { nowMs: now }).code, 'MALFORMED_JSON');
  assert.equal(
    validateIncomingCommand(JSON.stringify({ v: '9.9', cmdId: 'c1', cmd: 'PING', seq: 1, issuedAt: now, ttlMs: 5000 }), { nowMs: now }).code,
    'UNSUPPORTED_VERSION'
  );
  assert.equal(
    validateIncomingCommand(JSON.stringify({ v: '1.0', cmdId: 'cmd-dup', cmd: 'PING', seq: 2, issuedAt: now, ttlMs: 5000 }), { nowMs: now, lastSeq: 1, seenCmdIds: seen }).code,
    'DUPLICATE_COMMAND'
  );
  assert.equal(
    validateIncomingCommand(JSON.stringify({ v: '1.0', cmdId: 'c2', cmd: 'PING', seq: 3, issuedAt: now, ttlMs: 5000 }), { nowMs: now, lastSeq: 3, seenCmdIds: seen }).code,
    'INVALID_SEQUENCE'
  );
  assert.equal(
    validateIncomingCommand(JSON.stringify({ v: '1.0', cmdId: 'c3', cmd: 'PING', seq: 4, issuedAt: now - 6000, ttlMs: 5000 }), { nowMs: now, lastSeq: 3, seenCmdIds: seen }).code,
    'EXPIRED_COMMAND'
  );
  assert.equal(
    validateIncomingCommand(JSON.stringify({ v: '1.0', cmdId: 'c4', cmd: 'MISSION_COMMIT', seq: 5, issuedAt: now, ttlMs: 5000, args: {} }), { nowMs: now, lastSeq: 3, seenCmdIds: seen }).code,
    'MISSING_ARGUMENTS'
  );

  const valid = validateIncomingCommand(
    JSON.stringify({ v: '1.0', cmdId: 'c5', cmd: 'PING', seq: 5, issuedAt: now - 100, ttlMs: 5000, args: {} }),
    { nowMs: now, lastSeq: 3, seenCmdIds: seen }
  );
  assert.equal(valid.ok, true);
});

await test('4. Telemetry parsing, ACK parsing, and stale retained status detection', () => {
  const tel = parseMqttTelemetry(JSON.stringify({
    v: '1.0', tMs: 500, mcu: 'ESP32', board: 'esp32-devkit', fwVersion: '4.1.0-MQTT',
    xCm: 109.0, yCm: 15.0, yawDeg: 180.0, frontCm: 42.3, lPwm: 0, rPwm: 0,
    encLeftTicks: 120, encRightTicks: 118, imuOk: true, navState: 'DISARMED', armed: false, fault: 'NONE'
  }));
  assert.equal(tel.ok, true);
  assert.equal(tel.telemetry.dataSource, 'mqtt_hardware');
  assert.equal(tel.telemetry.encLeftTicks, 120);

  const ack = parseMqttAck(JSON.stringify({ v: '1.0', cmdId: 'cmd-1-aa', cmd: 'PING', ok: true, code: 'PONG' }));
  assert.equal(ack.ok, true);
  assert.equal(ack.ack.cmdId, 'cmd-1-aa');

  const now = 1_750_000_000_000;
  const freshStatus = parseMqttStatus(JSON.stringify({ v: '1.0', online: true, state: 'online', ts: now - 2000 }), { nowMs: now });
  assert.equal(freshStatus.status.stale, false);

  const staleStatus = parseMqttStatus(JSON.stringify({ v: '1.0', online: true, state: 'online', ts: now - 30000 }), { nowMs: now });
  assert.equal(staleStatus.status.stale, true);
});

await test('5. Mock MQTT transport: lifecycle, ACK, duplicate/expired rejection, E-STOP, mission transfer, safe disconnect', async () => {
  const events = [];
  const mock = new MockMqttTransport({ onEvent: (e) => events.push(e) });
  assertTransportContract(mock, 'MockMqttTransport');

  await mock.connect({ robotId: '001', telemetryIntervalMs: 0 });
  assert.equal(mock.connectionState().connected, true);
  assert.equal(mock.device.armed, false);

  // GO before ARM must be rejected
  const goFail = await mock.sendCommand('GO');
  assert.equal(goFail.ok, false);
  assert.equal(goFail.ack.code, 'NOT_ARMED');

  // PING returns correlated ACK
  const ping = await mock.sendCommand('PING');
  assert.equal(ping.ok, true);
  assert.equal(ping.ack.cmdId, ping.cmdId);
  assert.equal(ping.ack.code, 'PONG');

  // Duplicate cmdId rejected
  const dup = await mock.sendCommand('PING', {}, { cmdId: ping.cmdId });
  assert.equal(dup.ok, false);
  assert.equal(dup.ack.code, 'DUPLICATE_COMMAND');

  // Expired command rejected
  const exp = await mock.sendCommand('PING', {}, { issuedAt: Date.now() - 10000, ttlMs: 1000 });
  assert.equal(exp.ok, false);
  assert.equal(exp.ack.code, 'EXPIRED_COMMAND');

  // Chunked A* mission transfer
  const { planResult } = getBaselinePlan();
  const msn = await mock.transferMission({ waypoints: planResult.wp, startPose: { x: 109, y: 15, yawDeg: 180 } });
  assert.equal(msn.ok, true);
  assert.equal(mock.device.activeMission.waypoints.length, planResult.wp.length - 1);

  // ARM -> MANUAL WASD drive -> GO -> attempt overwriting active mission without authorization must fail
  assert.equal((await mock.sendCommand('ARM')).ok, true);
  const manualFwd = await mock.sendCommand('MANUAL', { lPwm: 180, rPwm: 180, durationMs: 800 });
  assert.equal(manualFwd.ok, true);
  assert.equal(mock.device.lPwm, 180);
  assert.equal(mock.device.rPwm, 180);
  assert.equal((await mock.sendCommand('GO')).ok, true);
  const overwriteBlocked = await mock.transferMission({ waypoints: planResult.wp, startPose: { x: 109, y: 15, yawDeg: 180 } });
  assert.equal(overwriteBlocked.ok, false);

  // E-STOP immediately halts motors & latches fault
  const estop = await mock.sendCommand('E-STOP');
  assert.equal(estop.ok, true);
  assert.equal(mock.device.armed, false);
  assert.equal(mock.device.lPwm, 0);
  assert.equal(mock.device.rPwm, 0);
  assert.equal(mock.device.fault, 'ESTOP');

  // Safe disconnect
  await mock.disconnect();
  assert.equal(mock.connectionState().connected, false);
});

await test('6. MqttWirelessTransport lifecycle, exponential backoff reconnect, and credential leak prevention', async () => {
  const SECRET_PW = 'SUPER_SECRET_TEST_PW_98765';
  const events = [];
  const publishedCalls = [];
  const subscribedTopics = [];
  let connectCount = 0;

  // Fake MQTT.js module for deterministic unit testing without live broker
  const fakeMqttLoader = async () => ({
    connect: (_url, _opts) => {
      connectCount += 1;
      const emitter = new EventEmitter();
      emitter.subscribe = (topic, _opts, cb) => {
        subscribedTopics.push(topic);
        cb(null);
      };
      emitter.publish = (topic, payload, opts, cb) => {
        publishedCalls.push({ topic, payload, opts });
        cb(null);
      };
      emitter.end = () => {};
      queueMicrotask(() => emitter.emit('connect'));
      return emitter;
    }
  });

  // Polyfill WebSocket presence for Node test environment
  const prevWs = globalThis.WebSocket;
  globalThis.WebSocket = function FakeWS() {};
  try {
    const transport = new MqttWirelessTransport({
      mqttLoader: fakeMqttLoader,
      onEvent: (e) => events.push(e)
    });
    assertTransportContract(transport, 'MqttWirelessTransport');

    const res = await transport.connect({
      host: DEFAULT_EMQX_CONFIG.host,
      port: DEFAULT_EMQX_CONFIG.wsPort,
      path: DEFAULT_EMQX_CONFIG.wsPath,
      robotId: '001',
      username: DEFAULT_EMQX_CONFIG.webUsername,
      password: SECRET_PW
    });
    assert.equal(res.ok, true);
    assert.equal(connectCount, 1);

    // Must subscribe to the 4 explicit topics, never '#'
    assert.deepEqual(subscribedTopics, [
      'astar/robot/001/telemetry',
      'astar/robot/001/status',
      'astar/robot/001/ack',
      'astar/robot/001/event'
    ]);
    // Initial publish must ONLY be ID (never ARM or GO) and retain=false
    assert.equal(publishedCalls.length, 1);
    assert.equal(JSON.parse(publishedCalls[0].payload).cmd, 'ID');
    assert.equal(publishedCalls[0].opts.retain, false);

    // Simulate unexpected close -> schedules exponential backoff reconnect
    transport.client.emit('close');
    const reconnEvt = events.find((e) => e.type === 'reconnect');
    assert.ok(reconnEvt, 'Expected reconnect event on unexpected close');
    assert.equal(reconnEvt.attempts, 1);
    assert.equal(reconnEvt.delayMs, 1000);

    // Verify password NEVER leaks into connectionState, events, or config/project JSON
    const stateJson = JSON.stringify(transport.connectionState());
    const eventsJson = JSON.stringify(events);
    assert.equal(stateJson.includes(SECRET_PW), false);
    assert.equal(eventsJson.includes(SECRET_PW), false);

    const hwWithAccidentalSecret = {
      ...createDefaultHardwareConfig('esp32-devkit'),
      mqttPassword: SECRET_PW
    };
    const exportedHwJson = exportHardwareConfigJson(hwWithAccidentalSecret, getDefaultParams());
    assert.equal(exportedHwJson.includes(SECRET_PW), false);

    const proj = buildProjectRecord({
      name: 'MQTT Security Check',
      hardwareConfig: createDefaultHardwareConfig('esp32-devkit')
    });
    assert.equal(JSON.stringify(proj).includes(SECRET_PW), false);

    await transport.disconnect({ clearCredentials: true });
    assert.equal(transport.connectionState().connected, false);
  } finally {
    if (prevWs === undefined) delete globalThis.WebSocket;
    else globalThis.WebSocket = prevWs;
  }
});

await test('7. ESP32-only MQTT compatibility, AVR blocking, and TLS CA firmware generation', () => {
  const { planResult, params } = getBaselinePlan();

  // Arduino Nano + MQTT must be BLOCKED
  const nanoMqtt = createDefaultHardwareConfig('arduino-nano-atmega328p');
  nanoMqtt.components.communication = 'comm-mqtt-esp32';
  const nanoVal = validateHardwareConfiguration(nanoMqtt, { waypointCount: 5 });
  assert.equal(nanoVal.status, 'BLOCKED');
  assert.equal(nanoVal.canGenerateFirmware, false);
  assert.ok(nanoVal.blockers.some((b) => b.code === 'MCU_COMPONENT_INCOMPATIBLE'));

  // ESP32 + MQTT must be valid and generate TLS-verified firmware (NO setInsecure)
  const espMqtt = createDefaultHardwareConfig('esp32-devkit');
  espMqtt.components.communication = 'comm-mqtt-esp32';
  const espGen = generateMultiMcuFirmware({
    hwConfig: espMqtt,
    planResult,
    params,
    startHeading: DEFAULT_HEADING
  });
  assert.equal(espGen.ok, true);
  assert.equal(espGen.transport, 'mqtt_tls');
  assert.ok(espGen.code.includes('#include <WiFiClientSecure.h>'));
  assert.ok(espGen.code.includes('#include <PubSubClient.h>'));
  assert.ok(espGen.code.includes('setCACert(ASTAR_EMQX_CA_CERT)'));
  assert.ok(espGen.code.includes('nowMs >= gLastHostMs'), 'Must guard uint32 underflow on host timeout');
  assert.ok(!espGen.code.includes('setInsecure('), 'Production firmware must NEVER call setInsecure()');

  // Serial transport still conforms to common transport contract
  const serial = new HardwareSerialClient();
  assertTransportContract(serial, 'HardwareSerialClient');
});

await test('8. Mission chunking validation (bounds & checksum)', () => {
  const empty = buildMissionTransferFrames({ waypoints: [[0, 0]] });
  assert.equal(empty.ok, false);

  const tooMany = Array.from({ length: 60 }, (_, i) => [i, i]);
  assert.equal(buildMissionTransferFrames({ waypoints: tooMany }).ok, false);

  const wps = Array.from({ length: 14 }, (_, i) => [10 + i * 5, 20]);
  const built = buildMissionTransferFrames({ waypoints: wps, startPose: { x: 10, y: 20, yawDeg: 0 } });
  assert.equal(built.ok, true);
  assert.equal(built.totalWaypoints, 13);
  assert.equal(built.totalChunks, 3); // 6 + 6 + 1
  assert.equal(built.frames.length, 5); // BEGIN + 3 CHUNKS + COMMIT
});

await test('9. pendingAcks lifecycle: sending, acknowledged, rejected, timeout, duplicate/late ACK, and disconnect cleanup', async () => {
  const prevWs = globalThis.WebSocket;
  globalThis.WebSocket = class FakeWS {};
  try {
    const events = [];
    const handlers = {};
    const fakeClient = {
      on(ev, fn) { handlers[ev] = fn; },
      emit(ev, ...args) { handlers[ev]?.(...args); },
      subscribe(_t, _o, cb) { cb?.(null); },
      publish(_t, _p, _o, cb) { cb?.(null); },
      end() {}
    };
    const fakeMqttLoader = async () => ({
      default: {
        connect() {
          queueMicrotask(() => fakeClient.emit('connect'));
          return fakeClient;
        }
      }
    });

    const transport = new MqttWirelessTransport({
      mqttLoader: fakeMqttLoader,
      ackTimeoutMs: 260,
      onEvent: (e) => events.push(e)
    });

    await transport.connect({
      host: DEFAULT_EMQX_CONFIG.host,
      port: DEFAULT_EMQX_CONFIG.wsPort,
      path: DEFAULT_EMQX_CONFIG.wsPath,
      robotId: '001',
      username: DEFAULT_EMQX_CONFIG.webUsername,
      password: 'session-only-test-pw'
    });

    // 1) Normal ACK + duplicate ACK ignored
    const sentArm = await transport.sendCommand('ARM', {}, { ackTimeoutMs: 400 });
    assert.equal(sentArm.ok, true);
    assert.equal(sentArm.ackPending, true);
    assert.ok(transport.pendingAcks.has(sentArm.cmdId));

    const ackPayload = JSON.stringify({
      v: '1.0', cmdId: sentArm.cmdId, cmd: 'ARM', ok: true, code: 'ARMED', message: 'Armed idle', ts: Date.now()
    });
    fakeClient.emit('message', 'astar/robot/001/ack', Buffer.from(ackPayload), { retain: false });
    assert.equal(transport.pendingAcks.has(sentArm.cmdId), false);
    assert.equal(transport.connectionState().lastCommandState?.status, 'acknowledged');

    // Duplicate ACK for same cmdId emits duplicate_ack
    fakeClient.emit('message', 'astar/robot/001/ack', Buffer.from(ackPayload), { retain: false });
    assert.ok(events.some((e) => e.type === 'duplicate_ack' && e.parsed.cmdId === sentArm.cmdId));

    // 2) Individual timeout + late ACK handling
    const sentGo = await transport.sendCommand('GO', {}, { ackTimeoutMs: 260 });
    assert.ok(transport.pendingAcks.has(sentGo.cmdId));
    await new Promise((r) => setTimeout(r, 340));
    assert.equal(transport.pendingAcks.has(sentGo.cmdId), false);
    assert.ok(events.some((e) => e.type === 'command_state' && e.state.cmdId === sentGo.cmdId && e.state.status === 'timeout'));

    const latePayload = JSON.stringify({
      v: '1.0', cmdId: sentGo.cmdId, cmd: 'GO', ok: true, code: 'NAV_STARTED', message: 'Late', ts: Date.now()
    });
    fakeClient.emit('message', 'astar/robot/001/ack', Buffer.from(latePayload), { retain: false });
    assert.ok(events.some((e) => e.type === 'late_ack' && e.parsed.cmdId === sentGo.cmdId));

    // 3) Pending command cleaned up on disconnect
    const sentPing = await transport.sendCommand('PING', {}, { ackTimeoutMs: 2000 });
    assert.ok(transport.pendingAcks.has(sentPing.cmdId));
    await transport.disconnect({ clearCredentials: true, sendSafeDisarm: false });
    assert.equal(transport.pendingAcks.size, 0);
  } finally {
    if (prevWs === undefined) delete globalThis.WebSocket;
    else globalThis.WebSocket = prevWs;
  }
});

await test('10. Explicit 4-state separation (broker, device, telemetry health, robot state)', async () => {
  const prevWs = globalThis.WebSocket;
  globalThis.WebSocket = class FakeWS {};
  try {
    const handlers = {};
    const fakeClient = {
      on(ev, fn) { handlers[ev] = fn; },
      emit(ev, ...args) { handlers[ev]?.(...args); },
      subscribe(_t, _o, cb) { cb?.(null); },
      publish(_t, _p, _o, cb) { cb?.(null); },
      end() {}
    };
    const fakeMqttLoader = async () => ({
      default: {
        connect() {
          queueMicrotask(() => fakeClient.emit('connect'));
          return fakeClient;
        }
      }
    });

    const transport = new MqttWirelessTransport({
      mqttLoader: fakeMqttLoader,
      telemetryStaleMs: 200
    });

    // Before connect: all disconnected/offline/missing
    const s0 = transport.connectionState();
    assert.equal(s0.brokerState, 'disconnected');
    assert.equal(s0.deviceState, 'offline');
    assert.equal(s0.telemetryHealth, 'missing');

    await transport.connect({
      host: DEFAULT_EMQX_CONFIG.host,
      port: DEFAULT_EMQX_CONFIG.wsPort,
      path: DEFAULT_EMQX_CONFIG.wsPath,
      robotId: '001',
      username: DEFAULT_EMQX_CONFIG.webUsername,
      password: 'session-only-test-pw'
    });

    // Broker connected, but NO device status or telemetry yet -> device offline & telemetry missing
    const s1 = transport.connectionState();
    assert.equal(s1.brokerState, 'connected');
    assert.equal(s1.deviceState, 'offline');
    assert.equal(s1.telemetryHealth, 'missing');

    // Fresh telemetry arrives -> device online & telemetry fresh
    const tel = JSON.stringify({
      v: '1.0', tMs: 1000, mcu: 'ESP32', board: 'esp32-devkit', fwVersion: '4.1.0-MQTT',
      xCm: 109, yCm: 15, yawDeg: 180, frontCm: 50, lPwm: 0, rPwm: 0,
      encLeftTicks: 0, encRightTicks: 0, imuOk: true, navState: 'ARMED_IDLE',
      armed: true, fault: 'NONE', dataSource: 'mqtt_hardware'
    });
    fakeClient.emit('message', 'astar/robot/001/telemetry', Buffer.from(tel), { retain: false });
    const s2 = transport.connectionState();
    assert.equal(s2.deviceState, 'online');
    assert.equal(s2.telemetryHealth, 'fresh');
    assert.equal(s2.robotState, 'ARMED_IDLE');

    // After telemetryStaleMs -> telemetry becomes stale, device becomes stale
    await new Promise((r) => setTimeout(r, 260));
    const s3 = transport.connectionState();
    assert.equal(s3.brokerState, 'connected');
    assert.equal(s3.telemetryHealth, 'stale');
    assert.equal(s3.deviceState, 'stale');

    await transport.disconnect({ clearCredentials: true, sendSafeDisarm: false });
  } finally {
    if (prevWs === undefined) delete globalThis.WebSocket;
    else globalThis.WebSocket = prevWs;
  }
});

await test('11. Strict mission transfer (chunk order, missionId mismatch, checksum) & firmware validation hooks', async () => {
  const mock = new MockMqttTransport();
  await mock.connect({ robotId: '001', telemetryIntervalMs: 0 });

  // Begin mission expecting 2 chunks
  const b1 = await mock.sendCommand('MISSION_BEGIN', {
    missionId: 'msn-order-1', totalWaypoints: 7, totalChunks: 2, startX: 10, startY: 10, startYaw: 0, forceOverwrite: false
  });
  assert.equal(b1.ok, true);

  // Out-of-order chunkIndex (1 before 0) must be rejected
  const badOrder = await mock.sendCommand('MISSION_CHUNK', {
    missionId: 'msn-order-1', chunkIndex: 1, waypoints: [[20, 20]]
  });
  assert.equal(badOrder.ok, false);
  assert.equal(badOrder.ack.code, 'INVALID_CHUNK_ORDER');

  // Wrong missionId must be rejected
  const badId = await mock.sendCommand('MISSION_CHUNK', {
    missionId: 'msn-wrong', chunkIndex: 0, waypoints: [[15, 15]]
  });
  assert.equal(badId.ok, false);
  assert.equal(badId.ack.code, 'MISSION_ID_MISMATCH');

  // Valid chunks followed by bad checksum must be rejected without overwriting active mission
  await mock.sendCommand('MISSION_CHUNK', {
    missionId: 'msn-order-1', chunkIndex: 0, waypoints: [[1, 1], [2, 2], [3, 3], [4, 4], [5, 5], [6, 6]]
  });
  await mock.sendCommand('MISSION_CHUNK', {
    missionId: 'msn-order-1', chunkIndex: 1, waypoints: [[7, 7]]
  });
  const badCrc = await mock.sendCommand('MISSION_COMMIT', {
    missionId: 'msn-order-1', checksum: 99999
  });
  assert.equal(badCrc.ok, false);
  assert.equal(badCrc.ack.code, 'CHECKSUM_MISMATCH');
  assert.equal(mock.device.activeMission, null);

  await mock.disconnect();

  // Verify generated ESP32 MQTT firmware contains full validation hooks
  const { planResult, params } = getBaselinePlan();
  const espMqtt = createDefaultHardwareConfig('esp32-devkit');
  espMqtt.components.communication = 'comm-mqtt-esp32';
  const gen = generateMultiMcuFirmware({ hwConfig: espMqtt, planResult, params, startHeading: DEFAULT_HEADING });
  assert.equal(gen.ok, true);
  assert.ok(gen.code.includes('extractJsonInt64'));
  assert.ok(gen.code.includes('validateCommandFreshness'));
  assert.ok(gen.code.includes('computeMissionChecksum'));
  assert.ok(gen.code.includes('INVALID_CHUNK_ORDER'));
  assert.ok(gen.code.includes('MISSION_ID_MISMATCH'));
  assert.ok(gen.code.includes('CHECKSUM_MISMATCH'));
});

await test('12. CALIBRATE_IMU command lifecycle & Dual-Encoder Sync PID in generated ESP32 firmware', async () => {
  const mock = new MockMqttTransport({ robotId: '001' });
  await mock.connect();
  mock.device.yawDeg = 37.5;

  // Allowed when stationary (DISARMED) -> resets yaw to requested targetYawDeg
  const calOk = await mock.sendCommand('CALIBRATE_IMU', { targetYawDeg: 90 });
  assert.equal(calOk.ok, true);
  assert.equal(calOk.ack.code, 'IMU_CALIBRATED');
  assert.equal(mock.device.yawDeg, 90);

  // RESET_ENC allowed when stationary (DISARMED), blocked while MOVING
  mock.device.encLeftTicks = 42;
  mock.device.encRightTicks = 39;
  const resetOk = await mock.sendCommand('RESET_ENC');
  assert.equal(resetOk.ok, true);
  assert.equal(resetOk.ack.code, 'ENC_RESET');
  assert.equal(mock.device.encLeftTicks, 0);
  assert.equal(mock.device.encRightTicks, 0);

  // Rejected while MOVING
  await mock.sendCommand('ARM');
  await mock.sendCommand('GO');
  const calBlocked = await mock.sendCommand('CALIBRATE_IMU', { targetYawDeg: 180 });
  assert.equal(calBlocked.ok, false);
  assert.equal(calBlocked.ack.code, 'ROBOT_MOVING');
  const resetBlocked = await mock.sendCommand('RESET_ENC');
  assert.equal(resetBlocked.ok, false);
  assert.equal(resetBlocked.ack.code, 'ROBOT_MOVING');
  await mock.disconnect();

  // Verify generated ESP32 Dual-Encoder MQTT firmware contains CALIBRATE_IMU, RESET_ENC, Side-US Assist & PID
  const { planResult, params } = getBaselinePlan();
  const espMqtt = createDefaultHardwareConfig('esp32-devkit');
  espMqtt.components.motorDriver = 'driver-l293d';
  espMqtt.components.distanceSensor = 'distance-ultrasonic-triple';
  espMqtt.components.communication = 'comm-mqtt-esp32';
  espMqtt.sensors.encoderMode = 'dual';
  const gen = generateMultiMcuFirmware({ hwConfig: espMqtt, planResult, params, startHeading: DEFAULT_HEADING });
  assert.equal(gen.ok, true);
  assert.ok(gen.code.includes('#define SINGLE_ENCODER_RIGHT 0'));
  assert.ok(gen.code.includes('bool recalibrateImu('));
  assert.ok(gen.code.includes('strcmp(cmd, "CALIBRATE_IMU") == 0'));
  assert.ok(gen.code.includes('strcmp(cmd, "RESET_ENC") == 0'));
  assert.ok(gen.code.includes('const float OPEN_SIDE_CM'));
  assert.ok(gen.code.includes('const float KP_ENC'));
  assert.ok(gen.code.includes('float errEnc = (float)(dL - dR);'));
});

console.log(`ALL ${results.length} MQTT WIRELESS & PROTOCOL TESTS PASSED:`);
for (const r of results) {
  console.log(`  [PASS] ${r.name}`);
}
