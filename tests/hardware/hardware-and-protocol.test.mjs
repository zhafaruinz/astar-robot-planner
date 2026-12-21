import assert from 'node:assert/strict';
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
import {
  getBoardById,
  listBoards,
  registerBoardProfile
} from '../../js/hardware/boardRegistry.js';
import {
  getComponentById,
  listComponents,
  registerComponent
} from '../../js/hardware/componentRegistry.js';
import { validateHardwareConfiguration } from '../../js/hardware/compatibilityValidator.js';
import {
  createDefaultHardwareConfig,
  exportHardwareConfigJson,
  parseHardwareConfigJson,
  setPinInConfig,
  switchBoardInConfig
} from '../../js/hardware/configurationManager.js';
import { generateMultiMcuFirmware } from '../../js/hardware/firmwareGenerator.js';
import { encodeCommand, parseProtocolLine } from '../../js/hardware/telemetryParser.js';
import { HardwareSerialClient } from '../../js/hardware/serialTransport.js';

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

await test('1. Board profile loading (Arduino Nano + 5 ESP32 variants + extensibility)', () => {
  const nano = getBoardById('arduino-nano-atmega328p');
  assert.equal(nano.mcu, 'ATmega328P');
  assert.equal(nano.memory.sramBytes, 2048);
  assert.equal(nano.fqbn, 'arduino:avr:nano:cpu=atmega328');

  const espBoards = listBoards('esp32');
  assert.equal(espBoards.length, 5);
  assert.equal(getBoardById('esp32-s2-devkit').peripherals.ble, false);
  assert.equal(getBoardById('esp32-c6-devkit').peripherals.zigbeeThread, true);

  registerBoardProfile({
    id: 'test-rp2040-pico',
    name: 'Raspberry Pi Pico (Extension Test)',
    family: 'rp2040',
    mcu: 'RP2040',
    memory: { flashBytes: 2097152, sramBytes: 262144 },
    peripherals: { uartCount: 2, i2cCount: 2, spiCount: 2, maxHardwareInterrupts: 26 },
    pins: { digital: [], pwm: [], externalInterrupt: [], reservedSerial: [], i2c: {} }
  });
  assert.ok(getBoardById('test-rp2040-pico'));
});

await test('2. Component registry loading & modular extension', () => {
  assert.ok(listComponents('motor_driver').length >= 2);
  assert.ok(getComponentById('imu-mpu6050').driverStatus === 'implemented');
  assert.ok(getComponentById('comm-wifi-esp32').driverStatus === 'extension_interface');
  registerComponent({
    id: 'test-custom-imu',
    name: 'Test Custom IMU',
    category: 'imu',
    supportedFamilies: ['esp32'],
    driverStatus: 'extension_interface',
    pinRequirements: [],
    peripheralRequirements: ['i2c:1'],
    libraries: []
  });
  assert.ok(getComponentById('test-custom-imu'));
});

await test('3. Valid MCU-component combinations (Nano AVR + all 5 ESP32 variants)', () => {
  for (const id of ['arduino-nano-atmega328p', 'esp32-devkit', 'esp32-s2-devkit', 'esp32-s3-devkit', 'esp32-c3-devkit', 'esp32-c6-devkit']) {
    const cfg = createDefaultHardwareConfig(id);
    const val = validateHardwareConfiguration(cfg, { waypointCount: 5 });
    assert.equal(val.canGenerateFirmware, true, `${id} should be valid (got blockers: ${JSON.stringify(val.blockers)})`);
    assert.notEqual(val.status, 'BLOCKED');
  }
});

await test('4. Invalid MCU-component combinations blocked (Wi-Fi on Nano, BLE on ESP32-S2, extension drivers)', () => {
  const nanoWifi = createDefaultHardwareConfig('arduino-nano-atmega328p');
  nanoWifi.components.communication = 'comm-wifi-esp32';
  const v1 = validateHardwareConfiguration(nanoWifi, { waypointCount: 5 });
  assert.equal(v1.status, 'BLOCKED');
  assert.ok(v1.blockers.some((b) => b.code === 'MCU_COMPONENT_INCOMPATIBLE'));
  assert.ok(v1.blockers.some((b) => b.code === 'PERIPHERAL_UNAVAILABLE'));

  const s2Ble = createDefaultHardwareConfig('esp32-s2-devkit');
  s2Ble.components.communication = 'comm-ble-esp32';
  const v2 = validateHardwareConfiguration(s2Ble, { waypointCount: 5 });
  assert.equal(v2.status, 'BLOCKED');
  assert.ok(v2.blockers.some((b) => b.code === 'PERIPHERAL_UNAVAILABLE'));
});

await test('5. Pin conflict detection (duplicate pin)', () => {
  let cfg = createDefaultHardwareConfig('arduino-nano-atmega328p');
  cfg = setPinInConfig(cfg, 'motorLeftIn1', 'D2'); // conflicts with encLeft D2
  const val = validateHardwareConfiguration(cfg, { waypointCount: 5 });
  assert.equal(val.status, 'BLOCKED');
  assert.ok(val.blockers.some((b) => b.code === 'PIN_CONFLICT'));
});

await test('6. Peripheral & pin capability restrictions (input-only, analog-only, non-PWM, non-INT, fixed I2C)', () => {
  // Nano A6 analog-only as digital_out
  let nanoA6 = createDefaultHardwareConfig('arduino-nano-atmega328p');
  nanoA6 = setPinInConfig(nanoA6, 'usTrig', 'A6');
  assert.ok(validateHardwareConfiguration(nanoA6).blockers.some((b) => b.code === 'PIN_INPUT_ONLY'));

  // Nano D4 non-PWM as motor PWM
  let nanoNoPwm = createDefaultHardwareConfig('arduino-nano-atmega328p');
  nanoNoPwm = setPinInConfig(nanoNoPwm, 'motorLeftPwm', 'D4');
  assert.ok(validateHardwareConfiguration(nanoNoPwm).blockers.some((b) => b.code === 'PIN_NO_PWM'));

  // Nano D7 non-interrupt as encoder
  let nanoNoInt = createDefaultHardwareConfig('arduino-nano-atmega328p');
  nanoNoInt = setPinInConfig(nanoNoInt, 'encLeft', 'D7');
  assert.ok(validateHardwareConfiguration(nanoNoInt).blockers.some((b) => b.code === 'PIN_NO_INTERRUPT'));

  // Nano fixed I2C mismatch
  let nanoBadI2c = createDefaultHardwareConfig('arduino-nano-atmega328p');
  nanoBadI2c = setPinInConfig(nanoBadI2c, 'imuSda', 'A2');
  assert.ok(validateHardwareConfiguration(nanoBadI2c).blockers.some((b) => b.code === 'PIN_I2C_FIXED'));

  // ESP32 GPIO34 input-only as output
  let espInOnly = createDefaultHardwareConfig('esp32-devkit');
  espInOnly = setPinInConfig(espInOnly, 'motorLeftIn1', 'GPIO34');
  assert.ok(validateHardwareConfiguration(espInOnly).blockers.some((b) => b.code === 'PIN_INPUT_ONLY'));
});

await test('7. Voltage compatibility warnings (5V Nano + 3.3V MPU6050, 3.3V ESP32 + 5V Ultrasonic)', () => {
  const vNano = validateHardwareConfiguration(createDefaultHardwareConfig('arduino-nano-atmega328p'));
  assert.ok(vNano.warnings.some((w) => w.code === 'VOLTAGE_LEVEL_SHIFT_5V'));

  const vEsp = validateHardwareConfiguration(createDefaultHardwareConfig('esp32-devkit'));
  assert.ok(vEsp.warnings.some((w) => w.code === 'VOLTAGE_LEVEL_SHIFT_3V3'));
});

await test('8. Libraries & SRAM resource limit validation', () => {
  const cfg = createDefaultHardwareConfig('arduino-nano-atmega328p');
  const valOk = validateHardwareConfiguration(cfg, { waypointCount: 5 });
  assert.ok(valOk.libraries.some((l) => l.name.includes('Wire')));
  assert.equal(valOk.resourceEstimate.source, 'estimated_from_board_profile');

  // Extreme waypoint count exceeding 85% of 2048 B SRAM on Nano -> BLOCKED
  const valOverflow = validateHardwareConfiguration(cfg, { waypointCount: 200 });
  assert.equal(valOverflow.status, 'BLOCKED');
  assert.ok(valOverflow.blockers.some((b) => b.code === 'SRAM_LIMIT_EXCEEDED'));
});

await test('9. Hardware config JSON export & import roundtrip', () => {
  const cfg = switchBoardInConfig(createDefaultHardwareConfig('arduino-nano-atmega328p'), 'esp32-s3-devkit');
  const json = exportHardwareConfigJson(cfg, getDefaultParams());
  const parsed = parseHardwareConfigJson(json);
  assert.equal(parsed.ok, true);
  assert.equal(parsed.config.boardId, 'esp32-s3-devkit');
});

await test('10. Multi-MCU firmware generation (Nano AVR PROGMEM, ESP32 LEDC, and BLOCKED refusal)', () => {
  const { planResult, params } = getBaselinePlan();

  const nanoGen = generateMultiMcuFirmware({
    hwConfig: createDefaultHardwareConfig('arduino-nano-atmega328p'),
    planResult,
    params,
    startHeading: DEFAULT_HEADING
  });
  assert.equal(nanoGen.ok, true);
  assert.ok(nanoGen.code.includes('PROGMEM'));
  assert.ok(nanoGen.code.includes('analogWrite'));
  assert.ok(!nanoGen.code.includes('ledcAttach'));

  const espGen = generateMultiMcuFirmware({
    hwConfig: createDefaultHardwareConfig('esp32-devkit'),
    planResult,
    params,
    startHeading: DEFAULT_HEADING
  });
  assert.equal(espGen.ok, true);
  assert.ok(espGen.code.includes('ledcAttach'));
  assert.ok(espGen.code.includes('IRAM_ATTR'));

  // Blocked config must NOT emit ready-to-use firmware
  const badCfg = createDefaultHardwareConfig('arduino-nano-atmega328p');
  badCfg.components.communication = 'comm-wifi-esp32';
  const blockedGen = generateMultiMcuFirmware({
    hwConfig: badCfg,
    planResult,
    params,
    startHeading: DEFAULT_HEADING
  });
  assert.equal(blockedGen.ok, false);
  assert.equal(blockedGen.blocked, true);
  assert.equal(blockedGen.code, null);
});

await test('11. Serial protocol v1 parsing & command encoding', () => {
  assert.equal(encodeCommand('arm'), 'ARM\n');
  assert.throws(() => encodeCommand('INVALID_CMD'));

  const id = parseProtocolLine('V1,ID,4.0.0,ATmega328P,arduino-nano-atmega328p');
  assert.equal(id.type, 'id');
  assert.equal(id.mcu, 'ATmega328P');

  const tel = parseProtocolLine('V1,TEL,1200,109.0,15.0,180.0,45.2,140,140,3,1,0');
  assert.equal(tel.type, 'telemetry');
  assert.equal(tel.navState, 'MOVING');
  assert.equal(tel.armed, true);
  assert.equal(tel.fault, 'NONE');

  const err = parseProtocolLine('V1,ERR,2,NOT_ARMED');
  assert.equal(err.type, 'error');
  assert.equal(err.code, 2);

  const bad = parseProtocolLine('V1,TEL,abc,bad');
  assert.equal(bad.type, 'malformed');
});

await test('12. Mock transport: Safe-boot disarmed, ARM/GO, E-STOP, and communication timeout', async () => {
  const events = [];
  const client = new HardwareSerialClient({
    timeoutMs: 600,
    onEvent: (e) => events.push(e)
  });

  client.connectMock({ boardId: 'arduino-nano-atmega328p', mcu: 'ATmega328P' });
  // On connect, motors must be disarmed; GO without ARM must return ERR
  await client.sendCommand('GO');
  assert.ok(events.some((e) => e.type === 'rx' && e.parsed.type === 'error' && e.parsed.code === 2));

  // Explicit ARM -> GO -> STOP (Emergency Stop)
  await client.sendCommand('ARM');
  await client.sendCommand('GO');
  await client.sendCommand('STOP');
  const stopTel = events.filter((e) => e.type === 'rx' && e.parsed.type === 'telemetry').pop();
  assert.equal(stopTel.parsed.armed, false);
  assert.equal(stopTel.parsed.lPwm, 0);
  assert.equal(stopTel.parsed.rPwm, 0);
  assert.equal(stopTel.parsed.fault, 'ESTOP');

  // Communication timeout detection
  client.simulateMockTimeout(true);
  await new Promise((r) => setTimeout(r, 1150));
  assert.ok(events.some((e) => e.type === 'timeout'), 'timeout event emitted');

  await client.disconnect();
  assert.equal(client.connected, false);
});

await test('13. AVR HAL guardrails: NO INPUT_PULLDOWN, NO ESP32 APIs, Uno vs Nano FQBN separation', () => {
  const unoBoard = getBoardById('arduino-uno-atmega328p');
  const nanoBoard = getBoardById('arduino-nano-atmega328p');
  assert.ok(unoBoard, 'Arduino Uno board profile exists');
  assert.ok(nanoBoard, 'Arduino Nano board profile exists');
  assert.equal(unoBoard.fqbn, 'arduino:avr:uno');
  assert.equal(nanoBoard.fqbn, 'arduino:avr:nano:cpu=atmega328');
  assert.equal(unoBoard.pins.analogOnly.length, 0, 'Uno does not have A6/A7');
  assert.deepEqual(nanoBoard.pins.analogOnly, ['A6', 'A7']);

  const { planResult, params } = getBaselinePlan();
  for (const boardId of ['arduino-uno-atmega328p', 'arduino-nano-atmega328p']) {
    const cfg = createDefaultHardwareConfig(boardId);
    const gen = generateMultiMcuFirmware({ hwConfig: cfg, planResult, params, startHeading: DEFAULT_HEADING });
    assert.equal(gen.ok, true);
    assert.ok(!gen.code.includes('pinMode(pin, (pin >= 34)'), 'AVR HAL must not branch on ESP32 GPIO 34');
    assert.ok(!gen.code.includes('INPUT_PULLDOWN)') && !gen.code.includes('INPUT_PULLDOWN,'), 'AVR firmware must never call INPUT_PULLDOWN');
    assert.ok(!gen.code.includes('ledcAttach('), 'AVR firmware must not emit ESP32 ledcAttach');
    assert.ok(!gen.code.includes('HOST_CMD_TO_MS'), 'Serial firmware must use COMM_TO_MS, not undeclared HOST_CMD_TO_MS');
    assert.ok(gen.code.includes('hal::initDigitalIn(PIN_US_ECHO, INPUT);'));
  }
});

await test('14. Enhanced 3-tier validator: ESP32 GPIO34-39 pull warning, strapping pins, TB6612FNG STBY', () => {
  // ESP32 classic default uses GPIO34/GPIO35 for encoders -> must warn EXTERNAL_PULL_REQUIRED
  const espCfg = createDefaultHardwareConfig('esp32-devkit');
  const espVal = validateHardwareConfiguration(espCfg, { waypointCount: 5 });
  assert.ok(espVal.warnings.some((w) => w.code === 'EXTERNAL_PULL_REQUIRED' && w.severity === 'WARNING'));
  assert.ok(espVal.infos.some((i) => i.code === 'ENCODER_SINGLE_CHANNEL_NOTE' && i.severity === 'INFO'));

  // ESP32-C3 strapping pin warning (GPIO2/8/9)
  const c3Cfg = createDefaultHardwareConfig('esp32-c3-devkit');
  const c3Val = validateHardwareConfiguration(c3Cfg, { waypointCount: 5 });
  assert.ok(c3Val.warnings.some((w) => w.code === 'STRAPPING_PIN_BOOT_RISK' && w.severity === 'WARNING'));

  // TB6612FNG requires explicit STBY pin; missing STBY -> ERROR / BLOCKED
  const tbNoStby = createDefaultHardwareConfig('arduino-uno-atmega328p');
  tbNoStby.components.motorDriver = 'driver-tb6612fng';
  tbNoStby.pins.motorStby = '';
  const tbBlocked = validateHardwareConfiguration(tbNoStby, { waypointCount: 5 });
  assert.equal(tbBlocked.status, 'BLOCKED');
  assert.ok(tbBlocked.errors.some((e) => e.code === 'PIN_UNASSIGNED' && e.role === 'motorStby' && e.severity === 'ERROR'));

  // TB6612FNG with valid STBY generates PIN_MOTOR_STBY control
  const tbValid = createDefaultHardwareConfig('arduino-uno-atmega328p');
  tbValid.components.motorDriver = 'driver-tb6612fng';
  const { planResult, params } = getBaselinePlan();
  const tbGen = generateMultiMcuFirmware({ hwConfig: tbValid, planResult, params, startHeading: DEFAULT_HEADING });
  assert.equal(tbGen.ok, true);
  assert.ok(tbGen.code.includes('#define HAS_MOTOR_STBY 1'));
  assert.ok(tbGen.code.includes('hal::writeDigital(PIN_MOTOR_STBY, false);'));
  assert.ok(tbGen.code.includes('hal::writeDigital(PIN_MOTOR_STBY, true);'));
});

await test('15. Encoder PPR validation & quadrature extension honesty', () => {
  const cfg = createDefaultHardwareConfig('arduino-nano-atmega328p');
  const badPpr = validateHardwareConfiguration(cfg, { waypointCount: 5, params: { ppr: 0 } });
  assert.equal(badPpr.status, 'BLOCKED');
  assert.ok(badPpr.errors.some((e) => e.code === 'INVALID_ENCODER_PPR'));

  // Quadrature extension must be BLOCKED (not falsely claimed implemented)
  const quadCfg = createDefaultHardwareConfig('esp32-devkit');
  quadCfg.components.encoder = 'encoder-quadrature-extension';
  const quadVal = validateHardwareConfiguration(quadCfg, { waypointCount: 5 });
  assert.equal(quadVal.status, 'BLOCKED');
  assert.ok(quadVal.errors.some((e) => e.code === 'DRIVER_NOT_IMPLEMENTED'));
});

await test('16. Physical robot profile: ESP32 DevKit + L293D + 3x HC-SR04 round-robin + single_right encoder', () => {
  const cfg = createDefaultHardwareConfig('esp32-devkit');
  cfg.components.motorDriver = 'driver-l293d';
  cfg.components.distanceSensor = 'distance-ultrasonic-triple';
  cfg.components.communication = 'comm-mqtt-esp32';
  cfg.sensors = { ultrasonicLeftDeg: 40, ultrasonicCenterDeg: 0, ultrasonicRightDeg: -40, encoderMode: 'single_right' };

  // Default ESP32 DevKit pins match physical robot (verified via WASD polarity test, zero conflict on GPIO 19)
  assert.equal(cfg.pins.motorLeftPwm, 'GPIO14');
  assert.equal(cfg.pins.motorLeftIn1, 'GPIO33');
  assert.equal(cfg.pins.motorLeftIn2, 'GPIO32');
  assert.equal(cfg.pins.motorRightPwm, 'GPIO25');
  assert.equal(cfg.pins.motorRightIn1, 'GPIO26');
  assert.equal(cfg.pins.motorRightIn2, 'GPIO27');
  assert.equal(cfg.pins.usTrig, 'GPIO18');
  assert.equal(cfg.pins.usEcho, 'GPIO19');
  assert.equal(cfg.pins.usLeftTrig, 'GPIO16');
  assert.equal(cfg.pins.usLeftEcho, 'GPIO17');
  assert.equal(cfg.pins.usRightTrig, 'GPIO23');
  assert.equal(cfg.pins.usRightEcho, 'GPIO4');

  const val = validateHardwareConfiguration(cfg, { waypointCount: 5 });
  assert.equal(val.canGenerateFirmware, true);
  assert.ok(val.infos.some((i) => i.code === 'TRIPLE_ULTRASONIC_ROUND_ROBIN'));
  assert.ok(val.warnings.some((w) => w.code === 'VOLTAGE_LEVEL_SHIFT_3V3'));

  const { planResult, params } = getBaselinePlan();
  const gen = generateMultiMcuFirmware({ hwConfig: cfg, planResult, params, startHeading: DEFAULT_HEADING });
  assert.equal(gen.ok, true);
  assert.ok(gen.code.includes('#define HAS_TRIPLE_ULTRASONIC 1'));
  assert.ok(gen.code.includes('#define SINGLE_ENCODER_RIGHT 1'));
  assert.ok(gen.code.includes('PIN_US_L_TRIG = 16'));
  assert.ok(gen.code.includes('PIN_US_R_ECHO = 4'));
  assert.ok(gen.code.includes('obstacleStopCm'), 'Generated MQTT telemetry must report the live obstacle halt threshold');
  assert.ok(gen.code.includes('SET_BACKUP_TRIGGER'), 'Generated MQTT firmware must accept the independent reverse trigger setting');
  assert.ok(gen.code.includes('SET_BACKUP_DISTANCE'), 'Generated MQTT firmware must accept a live reverse travel target');
  assert.ok(gen.code.includes('gBackupTargetCm'), 'Generated firmware must enforce the configured reverse travel target');
  assert.ok(gen.code.includes('gBackupTriggerCm'), 'Generated firmware must keep the reverse trigger separate from the halt threshold');
  assert.ok(gen.code.includes('gStageIndex') && gen.code.includes('stageIndex') && gen.code.includes('stageCount'), 'Generated firmware must track and report sequential mission stages');
  assert.ok(gen.code.includes('gFrontRange.rawCm <= gStopObsCm'), 'The configured halt distance must end an intermediate forward stage');
  assert.ok(gen.code.includes('publishEvent("FRONT_HALT_TURN"'), 'The firmware must announce that the halt threshold handed control to the planned turn');
  assert.ok(gen.code.includes('gStageAdvancePending = true;') && gen.code.includes('beginWp(gWpIdx);'), 'A halt-triggered stage transition must begin the next planned turn and defer stage advancement until it settles');
  assert.ok(!gen.code.includes('publishEvent("FRONT_WALL_BACKUP"'), 'The reverse trigger must not pre-empt an intermediate stage halt');
  assert.ok(gen.code.includes('POST_BACKUP_PROBE_CM = 2.5f'), 'A reverse recovery must be followed by a short forward probe');
  assert.ok(gen.code.includes('gPostBackupProbe = true'), 'Reverse clearance must preserve the current stage and enter recheck mode');
  assert.ok(gen.code.includes('publishEvent("BACKUP_RECHECK"'), 'The firmware must announce front-distance rechecking after reverse');
  assert.ok(gen.code.includes('publishEvent("POST_BACKUP_PROBE"'), 'The firmware must announce the monitored forward probe');
  assert.ok(gen.code.includes('postBackupProbe\\\":%s'), 'Telemetry must expose the post-backup probe state');
});

console.log(`ALL ${results.length} HARDWARE & SERIAL PROTOCOL TESTS PASSED:`);
for (const r of results) {
  console.log(`  [PASS] ${r.name}`);
}
