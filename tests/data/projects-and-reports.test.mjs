import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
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
import { generateTrajectory } from '../../js/core/trajectory.js';
import { DifferentialDriveSimulator } from '../../js/sim/simulationEngine.js';
import { createDefaultHardwareConfig } from '../../js/hardware/configurationManager.js';
import { validateHardwareConfiguration } from '../../js/hardware/compatibilityValidator.js';
import { parseSerialLog } from '../../js/core/logParser.js';
import {
  PROJECT_SCHEMA_VERSION,
  buildProjectRecord,
  decodeWallBits,
  validateAndMigrateProject
} from '../../js/data/projectSchema.js';
import { ProjectStorage } from '../../js/data/projectStorage.js';
import {
  exportHardwareBuildCsv,
  exportProjectJsonString,
  exportSimulationLogCsv,
  exportTelemetryCsv,
  exportTrajectoryCsv
} from '../../js/data/dataExporter.js';
import {
  REPORT_SECTIONS,
  generateEngineeringReportHtml
} from '../../js/data/engineeringReport.js';

const ROOT_DIR = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..', '..');

function buildFullFixture() {
  const params = getDefaultParams();
  const cell = 2;
  const N = gridSizeForCell(cell);
  const wall = createPresetWall(cell);
  const blocked = computeBlockedGrid(wall, N, cell, computeSafetyRadius(params.rw, params.rl, params.mg));
  const start = snapPoint(DEFAULT_START, cell, N);
  const goal = snapPoint(DEFAULT_GOAL, cell, N);
  const search = findPath({ N, cell, blocked, start, goal, startHeading: DEFAULT_HEADING, turnPenalty: params.tp });
  const planResult = analyzeTrajectory(search.cells, cell, DEFAULT_HEADING, params);
  const trajectory = generateTrajectory(planResult, params);
  const sim = new DifferentialDriveSimulator({ fixedDt: 0.01 });
  sim.configure({ planResult, trajectory, wall, N, cell, start, startHeading: DEFAULT_HEADING, params });
  sim.stepFixed(3000);
  const simSnapshot = sim.getSnapshot();
  const hwConfig = createDefaultHardwareConfig('arduino-nano-atmega328p');
  const hwValidation = validateHardwareConfiguration(hwConfig, { waypointCount: planResult.wp.length - 1 });
  const parsedLog = parseSerialLog('LOG,100,109,15,180,50\nLOG,200,77,15,180,30');
  return { params, cell, N, wall, start, goal, planResult, trajectory, simSnapshot, hwConfig, hwValidation, parsedLog };
}

const results = [];
async function test(name, fn) {
  await fn();
  results.push({ name, status: 'PASS' });
}

const fx = buildFullFixture();

await test('1. Create, save, load, duplicate, and rename project in ProjectStorage', async () => {
  const store = new ProjectStorage({ forceMemory: true });
  const rec = buildProjectRecord({
    name: 'Maze UAS Skenario A',
    cell: fx.cell,
    N: fx.N,
    wall: fx.wall,
    start: fx.start,
    goal: fx.goal,
    startHeading: DEFAULT_HEADING,
    params: fx.params,
    planSummary: fx.planResult,
    trajectorySummary: fx.trajectory.summary,
    simulationSnapshot: fx.simSnapshot,
    hardwareConfig: fx.hwConfig,
    hardwareValidation: fx.hwValidation
  });

  await store.saveProject(rec);
  const loaded = await store.getProject(rec.id);
  assert.equal(loaded.name, 'Maze UAS Skenario A');
  assert.equal(loaded.schemaVersion, PROJECT_SCHEMA_VERSION);
  assert.deepEqual(decodeWallBits(loaded.maze.wallBits, fx.N * fx.N), fx.wall);

  const dup = await store.duplicateProject(rec.id);
  assert.notEqual(dup.id, rec.id);
  assert.equal(dup.name, 'Maze UAS Skenario A (Copy)');

  const renamed = await store.renameProject(dup.id, 'Maze UAS Skenario B');
  assert.equal(renamed.name, 'Maze UAS Skenario B');

  const all = await store.listProjects();
  assert.equal(all.length, 2);
});

await test('2. Export & Import JSON roundtrip + Data source classification preserved', () => {
  const rec = buildProjectRecord({
    name: 'Export Roundtrip',
    cell: fx.cell,
    N: fx.N,
    wall: fx.wall,
    start: fx.start,
    goal: fx.goal,
    params: fx.params,
    planSummary: fx.planResult,
    trajectorySummary: fx.trajectory.summary,
    simulationSnapshot: fx.simSnapshot,
    hardwareConfig: fx.hwConfig,
    hardwareValidation: fx.hwValidation,
    serialLogRaw: 'LOG,100,109,15,180,50',
    serialLogSource: 'mock'
  });

  const jsonStr = exportProjectJsonString(rec);
  const res = validateAndMigrateProject(JSON.parse(jsonStr));
  assert.equal(res.ok, true);
  assert.equal(res.project.dataSources.planning, 'planned');
  assert.equal(res.project.dataSources.simulation, 'simulated');
  assert.equal(res.project.dataSources.physicalValidation, 'NOT_TESTED');
  assert.equal(res.project.serialLog.source, 'mock');
});

await test('3. Invalid JSON & unsupported schema version handling + legacy v0.9 migration', () => {
  assert.equal(validateAndMigrateProject(null).ok, false);
  assert.equal(validateAndMigrateProject({ foo: 'bar' }).ok, false);

  // Future major schema version rejected
  const future = buildProjectRecord({ cell: fx.cell, N: fx.N, wall: fx.wall, params: fx.params });
  future.schemaVersion = '99.0.0';
  const fRes = validateAndMigrateProject(future);
  assert.equal(fRes.ok, false);
  assert.ok(fRes.error.includes('99.0.0'));

  // Legacy v0.9 without aw parameter migrates cleanly to 1.0.0
  const legacy = buildProjectRecord({ cell: fx.cell, N: fx.N, wall: fx.wall, params: fx.params });
  delete legacy.schemaVersion;
  delete legacy.robot.params.aw;
  const mig = validateAndMigrateProject(legacy);
  assert.equal(mig.ok, true);
  assert.equal(mig.migratedFrom, '0.9-legacy');
  assert.equal(mig.project.schemaVersion, PROJECT_SCHEMA_VERSION);
  assert.equal(mig.project.robot.params.aw, 180);
});

await test('4. CSV exports include full metadata, units, and explicit data source classification', () => {
  const tCsv = exportTrajectoryCsv({ projectName: 'TestProj', trajectory: fx.trajectory, hwConfig: fx.hwConfig });
  assert.ok(tCsv.includes('# DataSource: PLANNED_TRAJECTORY'));
  assert.ok(tCsv.includes('t_s,x_cm,y_cm,heading_deg,v_cm_s'));

  const sCsv = exportSimulationLogCsv({ projectName: 'TestProj', simSnapshot: fx.simSnapshot, hwConfig: fx.hwConfig });
  assert.ok(sCsv.includes('# DataSource: SIMULATED_TRAJECTORY (NOT_PHYSICAL_HARDWARE)'));
  assert.ok(sCsv.includes('t_s,x_cm,y_cm,theta_rad,theta_deg'));

  const telCsv = exportTelemetryCsv({ projectName: 'TestProj', parsedLog: fx.parsedLog, logSource: 'mock', hwConfig: fx.hwConfig });
  assert.ok(telCsv.includes('# DataSource: TELEMETRY_MOCK'));
  assert.ok(telCsv.includes('109.00,15.00'));

  const hwCsv = exportHardwareBuildCsv({ projectName: 'TestProj', hwConfig: fx.hwConfig, hwValidation: fx.hwValidation });
  assert.ok(hwCsv.includes('physical_hardware_test,NOT_TESTED,unverified'));
  assert.ok(hwCsv.includes('arduino:avr:nano:cpu=atmega328'));
});

await test('5. Selective 15-section Engineering Report HTML generation & provenance badges', () => {
  assert.equal(REPORT_SECTIONS.length, 15);

  const fullHtml = generateEngineeringReportHtml({
    projectName: 'UAS Robot Report',
    selectedSections: REPORT_SECTIONS.map((s) => s.id),
    planResult: fx.planResult,
    trajectory: fx.trajectory,
    simSnapshot: fx.simSnapshot,
    params: fx.params,
    cell: fx.cell,
    N: fx.N,
    start: fx.start,
    goal: fx.goal,
    startHeading: DEFAULT_HEADING,
    hwConfig: fx.hwConfig,
    hwValidation: fx.hwValidation,
    parsedLog: fx.parsedLog,
    logSource: 'mock'
  });

  assert.ok(fullHtml.includes('PLANNED DATA'));
  assert.ok(fullHtml.includes('SIMULATED DATA (NOT PHYSICAL)'));
  assert.ok(fullHtml.includes('PHYSICAL HARDWARE: NOT TESTED'));
  assert.ok(fullHtml.includes('15. Batasan &amp; Asumsi Rekayasa'));

  // Selective report: only 2 sections
  const selectiveHtml = generateEngineeringReportHtml({
    projectName: 'Compact Report',
    selectedSections: ['project_info', 'path_results'],
    planResult: fx.planResult,
    params: fx.params,
    cell: fx.cell,
    N: fx.N,
    start: fx.start,
    goal: fx.goal,
    startHeading: DEFAULT_HEADING,
    hwConfig: fx.hwConfig
  });
  assert.ok(selectiveHtml.includes('1. Informasi Proyek'));
  assert.ok(selectiveHtml.includes('5. Hasil Pathfinding'));
  assert.ok(!selectiveHtml.includes('9. Hasil Simulasi'));
});

await test('6. GitHub Pages static deployment path compatibility (no root-absolute asset URLs)', async () => {
  const indexHtml = await fs.readFile(path.join(ROOT_DIR, 'index.html'), 'utf8');
  assert.ok(!/(href|src)=["']\/(css|js)\//.test(indexHtml), 'index.html must use relative ./ paths for GitHub Pages subpaths');
  await fs.access(path.join(ROOT_DIR, '.nojekyll'));
  await fs.access(path.join(ROOT_DIR, '.github', 'workflows', 'deploy-pages.yml'));
  await fs.access(path.join(ROOT_DIR, 'DEPLOYMENT.md'));
});

console.log(`ALL ${results.length} PROJECT PERSISTENCE, REPORT & DEPLOYMENT TESTS PASSED:`);
for (const r of results) {
  console.log(`  [PASS] ${r.name}`);
}
