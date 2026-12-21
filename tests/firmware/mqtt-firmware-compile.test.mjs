import fs from 'node:fs/promises';
import os from 'node:os';
import path from 'node:path';
import { execFile } from 'node:child_process';
import { promisify } from 'node:util';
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
import { createDefaultHardwareConfig } from '../../js/hardware/configurationManager.js';
import { generateMultiMcuFirmware } from '../../js/hardware/firmwareGenerator.js';

const execFileAsync = promisify(execFile);

async function resolveArduinoCli() {
  if (process.env.ARDUINO_CLI) return process.env.ARDUINO_CLI;
  const winDefault = path.join(
    os.homedir(),
    'AppData',
    'Local',
    'Programs',
    'Arduino IDE',
    'resources',
    'app',
    'lib',
    'backend',
    'resources',
    'arduino-cli.exe'
  );
  try {
    await fs.access(winDefault);
    return winDefault;
  } catch {
    return 'arduino-cli';
  }
}

const ESP32_TARGETS = [
  'esp32-devkit',
  'esp32-s2-devkit',
  'esp32-s3-devkit',
  'esp32-c3-devkit',
  'esp32-c6-devkit'
];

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

function parseMemory(stdout) {
  const flashMatch = stdout.match(/Sketch uses\s+(\d+)\s+bytes\s+\((\d+)%\).*?Maximum is\s+(\d+)\s+bytes/i);
  const ramMatch = stdout.match(/Global variables use\s+(\d+)\s+bytes\s+\((\d+)%\).*?Maximum is\s+(\d+)\s+bytes/i);
  return {
    flashUsed: flashMatch ? Number(flashMatch[1]) : null,
    flashPct: flashMatch ? Number(flashMatch[2]) : null,
    flashMax: flashMatch ? Number(flashMatch[3]) : null,
    ramUsed: ramMatch ? Number(ramMatch[1]) : null,
    ramPct: ramMatch ? Number(ramMatch[2]) : null,
    ramMax: ramMatch ? Number(ramMatch[3]) : null
  };
}

async function main() {
  const arduinoCli = await resolveArduinoCli();
  const { planResult, params } = getBaselinePlan();
  const secretsTemplate = await fs.readFile(path.resolve('firmware/config/astar_secrets.example.h'), 'utf8');
  const tmpRoot = await fs.mkdtemp(path.join(os.tmpdir(), 'astar-mqtt-compile-'));
  const summary = [];

  try {
    for (const boardId of ESP32_TARGETS) {
      const cfg = createDefaultHardwareConfig(boardId);
      cfg.components.communication = 'comm-mqtt-esp32';
      const gen = generateMultiMcuFirmware({
        hwConfig: cfg,
        planResult,
        params,
        startHeading: DEFAULT_HEADING
      });

      if (!gen.ok) {
        summary.push({ boardId, fqbn: cfg.fqbn, ok: false, error: gen.error });
        continue;
      }

      const sketchName = `mqtt_${boardId.replace(/[^a-z0-9_]/gi, '_')}`;
      const sketchDir = path.join(tmpRoot, sketchName);
      await fs.mkdir(sketchDir, { recursive: true });
      await fs.writeFile(path.join(sketchDir, `${sketchName}.ino`), gen.code, 'utf8');
      await fs.writeFile(path.join(sketchDir, 'astar_secrets.h'), secretsTemplate, 'utf8');

      try {
        const { stdout, stderr } = await execFileAsync(
          arduinoCli,
          ['compile', '--fqbn', gen.fqbn, '--warnings', 'default', sketchDir],
          { maxBuffer: 10 * 1024 * 1024 }
        );
        const mem = parseMemory(stdout);
        const warnings = stderr ? stderr.trim() : '';
        summary.push({
          boardId,
          fqbn: gen.fqbn,
          transport: 'mqtt_tls',
          ok: true,
          ...mem,
          warningsCount: warnings ? warnings.split(/\r?\n/).filter((l) => /warning:/i.test(l)).length : 0
        });
      } catch (err) {
        summary.push({
          boardId,
          fqbn: gen.fqbn,
          transport: 'mqtt_tls',
          ok: false,
          error: (err.stderr || err.stdout || err.message || '').slice(0, 600)
        });
      }
    }
  } finally {
    await fs.rm(tmpRoot, { recursive: true, force: true });
  }

  console.log(JSON.stringify(summary, null, 2));
  const failed = summary.filter((s) => !s.ok);
  if (failed.length > 0) {
    process.exitCode = 1;
  }
}

main();
