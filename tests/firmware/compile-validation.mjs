#!/usr/bin/env node
/**
 * Automated Multi-MCU Firmware Compile-Validation Pipeline.
 *
 * Generates real firmware using generateMultiMcuFirmware() across all supported
 * Arduino AVR and ESP32 targets, compiles each sketch in an isolated temporary
 * directory via arduino-cli, reports exact PASS / FAIL / SKIPPED status with
 * Flash & RAM usage, and cleans up all temporary files.
 *
 * Uses strictly dummy credentials for MQTT/TLS compile tests (never real secrets).
 */

import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { execFileSync } from 'node:child_process';

import { DEFAULT_CELL_CM, DEFAULT_GOAL, DEFAULT_HEADING, DEFAULT_START, getDefaultParams } from '../../js/core/constants.js';
import { computeBlockedGrid, computeSafetyRadius, createPresetWall, gridSizeForCell } from '../../js/core/grid.js';
import { findPath } from '../../js/core/astar.js';
import { analyzeTrajectory } from '../../js/core/kinematics.js';
import { createDefaultHardwareConfig } from '../../js/hardware/configurationManager.js';
import { generateMultiMcuFirmware } from '../../js/hardware/firmwareGenerator.js';

function resolveArduinoCli() {
  const candidates = [
    process.env.ARDUINO_CLI,
    'arduino-cli',
    process.env.LOCALAPPDATA
      ? path.join(process.env.LOCALAPPDATA, 'Programs', 'Arduino IDE', 'resources', 'app', 'lib', 'backend', 'resources', 'arduino-cli.exe')
      : null
  ].filter(Boolean);

  for (const bin of candidates) {
    try {
      const out = execFileSync(bin, ['version'], { encoding: 'utf8', stdio: ['ignore', 'pipe', 'pipe'] });
      if (out.toLowerCase().includes('arduino-cli')) {
        return { bin, version: out.trim() };
      }
    } catch {
      // Try next candidate
    }
  }
  return null;
}

function getInstalledCores(cliBin) {
  try {
    const raw = execFileSync(cliBin, ['core', 'list', '--format', 'json'], { encoding: 'utf8' });
    const parsed = JSON.parse(raw);
    const list = Array.isArray(parsed) ? parsed : (parsed.platforms || []);
    const map = new Map();
    for (const item of list) {
      if (item.id) map.set(item.id, item.installed_version || item.installed || 'installed');
    }
    return map;
  } catch {
    return new Map();
  }
}

function getInstalledLibs(cliBin) {
  try {
    const raw = execFileSync(cliBin, ['lib', 'list', '--format', 'json'], { encoding: 'utf8' });
    const parsed = JSON.parse(raw);
    const list = Array.isArray(parsed) ? parsed : (parsed.installed_libraries || []);
    const map = new Map();
    for (const item of list) {
      const lib = item.library || item;
      if (lib.name) map.set(lib.name, lib.version || 'installed');
    }
    return map;
  } catch {
    return new Map();
  }
}

function getBaselinePlan() {
  const params = getDefaultParams();
  const N = gridSizeForCell(DEFAULT_CELL_CM);
  const wall = createPresetWall(DEFAULT_CELL_CM);
  const blocked = computeBlockedGrid(wall, N, DEFAULT_CELL_CM, computeSafetyRadius(params.rw, params.rl, params.mg));
  const search = findPath({
    N,
    cell: DEFAULT_CELL_CM,
    blocked,
    start: DEFAULT_START,
    goal: DEFAULT_GOAL,
    startHeading: DEFAULT_HEADING,
    turnPenalty: params.tp
  });
  const planResult = analyzeTrajectory(search.cells, DEFAULT_CELL_CM, DEFAULT_HEADING, params);
  return { planResult, params };
}

const DUMMY_MQTT_SECRETS_H = `#pragma once
// DUMMY COMPILE-ONLY CREDENTIALS — NEVER REAL SECRETS
#define ASTAR_WIFI_SSID      "DUMMY_TEST_SSID"
#define ASTAR_WIFI_PASSWORD  "DUMMY_TEST_PASSWORD"
#define ASTAR_MQTT_HOST      "example.invalid"
#define ASTAR_MQTT_PORT      8883
#define ASTAR_MQTT_USERNAME  "dummy_compile_user"
#define ASTAR_MQTT_PASSWORD  "dummy_compile_pass"
#define ASTAR_ROBOT_ID       "001"
#define ASTAR_OTA_PASSWORD   "dummy_ota_pass"
static const char ASTAR_EMQX_CA_CERT[] PROGMEM = "-----BEGIN CERTIFICATE-----\\nDUMMY\\n-----END CERTIFICATE-----\\n";
`;

const TARGET_MATRIX = [
  {
    name: 'Arduino Uno (PWM/DIR + Ultrasonic + Encoder)',
    boardId: 'arduino-uno-atmega328p',
    fqbn: 'arduino:avr:uno',
    coreId: 'arduino:avr',
    motorDriver: 'driver-generic-pwm-dir',
    comm: 'comm-uart-serial'
  },
  {
    name: 'Arduino Uno (TB6612FNG + STBY + Encoder)',
    boardId: 'arduino-uno-atmega328p',
    fqbn: 'arduino:avr:uno',
    coreId: 'arduino:avr',
    motorDriver: 'driver-tb6612fng',
    comm: 'comm-uart-serial'
  },
  {
    name: 'Arduino Nano New Bootloader (Dual-PWM + Encoder)',
    boardId: 'arduino-nano-atmega328p',
    fqbn: 'arduino:avr:nano:cpu=atmega328',
    coreId: 'arduino:avr',
    motorDriver: 'driver-generic-in1-in2',
    comm: 'comm-uart-serial'
  },
  {
    name: 'Arduino Nano Old Bootloader (PWM/DIR + Ultrasonic + Encoder)',
    boardId: 'arduino-nano-atmega328p',
    fqbn: 'arduino:avr:nano:cpu=atmega328old',
    coreId: 'arduino:avr',
    motorDriver: 'driver-generic-pwm-dir',
    comm: 'comm-uart-serial'
  },
  {
    name: 'ESP32 Dev Module (Serial + Motor + Encoder)',
    boardId: 'esp32-devkit',
    fqbn: 'esp32:esp32:esp32',
    coreId: 'esp32:esp32',
    motorDriver: 'driver-generic-pwm-dir',
    comm: 'comm-uart-serial'
  },
  {
    name: 'ESP32 Dev Module (L293D + 3x HC-SR04 + MQTT/TLS)',
    boardId: 'esp32-devkit',
    fqbn: 'esp32:esp32:esp32',
    coreId: 'esp32:esp32',
    motorDriver: 'driver-l293d',
    distanceSensor: 'distance-ultrasonic-triple',
    comm: 'comm-mqtt-esp32',
    requiresLib: 'PubSubClient'
  },
  {
    name: 'ESP32-C3 (Serial + Motor + Encoder)',
    boardId: 'esp32-c3-devkit',
    fqbn: 'esp32:esp32:esp32c3',
    coreId: 'esp32:esp32',
    motorDriver: 'driver-generic-pwm-dir',
    comm: 'comm-uart-serial'
  },
  {
    name: 'ESP32-S3 (Serial + Motor + Encoder)',
    boardId: 'esp32-s3-devkit',
    fqbn: 'esp32:esp32:esp32s3',
    coreId: 'esp32:esp32',
    motorDriver: 'driver-generic-pwm-dir',
    comm: 'comm-uart-serial'
  },
  {
    name: 'ESP32-C6 (Serial + Motor + Encoder)',
    boardId: 'esp32-c6-devkit',
    fqbn: 'esp32:esp32:esp32c6',
    coreId: 'esp32:esp32',
    motorDriver: 'driver-generic-pwm-dir',
    comm: 'comm-uart-serial'
  }
];

function extractMemoryUsage(output) {
  const flashMatch = output.match(/Sketch uses (\d+) bytes \((\d+)%\)/);
  const ramMatch = output.match(/Global variables use (\d+) bytes \((\d+)%\)/);
  return {
    flash: flashMatch ? `${flashMatch[1]} B (${flashMatch[2]}%)` : '--',
    ram: ramMatch ? `${ramMatch[1]} B (${ramMatch[2]}%)` : '--'
  };
}

function main() {
  const cli = resolveArduinoCli();
  if (!cli) {
    console.log('[SKIPPED] arduino-cli not found on PATH or standard Arduino IDE location.');
    process.exit(0);
  }

  console.log(`Toolchain : ${cli.version}`);
  const cores = getInstalledCores(cli.bin);
  const libs = getInstalledLibs(cli.bin);
  console.log(`Cores     : ${[...cores.entries()].map(([k, v]) => `${k}@${v}`).join(', ') || 'none'}`);
  console.log(`Libraries : PubSubClient=${libs.get('PubSubClient') || 'NOT INSTALLED'}`);
  console.log('');

  const { planResult, params } = getBaselinePlan();
  const tempRoot = fs.mkdtempSync(path.join(os.tmpdir(), 'astar-compile-val-'));
  const results = [];

  try {
    for (let i = 0; i < TARGET_MATRIX.length; i++) {
      const t = TARGET_MATRIX[i];
      if (!cores.has(t.coreId)) {
        results.push({ ...t, status: 'SKIPPED', detail: `Core '${t.coreId}' belum terpasang.` });
        continue;
      }
      if (t.requiresLib && !libs.has(t.requiresLib)) {
        results.push({ ...t, status: 'SKIPPED', detail: `Library '${t.requiresLib}' belum terpasang.` });
        continue;
      }

      const hwConfig = createDefaultHardwareConfig(t.boardId);
      hwConfig.fqbn = t.fqbn;
      hwConfig.components.motorDriver = t.motorDriver;
      if (t.distanceSensor) hwConfig.components.distanceSensor = t.distanceSensor;
      hwConfig.components.communication = t.comm;

      // For Dual-PWM on AVR, remap motor IN pins to 4 hardware PWM pins (D5, D6, D9, D10)
      if (t.coreId === 'arduino:avr' && t.motorDriver === 'driver-generic-in1-in2') {
        hwConfig.pins.motorLeftIn1 = 'D5';
        hwConfig.pins.motorLeftIn2 = 'D6';
        hwConfig.pins.motorRightIn1 = 'D9';
        hwConfig.pins.motorRightIn2 = 'D10';
      }

      const gen = generateMultiMcuFirmware({
        hwConfig,
        planResult,
        params,
        startHeading: DEFAULT_HEADING
      });

      if (!gen.ok) {
        results.push({ ...t, status: 'FAIL', detail: `Generator error: ${gen.error}` });
        continue;
      }

      // Guardrail: AVR output must NEVER contain INPUT_PULLDOWN
      if (t.coreId === 'arduino:avr' && gen.code.includes('INPUT_PULLDOWN')) {
        results.push({ ...t, status: 'FAIL', detail: 'Generated AVR code contains unsupported INPUT_PULLDOWN.' });
        continue;
      }

      const sketchName = `sketch_${i}_${t.boardId.replace(/[^a-z0-9]/gi, '_')}`;
      const sketchDir = path.join(tempRoot, sketchName);
      fs.mkdirSync(sketchDir, { recursive: true });
      fs.writeFileSync(path.join(sketchDir, `${sketchName}.ino`), gen.code, 'utf8');
      if (t.comm === 'comm-mqtt-esp32') {
        fs.writeFileSync(path.join(sketchDir, 'astar_secrets.h'), DUMMY_MQTT_SECRETS_H, 'utf8');
      }

      try {
        const out = execFileSync(cli.bin, ['compile', '--fqbn', t.fqbn, sketchDir], {
          encoding: 'utf8',
          stdio: ['ignore', 'pipe', 'pipe']
        });
        const mem = extractMemoryUsage(out);
        results.push({ ...t, status: 'PASS', flash: mem.flash, ram: mem.ram, detail: 'Compiled cleanly' });
      } catch (err) {
        const stderr = String(err.stderr || err.stdout || err.message || '').trim();
        const firstErr = stderr.split(/\r?\n/).find((l) => /error:|fatal|no such file|bootloader/i.test(l)) || stderr.slice(0, 220);
        // If local ESP32 SDK cache is missing a variant libs package (bootloader ELF not installed), mark SKIPPED with clear reason
        if (/bootloader_.*\.elf.*(no such file|does not)/i.test(stderr) || /runtime\.tools\.esp32[a-z0-9]+-libs\.path/i.test(stderr)) {
          results.push({ ...t, status: 'SKIPPED', detail: `SDK libs paket lokal belum terpasang/tidak lengkap: ${firstErr}` });
        } else {
          results.push({ ...t, status: 'FAIL', detail: firstErr });
        }
      }
    }
  } finally {
    fs.rmSync(tempRoot, { recursive: true, force: true });
  }

  let passCount = 0;
  let failCount = 0;
  let skipCount = 0;

  for (const r of results) {
    if (r.status === 'PASS') passCount++;
    else if (r.status === 'FAIL') failCount++;
    else skipCount++;
    const memInfo = r.flash ? ` | Flash: ${r.flash} | RAM: ${r.ram}` : '';
    console.log(`[${r.status}] ${r.name} (${r.fqbn})${memInfo} — ${r.detail}`);
  }

  console.log('');
  console.log(`SUMMARY: PASS=${passCount} | FAIL=${failCount} | SKIPPED=${skipCount} (Total=${results.length})`);
  if (failCount > 0) {
    process.exit(1);
  }
}

main();
