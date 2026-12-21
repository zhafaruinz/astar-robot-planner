# A* Robot Planner

A browser-based robotics engineering workstation for 2D grid path planning, differential-drive kinematics simulation, multi-MCU hardware integration, serial telemetry monitoring, and engineering report generation.

Built with **Vanilla HTML, CSS, and JavaScript ES Modules** — no frontend framework, no bundler, and no backend server required.

---

## Capabilities

- **Maze Editor & A\* Path Planning (`Planner`)**
  - Interactive `122 × 122 cm` arena editor with configurable grid resolution (`1 cm`, `2 cm`, `4 cm`), circular configuration-space (C-space) obstacle inflation, map presets, and undo history.
  - 4-directional A\* pathfinding with configurable turn penalty, start heading (`0°`, `90°`, `180°`, `-90°`), and step-by-step search visualization showing Open Set, Closed Set, active expansion node, and `g(n) / h(n) / f(n)` scores.
- **Trajectory & Kinematics Analysis (`Trajectory`)**
  - Segment-based trapezoidal and triangular velocity profiles for straight motion and in-place pivot turns (`v = 0`), plus arc-turn reference kinematics and encoder tick resolution.
  - Six interactive HiDPI Canvas 2D engineering plots (Position X, Position Y, Linear Velocity, Angular Velocity, Linear Acceleration, and Left/Right Wheel Angular Velocity `ωL & ωR`) with synchronized hover crosshair readouts.
- **Differential Drive Simulation (`Simulation`)**
  - Fixed-timestep (`dt = 0.01 s`) numerical kinematics integration with oriented rectangular robot footprint, independent wheel geometry, OBB-vs-wall and arena boundary collision detection, playback speed controls (`0.25×`–`4×`), and planned-vs-simulated trajectory comparison (Cross-Track Error RMSE and final position error).
- **Multi-MCU Hardware Integration & Firmware Generation (`Hardware`)**
  - Hardware Abstraction Layer (HAL) architecture separating platform-independent robotics core logic from MCU platform adapters, board profiles, and modular component drivers.
  - 11-point compatibility validator checking MCU support, pin conflicts, pin capabilities, PWM/timer/interrupt resources, I2C/UART peripherals, voltage-level compatibility (`5V ↔ 3.3V`), SRAM/Flash estimates, and library dependencies (`PASS` / `WARNING` / `BLOCKED`).
  - Validated `.ino` firmware generation with build instructions for `arduino-cli`.
- **Serial & MQTT Wireless Monitoring (`Monitor`)**
  - Dual transport architecture: USB Web Serial API (Arduino AVR & ESP32) and **MQTT Wireless over Secure WebSocket (WSS)** via EMQX Cloud Serverless (ESP32 family only, using locally vendored MQTT.js `5.10.4` with memory-only session credentials), plus offline Mock transports and manual serial log import.
  - Versioned command/telemetry protocols (`v1`) with explicit safety states: motor outputs disarmed by default, `ARM` / `DISARM` / `E-STOP` / `GO` / `CLEAR_FAULT`, chunked A\* mission transfer with checksum verification, communication timeout handling, and safe stop on disconnect.
- **Project Persistence & Reporting (`Projects`, `Reports`)**
  - Browser-local project storage powered by **IndexedDB** with a versioned JSON schema (`1.0.0`), import validation, legacy schema migration, and cross-scenario comparison.
  - Selective 15-section engineering report generator with live A4 preview, standalone HTML download, native Print-to-PDF export, metadata-rich CSV exports, and explicit data provenance tags (`PLANNED`, `SIMULATED`, `MOCK`, `PHYSICAL: NOT TESTED`).

---

## Supported MCU Platforms

| MCU Family | Supported Boards / Targets | Core / Framework | Notes |
|---|---|---|---|
| **Arduino AVR** | Arduino Nano Classic (`ATmega328P`, New & Old Bootloader) | `arduino:avr` | `PROGMEM` waypoint storage, compact SRAM profile |
| **Espressif ESP32** | `ESP32`, `ESP32-S2`, `ESP32-S3`, `ESP32-C3`, `ESP32-C6` | `esp32:esp32` | Variant-aware GPIO, LEDC PWM, I2C, USB Serial, and MQTT over TLS (`WiFiClientSecure` + `PubSubClient`) |
| **Future Extensions** | `STM32`, `RP2040` | Extension hooks | Modular board & component registries without core rewrites |

> **Hardware Verification Notice:** Default robot dimensions (`12 × 14 cm`), wheel geometry (`r = 3.25 cm`, `L = 13 cm`), pin mappings, and motion limits are provisional configurable simulation assumptions until measured and verified on physical hardware. Generated firmware and simulated trajectories are never labeled as physical hardware measurements.

---

## Architecture

```text
.
├── index.html                  # Multi-workspace application shell (9 workspaces)
├── server.mjs                  # Zero-dependency static server for local development
├── css/                        # Design tokens, base styles, shell layout, and components
├── js/
│   ├── main.js                 # Application entry point and state orchestration
│   ├── core/                   # Grid, C-space, A* search, kinematics, trajectory, log parser
│   ├── sim/                    # Differential drive model, collision detection, simulation engine
│   ├── hardware/               # Board & component registries, validator, firmware generator, serial transport
│   ├── data/                   # Versioned project schema, IndexedDB storage, CSV & report generators
│   ├── export/                 # Text report & download utilities
│   └── ui/                     # Shell controller, HiDPI canvas/robot/chart renderers, workspace controllers
├── firmware/                   # Layered C++ robotics core, HAL interfaces, AVR/ESP32 adapters, drivers, protocol v1
├── tests/
│   ├── planning/               # A* pathfinding, grid resampling, and trajectory profile tests
│   ├── simulation/             # Differential drive kinematics, collision, and playback tests
│   ├── hardware/               # Registries, 11-point validator, firmware generator, and serial protocol tests
│   ├── firmware/               # Optional arduino-cli compilation verification across target boards
│   └── data/                   # Project schema, migration, storage, CSV, report, and static deployment tests
└── .github/workflows/          # GitHub Pages static deployment workflow
```

---

## Requirements

- **Browser:** Any modern desktop or mobile browser with ES Modules and IndexedDB support (Chromium-based browser over HTTPS or `localhost` is required for live Web Serial API connections; Mock mode and manual log import work in all browsers).
- **Node.js:** Version `18+` (recommended `20+`) for running the local development server and automated test suite.
- **Optional Firmware Compilation:** `arduino-cli` with `arduino:avr` and/or `esp32:esp32` board cores installed to run the firmware compilation test script.

---

## Quick Start

Start the local static development server:

```bash
npm start
# or
node server.mjs
```

Open `http://127.0.0.1:4173/index.html` in your browser.

---

## Running Tests

Run the full automated regression suite (48 tests across planning, simulation, hardware/serial, MQTT wireless/protocol, and data/reporting):

```bash
npm test
```

Run individual test suites:

```bash
npm run test:planning       # A* pathfinding, waypoints, and trajectory profiles (9 tests)
npm run test:simulation     # Differential drive kinematics and collision detection (10 tests)
npm run test:hardware       # Board/component registries, validator, firmware gen, serial protocol (12 tests)
npm run test:mqtt           # MQTT topics, protocol v1, pendingAcks, 4-state health, mock transport, security & ESP32 TLS firmware (11 tests)
npm run test:data           # Project schema, storage, CSV exports, reports, deployment checks (6 tests)
```

Optional firmware compilation checks (requires `arduino-cli` on `PATH` or `ARDUINO_CLI` environment variable; MQTT check also requires `PubSubClient >= 2.8`):

```bash
npm run test:firmware
npm run test:firmware:mqtt
```

---

## Documentation

- [USER_GUIDE.md](./USER_GUIDE.md) — Workspace walkthrough, controls, keyboard shortcuts, and safety practices
- [DEPLOYMENT.md](./DEPLOYMENT.md) — Static hosting and GitHub Pages deployment guide
- [MQTT_ARCHITECTURE.md](./MQTT_ARCHITECTURE.md) — Multi-transport MQTT wireless architecture
- [MQTT_CONFIGURATION_GUIDE.md](./MQTT_CONFIGURATION_GUIDE.md) — EMQX Cloud Serverless & ESP32 TLS setup
- [MQTT_PROTOCOL_V1.md](./MQTT_PROTOCOL_V1.md) — Versioned MQTT topic namespace and payload specification
- [MQTT_SECURITY.md](./MQTT_SECURITY.md) — TLS CA pinning, memory-only credentials, and local hardware safety
- [MQTT_VALIDATION_REPORT.md](./MQTT_VALIDATION_REPORT.md) — Verification matrix and toolchain compilation report
