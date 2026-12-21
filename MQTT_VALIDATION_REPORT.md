# MQTT Wireless Integration — Validation Report

**Project:** A* Robot Planner  
**Target Broker:** EMQX Cloud Serverless (`y0a61260.ala.asia-southeast1.emqxsl.com`)  
**Browser Endpoint:** `wss://y0a61260.ala.asia-southeast1.emqxsl.com:8084/mqtt`  
**ESP32 Endpoint:** `mqtts://y0a61260.ala.asia-southeast1.emqxsl.com:8883`  

---

## 1. Status Classification Matrix

| Capability / Target | Implemented | Unit Tested | Mock Tested | Compiled | Broker Tested | Physically Tested | Notes |
|---|:---:|:---:|:---:|:---:|:---:|:---:|---|
| CA Certificate (`firmware/certs/emqxsl-ca.crt`) | Yes | Yes | N/A | Yes | Not Tested | Not Tested | Verified valid PEM Root CA (`DigiCert Global Root G2`, valid 2013–2038, `ca: true`) |
| Vendored MQTT.js (`js/vendor/mqtt/mqtt.esm.js`, `v5.10.4`) | Yes | Yes | Yes | N/A | Not Tested | N/A | Pinned MIT-licensed browser ESM bundle, zero unpinned CDN |
| Common Transport Interface (`transportInterface.js`) | Yes | Yes | Yes | N/A | N/A | N/A | Verified on `HardwareSerialClient`, `MqttWirelessTransport`, `MockMqttTransport` |
| MQTT Protocol v1 (`mqttProtocol.js`) | Yes | Yes | Yes | N/A | Not Tested | Not Tested | Topic builder, wildcard block, seq/dup/TTL/args validation, mission chunking |
| Browser WSS Transport (`MqttWirelessTransport`) | Yes | Yes | Yes | N/A | Not Tested | Not Tested | Exponential backoff reconnect, memory-only password, no-retain `/cmd` |
| Mock MQTT Transport (`MockMqttTransport`) | Yes | Yes | Yes | N/A | N/A | N/A | Full v1 device simulation strictly labeled `dataSource: "mock"` |
| Monitor & Hardware UI Integration | Yes | Yes | Yes | N/A | Not Tested | Not Tested | Playwright CLI verified (0 console errors), AVR blocked from MQTT |
| ESP32 Dev Module MQTT Firmware (`esp32:esp32:esp32`) | Yes | Yes | N/A | **PASS** | Not Tested | **NOT TESTED** | 1,051,055 B Flash (80%), 51,468 B RAM (15%), 2 warnings |
| ESP32-S2 MQTT Firmware (`esp32:esp32:esp32s2`) | Yes | Yes | N/A | **PASS** | Not Tested | **NOT TESTED** | 995,091 B Flash (75%), 46,724 B RAM (14%), 2 warnings |
| ESP32-S3 MQTT Firmware (`esp32:esp32:esp32s3`) | Yes | Yes | N/A | **PASS** | Not Tested | **NOT TESTED** | 1,035,180 B Flash (78%), 50,520 B RAM (15%), 2 warnings |
| ESP32-C3 MQTT Firmware (`esp32:esp32:esp32c3`) | Yes | Yes | N/A | **BLOCKED (Local SDK)** | Not Tested | **NOT TESTED** | Missing `esp32c3-libs\bin\bootloader_qio_80m.elf` in local toolchain cache |
| ESP32-C6 MQTT Firmware (`esp32:esp32:esp32c6`) | Yes | Yes | N/A | **BLOCKED (Local SDK)** | Not Tested | **NOT TESTED** | Missing `esp32c6-libs\bin\bootloader_qio_80m.elf` in local toolchain cache |
| Arduino Nano AVR USB Serial (`arduino:avr:nano`) | Preserved | Yes | Yes | Preserved | N/A | **NOT TESTED** | Strictly blocked from MQTT; AVR USB Serial unchanged |

---

## 2. Automated Test Suite Results (`npm test`)

Total: **45 / 45 PASS** (0 failures):
- `tests/planning/path-and-trajectory.test.mjs`: **9 / 9 PASS**
- `tests/simulation/differential-drive.test.mjs`: **10 / 10 PASS**
- `tests/hardware/hardware-and-protocol.test.mjs`: **12 / 12 PASS**
- `tests/hardware/mqtt-transport-and-protocol.test.mjs`: **8 / 8 PASS**
  1. Topic construction, WSS URL builder, and wildcard prohibition (`#`, `+`)
  2. Command serialization, QoS 1 enforcement, and `retain: false` on `/cmd`
  3. Incoming command validation (malformed JSON, version, sequence, duplicate `cmdId`, expired TTL, missing args)
  4. Telemetry parsing, ACK correlation, and stale retained status detection
  5. Mock MQTT lifecycle, ACK, duplicate/expired rejection, chunked mission transfer, active-mission overwrite guard, E-STOP, and safe disconnect
  6. `MqttWirelessTransport` lifecycle, exponential backoff reconnection, and credential leak prevention (verified absent from `connectionState()`, events, `exportHardwareConfigJson()`, and `buildProjectRecord()`)
  7. ESP32-only MQTT compatibility, Arduino Nano AVR blocking, TLS `setCACert()` verification, and `setInsecure()` prohibition
  8. Mission chunking bounds and checksum calculation
- `tests/data/projects-and-reports.test.mjs`: **6 / 6 PASS**

---

## 3. ESP32 MQTT Firmware Compilation (`npm run test:firmware:mqtt`)

- **Toolchain:** `arduino-cli` v1.5.1, `esp32:esp32` core `3.3.12`, `PubSubClient` `2.8`
- **Secrets Template Used:** `firmware/config/astar_secrets.example.h` copied temporarily as `astar_secrets.h` (no real passwords used).
- **Results:**
  - `esp32:esp32:esp32`: **PASS** — Flash `1,051,055 / 1,310,720 B (80%)`, RAM `51,468 / 327,680 B (15%)`, `2` warnings
  - `esp32:esp32:esp32s2`: **PASS** — Flash `995,091 / 1,310,720 B (75%)`, RAM `46,724 / 327,680 B (14%)`, `2` warnings
  - `esp32:esp32:esp32s3`: **PASS** — Flash `1,035,180 / 1,310,720 B (78%)`, RAM `50,520 / 327,680 B (15%)`, `2` warnings
  - `esp32:esp32:esp32c3`: **FAIL (Local SDK)** — `esptool.exe`: `{runtime.tools.esp32c3-libs.path}\bin\bootloader_qio_80m.elf` not present in local cache
  - `esp32:esp32:esp32c6`: **FAIL (Local SDK)** — `esptool.exe`: `{runtime.tools.esp32c6-libs.path}\bin\bootloader_qio_80m.elf` not present in local cache

---

## 4. Browser Verification (Playwright CLI)

- Served via local `node server.mjs` at `http://127.0.0.1:4173/index.html` (`1440×900` viewport).
- **Hardware Workspace:** Selecting `comm-mqtt-esp32` on Arduino Nano produced `BLOCKED`; switching to ESP32 enabled firmware generation (`genDisabled: false`).
- **Monitor Workspace (`MQTT Wireless (WSS)` mode):**
  - Default broker hostname verified as `y0a61260.ala.asia-southeast1.emqxsl.com` (Port `8084`, Path `/mqtt`, Robot ID `001`, Username `astar_web_01`).
  - `Mock MQTT (Offline)` connected cleanly with `DATA: MOCK MQTT` provenance badge, `Transfer A* Mission` transferred 5 waypoints in 1 chunk, `ARM` → `GO` → `E-STOP` produced correlated ACK (`E-STOP -> ESTOP_ACTIVE · 12 ms`) and `FAULT_STOP | Armed=NO | Fault=ESTOP`.
- **Console Errors:** `0` errors, `0` warnings.
- **Baseline Integrity:** `astar_planner.html` untouched (`13,392` bytes). `firmware/config/astar_secrets.h` verified excluded by `.gitignore`.

---

## 5. Explicit Untested Limitations

1. **Live EMQX Cloud Broker Connectivity (`NOT TESTED`):** Real credentials were neither requested nor used during automated verification. Live WSS (`8084`) and MQTTS (`8883`) handshakes against `y0a61260.ala.asia-southeast1.emqxsl.com` must be verified manually with valid session passwords.
2. **Physical ESP32 Hardware & Motors (`NOT TESTED`):** No firmware was flashed and no physical motors were energized. All physical wiring, voltage level shifting (5V→3.3V on ultrasonic `ECHO`), motor polarity, encoder PPR, and obstacle stops must be verified on lifted wheels before ground operation.
3. **ESP32-C3 / ESP32-C6 Local Compilation:** Blocked by missing `bootloader_qio_80m.elf` in the local `esp32:esp32 3.3.12` SDK cache; reinstalling/repairing the `esp32:esp32` board package is required to compile C3/C6 locally.

---

## 6. Integration Hardening Verification (Branch `hardening/integration-quality`)

- **Automated Regression (`npm test`):** **48 / 48 PASS** (9 planning, 10 simulation, 12 hardware/serial, 11 MQTT wireless/protocol including `pendingAcks` lifecycle, 4-state health separation, and strict mission transfer validation, 6 project/report/deployment).
- **ESP32 Hardened Firmware Compilation (`arduino-cli compile --fqbn esp32:esp32:esp32`):** **PASS (exit code 0)** — Flash `1,113,538 bytes` (84%), Global RAM `56,096 bytes` (17%).
- **Playwright CLI Browser Verification (`#monitor`, desktop & `390×844` mobile):**
  - Default AVR board (`Arduino Nano`) disables `MQTT Wireless (WSS)` and shows compatibility notice (`avrMqttDisabled: true`, `compatVisible: true`).
  - Switching to ESP32 enables `MQTT Wireless (WSS)` (`espMqttDisabled: false`).
  - `Mock MQTT (Offline)` shows 4-state strip (`Terhubung`, `Online`, `Fresh`, `DISARMED`), enables `ARM` while keeping `GO` disabled until armed; clicking `ARM` + `W` yields `MANUAL` state and `MANUAL (...) — Diterima (ACK) [MANUAL_OK] · 12 ms`.
  - Mobile `390×844`: zero horizontal overflow (`scrollW: 390`, `innerW: 390`).
  - Console: `0` errors, `0` warnings.
- **Secrets Remediation:** `firmware/Arduino IDE/astar_robot_esp32-devkit_mqtt/astar_secrets.h` untracked from Git index and `**/astar_secrets.h` added to `.gitignore`. Credential rotation and git history scrub remain required before public release.
