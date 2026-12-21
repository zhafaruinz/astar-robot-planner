# MQTT Wireless Architecture — A* Robot Planner

## 1. Overview

A* Robot Planner supports dual communication transports through a unified Hardware & Monitor workspace without modifying the platform-independent Robotics Core:

1. **USB Web Serial Transport (`js/hardware/serialTransport.js`)** — Primary local transport for Arduino AVR (Nano/ATmega328P) and local USB fallback for ESP32 boards.
2. **MQTT Wireless Transport (`js/hardware/mqttTransport.js`)** — Secure MQTT-over-WSS browser transport and ESP32 MQTT-over-TLS firmware transport routed through the existing EMQX Cloud Serverless deployment.
3. **Mock Transports (`HardwareSerialClient` mock mode & `MockMqttTransport`)** — Offline protocol & safety simulators strictly tagged with `dataSource: "mock"`.

All transport adapters conform to the common contract in `js/hardware/transportInterface.js`:
`connect()`, `disconnect()`, `sendCommand()`, `subscribe()`, `publish()`, `connectionState()`, `onMessage()`, `onError()`.

## 2. End-to-End Topology

```
+-----------------------------------+        WSS (TLS, Port 8084, /mqtt)        +--------------------------------------------+
| Browser (GitHub Pages Static App) | <=======================================> | EMQX Cloud Serverless                      |
| - Vendored MQTT.js v5.10.4 (ESM)  |        Username: astar_web_01             | y0a61260.ala.asia-southeast1.emqxsl.com    |
| - Memory-only credentials         |        Publish: astar/robot/<id>/cmd      |                                            |
| - Never auto-connects/arms        |        Sub: telemetry,status,ack,event    +--------------------------------------------+
+-----------------------------------+                                                          ^
                                                                                               | MQTT over TLS (Port 8883)
                                                                                               | CA: DigiCert Global Root G2
                                                                                               | Username: astar_esp32_001
                                                                                               v
                                                                                +--------------------------------------------+
                                                                                | ESP32 Family Robot Controller              |
                                                                                | - WiFiClientSecure + PubSubClient (>= 2.8) |
                                                                                | - Local A* waypoint navigation & PID       |
                                                                                | - Local safety enforcement + USB E-STOP    |
                                                                                +--------------------------------------------+
```

## 3. Platform Boundaries

- **ESP32 Family Only (`ESP32`, `ESP32-S2`, `ESP32-S3`, `ESP32-C3`, `ESP32-C6`)**: Supported via `comm-mqtt-esp32` in `js/hardware/componentRegistry.js` and `js/hardware/firmwareGenerator.js`.
- **Arduino AVR (`Arduino Nano / ATmega328P`)**: Strictly blocked from selecting `comm-mqtt-esp32` by the 11-point Hardware Compatibility Validator (`MCU_COMPONENT_INCOMPATIBLE` + `PERIPHERAL_UNAVAILABLE`). AVR retains its compact USB Serial v1 firmware untouched.
- **Control Loop Isolation**: All motor PWM, encoder odometry, MPU6050 heading control, ultrasonic obstacle detection, and emergency stop enforcement execute locally on the ESP32. Internet/broker latency is never part of the motor feedback loop.

## 4. Module Inventory

| Layer | File | Responsibility |
|---|---|---|
| Vendor Library | `js/vendor/mqtt/mqtt.esm.js` | Locally vendored pinned MQTT.js `5.10.4` browser ESM bundle (MIT license, zero unpinned CDN). |
| Transport Contract | `js/hardware/transportInterface.js` | Shared adapter interface (`BaseTransportAdapter`, `assertTransportContract`). |
| Protocol v1 | `js/hardware/mqttProtocol.js` | Topic construction, v1 command envelopes, validation, mission chunking, telemetry/ACK/status parsing. |
| Browser Transport | `js/hardware/mqttTransport.js` | `MqttWirelessTransport` (WSS, exponential backoff, memory-only password) + `MockMqttTransport`. |
| Firmware Protocol | `firmware/protocol/mqtt_protocol_v1.h` | ESP32 protocol helper header (topics, lightweight JSON extraction, duplicate guard). |
| Secrets Template | `firmware/config/astar_secrets.example.h` | Tracked template for Wi-Fi, EMQX credentials, and verified CA PEM. |
| Private Secrets | `firmware/config/astar_secrets.h` | Local private credentials file (excluded in `.gitignore`). |
| CA Certificate | `firmware/certs/emqxsl-ca.crt` | Verified DigiCert Global Root G2 PEM CA certificate. |
| UI Integration | `index.html`, `js/ui/hardwareWorkspace.js` | Transport mode selector (`USB Serial`, `MQTT Wireless`, `Mock`, `Offline`), MQTT diagnostics, mission transfer. |
