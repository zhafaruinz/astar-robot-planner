# MQTT Security & Hardware Safety Model — A* Robot Planner

## 1. Transport Security

- **Browser**: Connects exclusively over TLS-encrypted WebSockets (`wss://...:8084/mqtt`) using locally vendored `mqtt.esm.js` (`v5.10.4`), eliminating runtime unpinned CDN supply-chain risk.
- **ESP32**: Connects exclusively over TLS (`mqtts://...:8883`) with `WiFiClientSecure::setCACert(ASTAR_EMQX_CA_CERT)` pinned to the verified **DigiCert Global Root G2** certificate (`firmware/certs/emqxsl-ca.crt`). `setInsecure()` is strictly prohibited and verified absent by automated tests.
- **Topic Isolation**: Both browser and firmware enforce explicit per-robot topic names (`astar/robot/<id>/{cmd,telemetry,status,ack,event}`) aligned with EMQX ACLs. Wildcards (`#`, `+`) are rejected. Unrelated broker tenants/topics (such as Knee-CPM) are never referenced or modified.

## 2. Credential Handling & Static Hosting Reality

Because A* Robot Planner is hosted on **GitHub Pages** as a static client-side application, it **cannot** conceal shared secrets inside static JavaScript bundles. Therefore:

1. **Manual Session Entry**: The browser requires the user to enter the `astar_web_01` password manually per session.
2. **Memory-Only Storage**: The password is held in a private class field (`#password`) inside `MqttWirelessTransport` and cleared on disconnect. It is **never** written to `IndexedDB`, `localStorage`, `sessionStorage`, project JSON exports, hardware config JSON exports, engineering reports, or console logs.
3. **Log Redaction**: Error messages emitted by the MQTT transport scrub any accidental occurrence of the session password (`[REDACTED]`).
4. **Firmware Secrets Separation**: Local ESP32 Wi-Fi and MQTT passwords live in `firmware/config/astar_secrets.h`, which is excluded in `.gitignore`. Only the placeholder template `firmware/config/astar_secrets.example.h` is tracked in Git.

## 3. Local Hardware Safety Enforcement

Safety is enforced **locally on the ESP32 firmware**, never relying solely on the browser or broker:

- **Safe Boot**: Motor PWM outputs are initialized to `0` (`NAV_DISARMED`) on boot.
- **No Auto-Connect / No Auto-Motion**: Neither page load, MQTT connection, nor MQTT reconnection ever arms motors or resumes prior motion.
- **No Retained Commands**: Commands published to `/cmd` always enforce `retain: false`.
- **Bounded Validity & Replay Protection**: Stale/expired commands, duplicate `cmdId`s, and non-monotonic sequence numbers are rejected.
- **Disconnect & Timeout Safe-Stop**: Loss of Wi-Fi, MQTT disconnect exceeding `COMM_TO_MS`, or host communication timeout immediately halts motors (`safeStop()`).
- **Local Obstacle & IMU Protection**: Ultrasonic obstacle distance `< STOP_OBS_CM` or IMU read failure halts motors locally.
- **Independent Local E-STOP**: USB Serial `STOP` / `E-STOP` / `DISARM` commands remain active on the ESP32 even when Wi-Fi or MQTT is offline.
- **Secrets Exclusion**: `.gitignore` excludes `**/astar_secrets.h` globally across all subdirectories so no local Arduino sketch folder can accidentally commit Wi-Fi, MQTT, or OTA credentials. Never commit private passwords or tokens to Git.
- **Local ArduinoOTA vs. HTTPS OTA**: ESP32 firmware supports password-protected **ArduinoOTA on a local LAN/hotspot only** (active strictly while `DISARMED`). **HTTPS OTA over the internet is NOT implemented** in this codebase.
