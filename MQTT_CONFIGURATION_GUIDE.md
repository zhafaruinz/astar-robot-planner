# MQTT Configuration Guide — A* Robot Planner

## 1. EMQX Cloud Serverless Deployment Parameters

This project connects to the existing EMQX Cloud Serverless deployment without modifying existing broker rules, authenticators, or unrelated topics:

| Parameter | Browser (Web App) | ESP32 Firmware |
|---|---|---|
| Broker Hostname | `y0a61260.ala.asia-southeast1.emqxsl.com` | `y0a61260.ala.asia-southeast1.emqxsl.com` |
| Protocol | Secure WebSocket (`WSS`) | MQTT over TLS (`MQTTS`) |
| Port | `8084` | `8883` |
| WebSocket Path | `/mqtt` | N/A |
| Endpoint | `wss://y0a61260.ala.asia-southeast1.emqxsl.com:8084/mqtt` | `mqtts://y0a61260.ala.asia-southeast1.emqxsl.com:8883` |
| Username | `astar_web_01` | `astar_esp32_001` |
| Default Robot ID | `001` | `001` |

## 2. CA Certificate Verification (`firmware/certs/emqxsl-ca.crt`)

Inspected and verified with Node `crypto.X509Certificate`:
- **Encoding**: PEM (`-----BEGIN CERTIFICATE-----`, 22 lines)
- **Subject / Issuer**: `C=US, O=DigiCert Inc, OU=www.digicert.com, CN=DigiCert Global Root G2`
- **CA Flag**: `true` (Root CA)
- **Validity**: `Aug 1 12:00:00 2013 GMT` to `Jan 15 12:00:00 2038 GMT`
- **Serial Number**: `033AF1E6A711A9A0BB2864B11D09FAE5`
- **SHA-256 Fingerprint**: `CB:3C:CB:B7:60:31:E5:E0:13:8F:8D:D3:9A:23:F9:DE:47:FF:C3:5E:43:C1:14:4C:EA:27:D4:6A:5A:B1:CB:5F`

The ESP32 firmware loads this PEM certificate via `WiFiClientSecure::setCACert(ASTAR_EMQX_CA_CERT)`. TLS verification is never bypassed (`setInsecure()` is never used).

## 3. ESP32 Firmware Setup

1. In the **Hardware** workspace, select **MCU Family → ESP32 Family**, choose your board (e.g., `ESP32 Dev Module`), and set **Communication → MQTT over TLS (EMQX Cloud — ESP32 Only)**.
2. Verify all pin mappings against your physical wiring (including a 5V→3.3V level shifter / voltage divider on ultrasonic `ECHO`).
3. Click **Generate Firmware (.ino)** to download `astar_robot_<board>_mqtt.ino`.
4. Copy `firmware/config/astar_secrets.example.h` into the same sketch folder as `astar_secrets.h` (note: `firmware/config/astar_secrets.h` is gitignored).
5. Edit your local `astar_secrets.h` with your Wi-Fi SSID/password and the `astar_esp32_001` MQTT password.
6. Ensure **PubSubClient (>= 2.8)** is installed in Arduino IDE / Arduino CLI alongside `esp32:esp32` core.
7. Compile and upload manually via Arduino IDE or `arduino-cli` (the web app never flashes firmware automatically).

## 4. Browser Connection Workflow

1. Open the **Monitor** workspace and set **Transport → MQTT Wireless (WSS)**.
2. Confirm Broker Hostname (`y0a61260.ala.asia-southeast1.emqxsl.com`), Port (`8084`), Path (`/mqtt`), Robot ID (`001`), and Username (`astar_web_01`).
3. Enter the session MQTT password for `astar_web_01` (kept strictly in browser RAM; never saved to IndexedDB, JSON exports, or reports).
4. Click **Connect MQTT (WSS)** (or **Mock MQTT (Offline)** to test the protocol without a live broker or hardware).
5. Use **Transfer A* Mission** to send the active planned waypoints in validated chunks, then explicitly click **ARM** and **GO** only when the robot is physically safe to move.
