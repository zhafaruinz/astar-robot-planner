# MQTT Message Protocol v1.0 — A* Robot Planner

## 1. Topic Namespace

All topics are scoped to a configurable `robotId` (`^[A-Za-z0-9_-]{1,24}$`, default `001`). Wildcard subscriptions or publications (`#`, `+`) are strictly forbidden.

| Topic | Publisher | Subscriber | QoS | Retain | Purpose |
|---|---|---|---|---|---|
| `astar/robot/<id>/cmd` | Website | ESP32 | 1 | `false` (enforced) | Versioned control & mission transfer commands |
| `astar/robot/<id>/telemetry` | ESP32 | Website | 0 | `false` | Periodic pose, sensor, PWM, and safety state |
| `astar/robot/<id>/status` | ESP32 | Website | 1 | `true` (+ LWT) | Online/offline presence and board identity |
| `astar/robot/<id>/ack` | ESP32 | Website | 1 | `false` | Correlated command acknowledgements (`cmdId`) |
| `astar/robot/<id>/event` | ESP32 | Website | 1 | `false` | Asynchronous safety stops and goal-reached events |

## 2. Command Envelope (`.../cmd`)

```json
{
  "v": "1.0",
  "cmdId": "cmd-1-a4f21c",
  "cmd": "ARM",
  "seq": 1,
  "issuedAt": 1734150000000,
  "ttlMs": 5000,
  "args": {}
}
```

### Supported Commands

- `ID` — Requests immediate status/identity publication.
- `PING` — Liveness & round-trip latency check (`PONG` ACK).
- `ARM` — Arms motors (requires `fault == NONE` and IMU ready on ESP32).
- `DISARM` — Immediately zeros PWM and sets `NAV_DISARMED`.
- `STOP` / `E-STOP` — Immediate motor halt and latches `FAULT_ESTOP`.
- `GO` — Begins local waypoint execution (requires `ARMED` state and valid mission).
- `CLEAR_FAULT` — Clears latched fault while keeping motors disarmed.
- `MISSION_BEGIN` — Starts staged mission transfer (`missionId`, `totalWaypoints`, `totalChunks`, `startX`, `startY`, `startYaw`, `forceOverwrite`). Blocked while robot is moving unless authorized.
- `MISSION_CHUNK` — Sends up to 6 `[xCm, yCm]` waypoints (`missionId`, `chunkIndex`, `waypoints`).
- `MISSION_COMMIT` — Verifies waypoint count and checksum (`missionId`, `checksum`) before activating mission.

### Receiver Validation Rules

Every incoming command is rejected with a negative ACK if any check fails:
- Invalid JSON or payload > 512 bytes (`MALFORMED_JSON` / `PAYLOAD_SIZE`)
- Protocol version != `"1.0"` (`UNSUPPORTED_VERSION`)
- Unknown command name (`UNKNOWN_COMMAND`)
- Missing `cmdId` or duplicate `cmdId` in ring buffer (`DUPLICATE_COMMAND`)
- Non-monotonic sequence `seq <= lastSeq` (`INVALID_SEQUENCE`)
- Expired command `nowMs - issuedAt > ttlMs` or invalid `ttlMs` (`EXPIRED_COMMAND` / `INVALID_TIMING`)
- Missing or out-of-range `args` (`MISSING_ARGUMENTS`)

## 3. Acknowledgement (`.../ack`)

```json
{
  "v": "1.0",
  "cmdId": "cmd-1-a4f21c",
  "cmd": "ARM",
  "ok": true,
  "code": "ARMED",
  "message": "Armed idle",
  "ts": 12450
}
```

## 4. Telemetry (`.../telemetry`)

```json
{
  "v": "1.0",
  "tMs": 12500,
  "mcu": "ESP32",
  "board": "esp32-devkit",
  "fwVersion": "4.1.0-MQTT",
  "xCm": 109.0,
  "yCm": 15.0,
  "yawDeg": 180.0,
  "frontCm": 46.0,
  "lPwm": 0,
  "rPwm": 0,
  "encLeftTicks": 0,
  "encRightTicks": 0,
  "imuOk": true,
  "navState": "DISARMED",
  "armed": false,
  "fault": "NONE",
  "missionId": "boot-plan",
  "dataSource": "mqtt_hardware"
}
```

Unavailable sensor fields are omitted or `null` rather than fabricated. Mock telemetry always carries `"dataSource": "mock"`.

## 5. Retained Status & Stale Detection (`.../status`)

On connect, the ESP32 publishes a retained online status and registers a Last Will and Testament (LWT) offline payload (`"online": false, "state": "offline", "reason": "lwt"`). The browser checks epoch timestamps against `staleStatusThresholdMs` (15 s) to flag stale retained online messages.

## 6. Hardened Validation & ACK Lifecycle (Protocol v1.0)

- **Timestamp & Staleness on ESP32:** `issuedAt` (64-bit Unix epoch ms) and `ttlMs` (`250..60000` ms) are validated on every command. If ESP32 has not yet acquired NTP epoch time (`time(nullptr) < 1700000000`), the firmware anchors a relative host-clock offset on the first valid command of the session and rejects stale/replayed commands (`EXPIRED_COMMAND`).
- **Duplicate & Sequence Ordering:** `cmdId` deduplication (`DUPLICATE_COMMAND`) is evaluated before monotonic sequence checks (`INVALID_SEQUENCE`), matching the JavaScript validator.
- **Staged Mission Transfer Validation:** `MISSION_BEGIN` validates `missionId`, `totalWaypoints` (`1..48`), and `totalChunks`; `MISSION_CHUNK` enforces `missionId` match (`MISSION_ID_MISMATCH`), strict sequential `chunkIndex` order (`INVALID_CHUNK_ORDER`), and max 6 waypoints per chunk; `MISSION_COMMIT` verifies chunk completeness and final `checksum` (`CHECKSUM_MISMATCH`) before atomically replacing the active mission.
- **Per-Command ACK Tracking (`pendingAcks`):** Each browser command tracks individual timeout timers (`sending` → `acknowledged` | `rejected` | `timeout` | `cancelled`), ignores duplicate ACKs (`duplicate_ack`), flags late ACKs after timeout (`late_ack`), and clears all timers on disconnect.
- **4-State Connection Model:** The UI separates **Broker Connection**, **Device Connection**, **Telemetry Health** (`fresh` ≤ 3.5 s / `stale` / `missing`), and **Robot State**. `ARM`, `GO`, and `MANUAL` (WASD) are disabled unless the device is online and telemetry is fresh; `E-STOP` remains available independently of telemetry freshness.
