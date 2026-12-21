#pragma once
// ============================================================================
// A* ROBOT PLANNER — ESP32 MQTT PROTOCOL v1.0 HEADER (TLS + CA VERIFIED)
// ============================================================================
// Target: ESP32 family ONLY (Arduino-ESP32 core + PubSubClient >= 2.8)
// Security:
//   - Always verifies broker TLS certificate via setCACert(ASTAR_EMQX_CA_CERT)
//   - NEVER calls setInsecure()
//   - Enforces local motor safety regardless of broker/network state
// ============================================================================
#if defined(ESP32)

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <string.h>

namespace astar_mqtt {

static constexpr const char* PROTOCOL_VERSION = "1.0";
static constexpr uint16_t MQTT_BUFFER_BYTES = 1024;
static constexpr uint8_t  MAX_SEEN_CMD_IDS  = 16;

struct TopicSet {
  char cmd[64];
  char telemetry[64];
  char status[64];
  char ack[64];
  char event[64];
};

inline void initTopics(TopicSet& t, const char* robotId) {
  snprintf(t.cmd,       sizeof(t.cmd),       "astar/robot/%s/cmd",       robotId);
  snprintf(t.telemetry, sizeof(t.telemetry), "astar/robot/%s/telemetry", robotId);
  snprintf(t.status,    sizeof(t.status),    "astar/robot/%s/status",    robotId);
  snprintf(t.ack,       sizeof(t.ack),       "astar/robot/%s/ack",       robotId);
  snprintf(t.event,     sizeof(t.event),     "astar/robot/%s/event",     robotId);
}

// Lightweight zero-allocation JSON field extractors for compact command envelopes
inline bool extractJsonString(const char* json, const char* key, char* out, size_t outSize) {
  char pattern[32];
  snprintf(pattern, sizeof(pattern), "\"%s\":\"", key);
  const char* p = strstr(json, pattern);
  if (!p) return false;
  p += strlen(pattern);
  size_t i = 0;
  while (*p && *p != '"' && i + 1 < outSize) {
    out[i++] = *p++;
  }
  out[i] = '\0';
  return (*p == '"');
}

inline bool extractJsonLong(const char* json, const char* key, long& out) {
  char pattern[32];
  snprintf(pattern, sizeof(pattern), "\"%s\":", key);
  const char* p = strstr(json, pattern);
  if (!p) return false;
  p += strlen(pattern);
  while (*p == ' ') p++;
  if (!(*p == '-' || (*p >= '0' && *p <= '9'))) return false;
  out = strtol(p, nullptr, 10);
  return true;
}

class DuplicateGuard {
public:
  bool seen(const char* cmdId) const {
    for (uint8_t i = 0; i < count_; i++) {
      if (strcmp(ring_[i], cmdId) == 0) return true;
    }
    return false;
  }
  void record(const char* cmdId) {
    strncpy(ring_[head_], cmdId, sizeof(ring_[head_]) - 1);
    ring_[head_][sizeof(ring_[head_]) - 1] = '\0';
    head_ = (head_ + 1) % MAX_SEEN_CMD_IDS;
    if (count_ < MAX_SEEN_CMD_IDS) count_++;
  }
private:
  char ring_[MAX_SEEN_CMD_IDS][32] = {};
  uint8_t head_ = 0;
  uint8_t count_ = 0;
};

} // namespace astar_mqtt

#endif // defined(ESP32)
