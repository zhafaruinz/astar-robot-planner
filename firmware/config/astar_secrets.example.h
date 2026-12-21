// ============================================================================
// A* ROBOT PLANNER — LOCAL ESP32 WI-FI & MQTT SECRETS TEMPLATE
// ============================================================================
// Instructions:
//   1. Copy this file to: firmware/config/astar_secrets.h
//   2. Fill in your actual Wi-Fi and EMQX Cloud credentials locally.
//   3. NEVER commit firmware/config/astar_secrets.h to Git (it is gitignored).
//   4. Do NOT modify EMQX deployment settings or Knee-CPM configuration.
// ============================================================================
#pragma once

// --- Wi-Fi Credentials (2.4 GHz network reachable by ESP32) ---
#define ASTAR_WIFI_SSID       "YOUR_WIFI_SSID"
#define ASTAR_WIFI_PASSWORD   "YOUR_WIFI_PASSWORD"

// --- EMQX Cloud Serverless Broker (MQTT over TLS) ---
#define ASTAR_MQTT_HOST       "y0a61260.ala.asia-southeast1.emqxsl.com"
#define ASTAR_MQTT_PORT       8883
#define ASTAR_MQTT_USERNAME   "astar_esp32_001"
#define ASTAR_MQTT_PASSWORD   "YOUR_EMQX_ESP32_PASSWORD"

// --- Robot Namespace Identifier (astar/robot/<ID>/{cmd,telemetry,status,ack,event}) ---
#define ASTAR_ROBOT_ID        "001"

// --- Wireless OTA Password (ArduinoOTA on local Wi-Fi network) ---
#define ASTAR_OTA_PASSWORD    "YOUR_LOCAL_OTA_PASSWORD"

// --- TLS CA Certificate ---
// Public Root CA (DigiCert Global Root G2) verified from: firmware/certs/emqxsl-ca.crt
// Subject/Issuer: C=US, O=DigiCert Inc, OU=www.digicert.com, CN=DigiCert Global Root G2
// Valid: Aug 1 12:00:00 2013 GMT -> Jan 15 12:00:00 2038 GMT
// SHA-256: CB:3C:CB:B7:60:31:E5:E0:13:8F:8D:D3:9A:23:F9:DE:47:FF:C3:5E:43:C1:14:4C:EA:27:D4:6A:5A:B1:CB:5F
static const char ASTAR_EMQX_CA_CERT[] PROGMEM = R"EOF(
-----BEGIN CERTIFICATE-----
MIIDjjCCAnagAwIBAgIQAzrx5qcRqaC7KGSxHQn65TANBgkqhkiG9w0BAQsFADBh
MQswCQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3
d3cuZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBH
MjAeFw0xMzA4MDExMjAwMDBaFw0zODAxMTUxMjAwMDBaMGExCzAJBgNVBAYTAlVT
MRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5j
b20xIDAeBgNVBAMTF0RpZ2lDZXJ0IEdsb2JhbCBSb290IEcyMIIBIjANBgkqhkiG
9w0BAQEFAAOCAQ8AMIIBCgKCAQEAuzfNNNx7a8myaJCtSnX/RrohCgiN9RlUyfuI
2/Ou8jqJkTx65qsGGmvPrC3oXgkkRLpimn7Wo6h+4FR1IAWsULecYxpsMNzaHxmx
1x7e/dfgy5SDN67sH0NO3Xss0r0upS/kqbitOtSZpLYl6ZtrAGCSYP9PIUkY92eQ
q2EGnI/yuum06ZIya7XzV+hdG82MHauVBJVJ8zUtluNJbd134/tJS7SsVQepj5Wz
tCO7TG1F8PapspUwtP1MVYwnSlcUfIKdzXOS0xZKBgyMUNGPHgm+F6HmIcr9g+UQ
vIOlCsRnKPZzFBQ9RnbDhxSJITRNrw9FDKZJobq7nMWxM4MphQIDAQABo0IwQDAP
BgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAdBgNVHQ4EFgQUTiJUIBiV
5uNu5g/6+rkS7QYXjzkwDQYJKoZIhvcNAQELBQADggEBAGBnKJRvDkhj6zHd6mcY
1Yl9PMWLSn/pvtsrF9+wX3N3KjITOYFnQoQj8kVnNeyIv/iPsGEMNKSuIEyExtv4
NeF22d+mQrvHRAiGfzZ0JFrabA0UWTW98kndth/Jsw1HKj2ZL7tcu7XUIOGZX1NG
Fdtom/DzMNU+MeKNhJ7jitralj41E6Vf8PlwUHBHQRFXGU7Aj64GxJUTFy8bJZ91
8rGOmaFvE7FBcf6IKshPECBV1/MUReXgRPTqh5Uykw7+U0b6LJ3/iyK5S9kJRaTe
pLiaWN0bfVKfjllDiIGknibVb63dDcY3fe0Dkhvld1927jyNxF1WW6LZZm6zNTfl
MrY=
-----END CERTIFICATE-----
)EOF";
