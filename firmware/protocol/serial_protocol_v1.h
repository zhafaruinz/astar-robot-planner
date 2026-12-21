#pragma once
#include <Arduino.h>
#include <string.h>

// Compact, SRAM-safe Serial Protocol v1 (works identically on 2 KB AVR & ESP32).
// Outgoing frames:
//   V1,ID,<fwVersion>,<mcu>,<board>
//   V1,TEL,<tMs>,<xCm>,<yCm>,<yawDeg>,<frontCm>,<lPwm>,<rPwm>,<navState>,<armed>,<fault>
//   V1,ACK,<cmd>
//   V1,ERR,<code>,<msg>
// Incoming commands (newline-terminated):
//   PING | ID | ARM | DISARM | STOP | GO | CLEAR_FAULT

class SerialProtocolV1 {
public:
  char rxBuf[40];
  uint8_t rxLen;

  void init(uint32_t baudRate) {
    rxLen = 0;
    Serial.begin(baudRate);
  }

  void sendId(const char* fwVer, const char* mcu, const char* board) {
    Serial.print(F("V1,ID,"));
    Serial.print(fwVer);
    Serial.print(',');
    Serial.print(mcu);
    Serial.print(',');
    Serial.println(board);
  }

  void sendTelemetry(uint32_t tMs, float x, float y, float yaw, float frontCm,
                     int16_t lPwm, int16_t rPwm, uint8_t navState, bool armed, uint8_t fault) {
    Serial.print(F("V1,TEL,"));
    Serial.print(tMs);
    Serial.print(',');
    Serial.print(x, 1);
    Serial.print(',');
    Serial.print(y, 1);
    Serial.print(',');
    Serial.print(yaw, 1);
    Serial.print(',');
    Serial.print(frontCm, 1);
    Serial.print(',');
    Serial.print(lPwm);
    Serial.print(',');
    Serial.print(rPwm);
    Serial.print(',');
    Serial.print(navState);
    Serial.print(',');
    Serial.print(armed ? 1 : 0);
    Serial.print(',');
    Serial.println(fault);
  }

  void sendAck(const char* cmd) {
    Serial.print(F("V1,ACK,"));
    Serial.println(cmd);
  }

  void sendErr(uint8_t code, const char* msg) {
    Serial.print(F("V1,ERR,"));
    Serial.print(code);
    Serial.print(',');
    Serial.println(msg);
  }

  bool pollCommand(char* outCmd, uint8_t outSize) {
    while (Serial.available() > 0) {
      char ch = (char)Serial.read();
      if (ch == '\r') continue;
      if (ch == '\n') {
        rxBuf[rxLen] = '\0';
        if (rxLen > 0) {
          strncpy(outCmd, rxBuf, outSize - 1);
          outCmd[outSize - 1] = '\0';
          rxLen = 0;
          return true;
        }
        rxLen = 0;
      } else if (rxLen < sizeof(rxBuf) - 1) {
        rxBuf[rxLen++] = ch;
      }
    }
    return false;
  }
};
