#pragma once
#include "arduino_stub.h"
struct WiFiUDP {
  void begin(int) {}
  int parsePacket() { return Serial.available(); }
  int available() { return Serial.available(); }
  int read() { return Serial.read(); }
  IPAddress remoteIP() { return {}; }
  uint16_t remotePort() { return 5000; }
  void beginPacket(IPAddress, uint16_t) {}
  void print(const char *s) { Serial.print(s); }
  void endPacket() {}
};
