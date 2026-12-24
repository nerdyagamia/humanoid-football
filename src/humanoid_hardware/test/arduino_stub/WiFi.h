#pragma once
#include "arduino_stub.h"
#define WL_CONNECTED 3
struct WiFiClass {
  void begin(const char *, const char *) {}
  void setSleep(bool) {}
  int status() { return WL_CONNECTED; }
  IPAddress localIP() { return {}; }
};
inline WiFiClass WiFi;
