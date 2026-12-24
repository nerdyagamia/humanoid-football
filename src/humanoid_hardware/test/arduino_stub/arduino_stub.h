// Just enough of the Arduino libraries to run the sketch on a PC.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <iterator>
#include <string>
inline std::string input;
inline size_t at = 0;
inline unsigned long clock_ms = 0;
inline unsigned long millis() { return clock_ms; }
inline void delay(unsigned long ms) { clock_ms += ms; }
struct IPAddress {};
struct Port {
  void begin(int) {}
  int available() { return (int)(input.size() - at); }
  int read() { return input[at++]; }
  void print(const char *s) { fputs(s, stdout); }
  void print(IPAddress) {}
  void println(const char *s) { puts(s); }
};
inline Port Serial;
inline bool ledcAttach(int, int, int) { return true; }
inline bool ledcWrite(int pin, uint32_t duty) { if (duty) printf("PIN %d %u\n", pin, (unsigned)duty); return true; }
