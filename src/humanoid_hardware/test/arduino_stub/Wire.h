#pragma once
#include "arduino_stub.h"
// PCA9685, MPU6050 lying still (1 g up, gyro with a constant error) and a compass.
// DEVICES: 1 PCA9685 + 2 MPU6050 + 4 HMC5883L + 8 QMC5883L are connected.
#ifndef DEVICES
#define DEVICES 7
#endif
struct TwoWire {
  int i = 0, address = 0;
  void begin(int, int) {}
  void setClock(int) {}
  void setTimeOut(int) {}
  void beginTransmission(int a) { address = a; }
  void write(int) {}
  bool there() {
    return (address == 0x40 && DEVICES & 1) || (address == 0x68 && DEVICES & 2)
        || (address == 0x1E && DEVICES & 4) || (address == 0x0D && DEVICES & 8);
  }
  int endTransmission(bool = true) { return there() ? 0 : 2; }
  int requestFrom(int a, int n) { address = a; i = 0; return there() ? n : 0; }
  int read() {
    const int16_t imu[7] = {0, 0, 8192, 1000, 40, -30, 25};
    const int16_t hmc[3] = {218, -436, 109};          // x, z, y: 20, -40, 10 uT
    const int16_t qmc[3] = {600, 300, -1200};         // x, y, z: 20, 10, -40 uT
    bool low = i % 2;
    if (address == 0x0D) low = !low;
    int16_t v = address == 0x68 ? imu[i / 2] : address == 0x1E ? hmc[i / 2] : qmc[i / 2];
    i++;
    return low ? (v & 0xFF) : ((uint16_t)v >> 8);
  }
};
inline TwoWire Wire;
