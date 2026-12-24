// Humanoid football kicker: ESP32, 8 x MG995, MPU6050 + HMC5883L.
//
// Upload with  bash flash.sh servos  (or Arduino IDE: board "ESP32 Dev Module", library
// "Adafruit PWM Servo Driver Library").
//
// Sensors: 3V3 -> VCC   GND -> GND   GPIO21 -> SDA   GPIO22 -> SCL
//          The compass may be an HMC5883L or its common copy QMC5883L, on the same two
//          wires or behind the MPU6050 (GY-86/87 boards). It is found by itself.
// Servos, one of these two; the sketch looks for the PCA9685 when it starts:
//   PCA9685 board: on the same 3V3, GND, SDA, SCL; servo n in channel n
//   no board:      signal wires straight to the ESP32, see SERVO_PIN below
// Servo power: its own 6 V supply, 10 A or more. All grounds joined.
//          Never feed the servos from the ESP32.
//
// Lines from ROS, checked with the XOR of the characters before '*':
//   S,<channel>:<microseconds>,...*XX   move servos       O*XX   all servos off
//   P*XX                                hello, so that the Wi-Fi version knows whom to answer
// Lines to ROS:
//   K,<good>,<bad>*XX                   once a second
//   H,<pca9685>,<mpu6050>,<compass>*XX  once a second: found 1 or not 0; compass 1 HMC, 2 QMC
//   I,ax,ay,az,gx,gy,gz*XX              50 times a second, m/s^2 and rad/s
//   M,x,y,z*XX                          10 times a second, microtesla
//
// If ROS goes quiet the servos hold their last position, so the robot does not collapse.

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#ifndef USE_WIFI
#define USE_WIFI 0          // 0: USB cable.  1: Wi-Fi (UDP), name and password in wifi_secrets.h
#endif
#ifndef USE_IMU
#define USE_IMU  1          // 1: MPU6050 and compass on SDA/SCL
#endif

#if USE_WIFI
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESPmDNS.h>
#include "wifi_secrets.h"   // WIFI_NAME and WIFI_PASSWORD; flash.sh writes it
WiFiUDP udp;
IPAddress laptop;
uint16_t laptopPort = 0;
#endif

const int PULSE_MIN = 500, PULSE_MAX = 2500;   // microseconds; never leave this range
// Without a PCA9685:       channel  0   1   2   3   4   5   6   7
const int SERVO_PIN[8] =            {13, 18, 19, 23, 25, 26, 27, 32};
//  ankle L, ankle R, knee L, knee R, hip L, hip R, shoulder L, shoulder R
Adafruit_PWMServoDriver board(0x40);
bool havePca = false;
int haveImu = 0, haveMag = 0;                  // haveMag: 1 HMC5883L, 2 QMC5883L
char line[160];
size_t used = 0;
bool tooLong = false;
unsigned long good = 0, bad = 0, lastAlive = 0, lastImu = 0;

void sendLine(const char *body) {
  uint8_t check = 0;
  for (const char *c = body; *c; c++) check ^= (uint8_t)*c;
  char out[160];
  snprintf(out, sizeof(out), "%s*%02X\n", body, check);
#if USE_WIFI
  if (laptopPort) {
    udp.beginPacket(laptop, laptopPort);
    udp.print(out);
    udp.endPacket();
  }
#else
  Serial.print(out);
#endif
}

bool answers(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

void allOff() {
  if (havePca) for (int c = 0; c < 16; c++) board.setPWM(c, 0, 4096);
  else for (int c = 0; c < 8; c++) ledcWrite(SERVO_PIN[c], 0);
}

void movePulse(int channel, int us) {
  if (havePca) board.writeMicroseconds(channel, us);
  else ledcWrite(SERVO_PIN[channel], (uint32_t)((uint64_t)us * 65536 / 20000));   // 50 Hz, 16 bit
}

// Returns true if the text is "S,<channel>:<us>,..." and has moved the servos.
bool moveServos(char *text) {
  int channel[16], pulse[16], n = 0;
  for (char *p = text; *p == ','; ) {
    char *end;
    long c = strtol(p + 1, &end, 10);
    if (end == p + 1 || *end != ':' || c < 0 || c >= (havePca ? 16 : 8) || n == 16) return false;
    char *number = end + 1;
    long us = strtol(number, &end, 10);
    if (end == number || us < PULSE_MIN || us > PULSE_MAX) return false;
    channel[n] = (int)c;
    pulse[n++] = (int)us;
    p = end;
    if (*p && *p != ',') return false;
  }
  for (int i = 0; i < n; i++) movePulse(channel[i], pulse[i]);
  return n > 0;
}

void handleLine(char *text) {
  char *star = strrchr(text, '*');
  bool ok = false;
  if (star) {
    uint8_t check = 0;
    for (char *c = text; c < star; c++) check ^= (uint8_t)*c;
    if (strtoul(star + 1, nullptr, 16) == check && star[1]) {
      *star = 0;
      if (text[0] == 'S') ok = moveServos(text + 1);
      else if (text[0] == 'O' && text[1] == 0) { allOff(); ok = true; }
      else if (text[0] == 'P' && text[1] == 0) ok = true;
    }
  }
  if (ok) good++; else bad++;
}

void takeChar(char c) {
  if (c == '\n') {
    line[used] = 0;
    if (tooLong) bad++;
    else if (used) handleLine(line);
    used = 0;
    tooLong = false;
  } else if (c != '\r') {
    if (used < sizeof(line) - 1) line[used++] = c;
    else tooLong = true;
  }
}

#if USE_IMU
void imuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

float gyroZero[3] = {0, 0, 0};

bool imuRead(float *v) {                       // ax ay az [m/s^2], gx gy gz [rad/s]
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(0x68, 14) != 14) return false;
  int16_t raw[7];
  for (int i = 0; i < 7; i++) {
    int high = Wire.read();
    raw[i] = (int16_t)((high << 8) | Wire.read());
  }
  for (int i = 0; i < 3; i++) {
    v[i] = raw[i] * 9.80665f / 8192.0f;                              // +-4 g
    v[3 + i] = raw[4 + i] * 0.01745329f / 65.5f - gyroZero[i];       // +-500 deg/s
  }
  return true;
}

void imuSetup() {
  imuWrite(0x6B, 0x00);
  imuWrite(0x1A, 0x03);
  imuWrite(0x1B, 0x08);
  imuWrite(0x1C, 0x08);
  imuWrite(0x6A, 0x00);                        // open the way to a compass wired
  imuWrite(0x37, 0x02);                        // behind the MPU6050
}

void imuStart() {                              // keep the robot still while it starts
  haveImu = answers(0x68);
  if (haveImu) {
    imuSetup();
    delay(100);
    for (int attempt = 0; attempt < 5; attempt++) {     // again if it was being moved
      float sum[3] = {0, 0, 0}, low[3] = {9, 9, 9}, high[3] = {-9, -9, -9}, v[6];
      int n = 0;
      for (int k = 0; k < 3; k++) gyroZero[k] = 0;
      for (int i = 0; i < 200; i++) {
        if (imuRead(v)) {
          for (int k = 0; k < 3; k++) {
            sum[k] += v[3 + k];
            if (v[3 + k] < low[k]) low[k] = v[3 + k];
            if (v[3 + k] > high[k]) high[k] = v[3 + k];
          }
          n++;
        }
        delay(3);
      }
      for (int k = 0; k < 3 && n; k++) gyroZero[k] = sum[k] / n;
      if (n && high[0] - low[0] < 0.1f && high[1] - low[1] < 0.1f && high[2] - low[2] < 0.1f) break;
    }
  }
}

void magWrite(uint8_t address, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

void magStart() {
  haveMag = answers(0x1E) ? 1 : answers(0x0D) ? 2 : 0;
  if (haveMag == 1) {                          // HMC5883L: 75 Hz, +-1.3 gauss
    magWrite(0x1E, 0x00, 0x78);
    magWrite(0x1E, 0x01, 0x20);
    magWrite(0x1E, 0x02, 0x00);
  } else if (haveMag == 2) {                   // QMC5883L: 200 Hz, +-8 gauss
    magWrite(0x0D, 0x0B, 0x01);
    magWrite(0x0D, 0x09, 0x1D);
  }
}

bool magRead(float *v) {                       // microtesla
  uint8_t address = haveMag == 1 ? 0x1E : 0x0D, b[6];
  Wire.beginTransmission(address);
  Wire.write(haveMag == 1 ? 0x03 : 0x00);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)address, 6) != 6) return false;
  for (int i = 0; i < 6; i++) b[i] = Wire.read();
  if (haveMag == 1) {                          // high byte first, order x z y
    v[0] = (int16_t)((b[0] << 8) | b[1]) / 10.9f;
    v[2] = (int16_t)((b[2] << 8) | b[3]) / 10.9f;
    v[1] = (int16_t)((b[4] << 8) | b[5]) / 10.9f;
  } else {                                     // low byte first, order x y z
    for (int i = 0; i < 3; i++) v[i] = (int16_t)((b[2 * i + 1] << 8) | b[2 * i]) / 30.0f;
  }
  return true;
}
#endif

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  Wire.setClock(400000);
  Wire.setTimeOut(20);                         // a loose sensor wire must not stop the servos
  havePca = answers(0x40);
  if (havePca) {
    board.begin();
    board.setPWMFreq(50);
  } else {
    for (int c = 0; c < 8; c++) ledcAttach(SERVO_PIN[c], 50, 16);
  }
  allOff();                                    // limp until ROS asks for a pose
#if USE_IMU
  imuStart();
  magStart();
#endif
#if USE_WIFI
  WiFi.begin(WIFI_NAME, WIFI_PASSWORD);
  WiFi.setSleep(false);
  while (WiFi.status() != WL_CONNECTED) delay(300);
  Serial.print("address for ROS: udp:");
  Serial.print(WiFi.localIP());
  Serial.println(":4210");
  MDNS.begin("robotservos");                   // reachable as robotservos.local
  udp.begin(4210);
#endif
}

void loop() {
#if USE_WIFI
  if (udp.parsePacket()) {
    laptop = udp.remoteIP();
    laptopPort = udp.remotePort();
    while (udp.available()) takeChar((char)udp.read());
  }
#else
  while (Serial.available()) takeChar((char)Serial.read());
#endif
  unsigned long now = millis();
  if (now - lastAlive >= 1000) {
    lastAlive = now;
    char out[48];
    snprintf(out, sizeof(out), "K,%lu,%lu", good, bad);
    sendLine(out);
#if USE_IMU
    if (!haveImu && answers(0x68)) {           // a loose wire that is back
      imuSetup();
      haveImu = 1;
      if (!haveMag) magStart();
    }
#endif
    snprintf(out, sizeof(out), "H,%d,%d,%d", (int)havePca, haveImu, haveMag);
    sendLine(out);
  }
#if USE_IMU
  if (now - lastImu >= 20) {
    lastImu = now;
    float v[6];
    static int turn = 0;
    if (haveMag && ++turn % 5 == 0 && magRead(v)) {
      char out[64];
      snprintf(out, sizeof(out), "M,%.1f,%.1f,%.1f", v[0], v[1], v[2]);
      sendLine(out);
    }
    if (haveImu && !imuRead(v)) haveImu = 0;
    else if (haveImu) {
      char out[96];
      snprintf(out, sizeof(out), "I,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f", v[0], v[1], v[2], v[3], v[4], v[5]);
      sendLine(out);
    }
  }
#endif
}
