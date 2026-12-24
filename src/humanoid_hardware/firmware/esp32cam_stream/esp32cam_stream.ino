// ESP32-CAM (AI Thinker) on its ESP32-CAM-MB USB base: sends video to the laptop,
// over the USB cable (always) and over Wi-Fi (when it is connected).
//
// Upload with  bash flash.sh camera  (or Arduino IDE: board "AI Thinker ESP32-CAM").
// USB is the reliable way; Wi-Fi (2.4 GHz only) was slow and stopped at times.
//
//   http://robotcam.local:81/stream   video (MJPEG), one viewer at a time
//   http://robotcam.local:81/photo    one picture
//
// The ball is found on the laptop, where the program also works out how far away it is.

#include <WiFi.h>
#include <ESPmDNS.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "esp_rom_crc.h"
#include "wifi_secrets.h"   // WIFI_NAME and WIFI_PASSWORD; flash.sh writes it

// White balance. The fixed setting 3 turned everything purple; the ball model needs no fixed colours.
#define LIGHT 0             // 0 automatic, 1 sun, 2 cloudy, 3 office lamps, 4 home lamps

static const char *HEAD = "\r\n--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

esp_err_t stream(httpd_req_t *request) {
  httpd_resp_set_type(request, "multipart/x-mixed-replace;boundary=frame");
  esp_err_t result = ESP_OK;
  int missed = 0;
  unsigned long last = 0;
  while (result == ESP_OK) {
    camera_fb_t *picture = esp_camera_fb_get();
    if (!picture) {
      if (++missed > 20) ESP.restart();        // the camera chip hangs: start again
      delay(50);
      continue;
    }
    missed = 0;
    if (millis() - last < 90) {                // 10 pictures a second are plenty
      esp_camera_fb_return(picture);
      delay(5);
      continue;
    }
    last = millis();
    char head[96];
    int n = snprintf(head, sizeof(head), HEAD, (unsigned)picture->len);
    result = httpd_resp_send_chunk(request, head, n);
    if (result == ESP_OK)
      result = httpd_resp_send_chunk(request, (const char *)picture->buf, picture->len);
    esp_camera_fb_return(picture);
  }
  return result;
}

esp_err_t photo(httpd_req_t *request) {
  camera_fb_t *picture = esp_camera_fb_get();
  if (!picture) return httpd_resp_send_500(request);
  httpd_resp_set_type(request, "image/jpeg");
  char signal[12];                             // read it with  curl -I or -D -
  snprintf(signal, sizeof(signal), "%d", (int)WiFi.RSSI());
  httpd_resp_set_hdr(request, "X-Wifi-dBm", signal);
  esp_err_t result = httpd_resp_send(request, (const char *)picture->buf, picture->len);
  esp_camera_fb_return(picture);
  return result;
}

bool startCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = 5;   c.pin_d1 = 18;  c.pin_d2 = 19;  c.pin_d3 = 21;
  c.pin_d4 = 36;  c.pin_d5 = 39;  c.pin_d6 = 34;  c.pin_d7 = 35;
  c.pin_xclk = 0; c.pin_pclk = 22; c.pin_vsync = 25; c.pin_href = 23;
  c.pin_sccb_sda = 26; c.pin_sccb_scl = 27;
  c.pin_pwdn = 32; c.pin_reset = -1;
  // This clock disturbs the board's own Wi-Fi. Measured on channel 11 on 2026-12-24:
  // 8 MHz 179 KB/s, 20 MHz 90, 16 MHz 41, 10 MHz 0. Try others if the router changes channel.
  c.xclk_freq_hz = 8000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_QVGA;               // 320 x 240
  c.jpeg_quality = 14;                         // bigger number: smaller pictures
  bool extra = psramFound();
  c.fb_count = extra ? 3 : 1;
  c.fb_location = extra ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode = extra ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;
  esp_err_t error = esp_camera_init(&c);
  if (error != ESP_OK) {
    Serial.printf("camera error 0x%x: press the camera's flat cable in and close its latch\n", error);
    return false;
  }
  sensor_t *sensor = esp_camera_sensor_get();
  sensor->set_whitebal(sensor, 1);
  sensor->set_awb_gain(sensor, 1);
  sensor->set_wb_mode(sensor, LIGHT);
  return true;
}

void setup() {
  Serial.begin(921600);
  Serial.println();
  pinMode(4, OUTPUT);
  digitalWrite(4, LOW);                        // the bright flash lamp stays off
  if (!startCamera()) {
    delay(3000);
    ESP.restart();
  }
  WiFi.mode(WIFI_STA);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);   // the strongest of several access points
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_NAME, WIFI_PASSWORD);
  WiFi.setSleep(false);
}

void startServer() {
  MDNS.begin("robotcam");
  MDNS.addService("http", "tcp", 81);
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 81;
  config.lru_purge_enable = true;
  httpd_handle_t server = nullptr;
  httpd_uri_t a = {}, b = {};
  a.uri = "/stream"; a.method = HTTP_GET; a.handler = stream;
  b.uri = "/photo";  b.method = HTTP_GET; b.handler = photo;
  if (httpd_start(&server, &config) == ESP_OK) {
    httpd_register_uri_handler(server, &a);
    httpd_register_uri_handler(server, &b);
  }
}

// USB video, always on: "RCAM", length, CRC-32 (both little endian), then the JPEG.
void loop() {
  static bool served = false, usb = false;
  static int missed = 0;
  static unsigned long last = 0;
  while (Serial.available()) {
    if (Serial.read() == 'U' && !usb) {        // the laptop has the USB video: Wi-Fi only gets in the way
      usb = true;
      WiFi.setAutoReconnect(false);
      WiFi.disconnect(true);
      WiFi.mode(WIFI_OFF);
      Serial.println("\nUSB video in use, Wi-Fi off until the next restart");
    }
  }
  if (!usb && !served && WiFi.status() == WL_CONNECTED) {
    startServer();
    served = true;
    Serial.printf("\ncamera ready: http://%s:81/stream   Wi-Fi signal %d dBm\n",
                  WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
  }
  if (millis() - last < 100) {
    delay(2);
    return;
  }
  last = millis();
  camera_fb_t *picture = esp_camera_fb_get();
  if (!picture) {
    if (++missed > 20) ESP.restart();
    return;
  }
  missed = 0;
  uint32_t head[2] = {(uint32_t)picture->len, esp_rom_crc32_le(0, picture->buf, picture->len)};
  Serial.write((const uint8_t *)"RCAM", 4);
  Serial.write((const uint8_t *)head, 8);
  Serial.write(picture->buf, picture->len);
  esp_camera_fb_return(picture);
}
