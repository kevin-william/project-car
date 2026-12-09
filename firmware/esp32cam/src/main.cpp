// JPEG streaming for Arduino-ESP32 3.3.5.
// VGA uses two PSRAM buffers; boards without PSRAM retain QVGA in internal RAM.
#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "camera_pins.h"
#include "wifi_config.h"
#include "controller_bridge.h"

namespace {
esp_err_t cameraError = ESP_FAIL;
uint32_t cameraClock = 20000000;
bool cameraPsram = false;

esp_err_t startCamera(uint32_t clock) {
  pinMode(PWDN_GPIO_NUM, OUTPUT);
  digitalWrite(PWDN_GPIO_NUM, HIGH);
  delay(100);
  digitalWrite(PWDN_GPIO_NUM, LOW);
  delay(100);
  camera_config_t config = {};
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.ledc_timer = LEDC_TIMER_0;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.xclk_freq_hz = clock;
  config.pixel_format = PIXFORMAT_JPEG;
  cameraPsram = psramFound();
  config.frame_size = cameraPsram ? FRAMESIZE_VGA : FRAMESIZE_QVGA;
  config.jpeg_quality = 15;
  config.fb_count = cameraPsram ? 2 : 1;
  config.fb_location = cameraPsram ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  config.grab_mode = cameraPsram ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;
  return esp_camera_init(&config);
}

esp_err_t unavailable(httpd_req_t *request) {
  httpd_resp_set_status(request, "503 Service Unavailable");
  httpd_resp_set_type(request, "application/json");
  char body[160];
  snprintf(body, sizeof(body), "{\"error\":\"camera_init_failed\",\"last_error\":%d,\"error_name\":\"%s\"}",
           static_cast<int>(cameraError), esp_err_to_name(cameraError));
  return httpd_resp_send(request, body, HTTPD_RESP_USE_STRLEN);
}

esp_err_t status(httpd_req_t *request) {
  char body[384];
  snprintf(body, sizeof(body),
    "{\"firmware\":\"camera-v2\",\"ready\":%s,\"sleeping\":%s,\"last_error\":%d,\"error_name\":\"%s\",\"width\":%u,\"height\":%u,\"psram\":%s,\"frame_buffers\":%u,\"xclk_hz\":%lu,\"uptime\":%lu}",
    cameraError == ESP_OK ? "true" : "false", cameraError == ESP_OK ? "false" : "true",
    static_cast<int>(cameraError), esp_err_to_name(cameraError),
    cameraPsram ? 640U : 320U, cameraPsram ? 480U : 240U,
    cameraPsram ? "true" : "false", cameraPsram ? 2U : 1U,
    static_cast<unsigned long>(cameraClock), static_cast<unsigned long>(millis() / 1000));
  httpd_resp_set_type(request, "application/json");
  httpd_resp_set_hdr(request, "Cache-Control", "no-store");
  return httpd_resp_send(request, body, HTTPD_RESP_USE_STRLEN);
}

esp_err_t capture(httpd_req_t *request) {
  if (cameraError != ESP_OK) return unavailable(request);
  camera_fb_t *frame = esp_camera_fb_get();
  if (!frame) {
    httpd_resp_set_status(request, "503 Service Unavailable");
    return httpd_resp_send(request, "Frame unavailable", HTTPD_RESP_USE_STRLEN);
  }
  httpd_resp_set_type(request, "image/jpeg");
  httpd_resp_set_hdr(request, "Cache-Control", "no-store");
  esp_err_t result = httpd_resp_send(request, reinterpret_cast<char *>(frame->buf), frame->len);
  esp_camera_fb_return(frame);
  return result;
}

esp_err_t stream(httpd_req_t *request) {
  if (cameraError != ESP_OK) return unavailable(request);
  httpd_resp_set_type(request, "multipart/x-mixed-replace; boundary=frame");
  httpd_resp_set_hdr(request, "Cache-Control", "no-store");
  while (true) {
    camera_fb_t *frame = esp_camera_fb_get();
    if (!frame) return ESP_FAIL;
    char header[100];
    int size = snprintf(header, sizeof(header), "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                        static_cast<unsigned>(frame->len));
    esp_err_t result = httpd_resp_send_chunk(request, header, size);
    if (result == ESP_OK) result = httpd_resp_send_chunk(request, reinterpret_cast<char *>(frame->buf), frame->len);
    if (result == ESP_OK) result = httpd_resp_send_chunk(request, "\r\n", 2);
    esp_camera_fb_return(frame);
    if (result != ESP_OK) return result;
    delay(100);
  }
}

esp_err_t index(httpd_req_t *request) {
  httpd_resp_set_type(request, "text/html; charset=utf-8");
  return httpd_resp_send(request,
    "<!doctype html><meta charset=utf-8><title>Camera</title><h1>Camera</h1>"
    "<p>Abra o servico de video no computador para visualizar a camera.</p>"
    "<p><a href=/status>Diagnostico da camera</a></p>",
    HTTPD_RESP_USE_STRLEN);
}

bool route(httpd_handle_t server, const char *path, esp_err_t (*handler)(httpd_req_t *)) {
  httpd_uri_t uri = {};
  uri.uri = path;
  uri.method = HTTP_GET;
  uri.handler = handler;
  return httpd_register_uri_handler(server, &uri) == ESP_OK;
}

bool servers() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.send_wait_timeout = 3;
  config.recv_wait_timeout = 3;
  httpd_handle_t control = nullptr;
  if (httpd_start(&control, &config) != ESP_OK) return false;
  if (!route(control, "/", index) || !route(control, "/status", status) || !route(control, "/capture", capture)) return false;
  config.server_port = 81;
  ++config.ctrl_port;
  httpd_handle_t video = nullptr;
  return httpd_start(&video, &config) == ESP_OK && route(video, "/stream", stream);
}
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("CAMERA v2 - AI-Thinker, VGA with PSRAM");
  for (uint32_t clock : {20000000U, 10000000U}) {
    cameraClock = clock;
    cameraError = startCamera(clock);
    Serial.printf("Camera XCLK=%lu: 0x%x (%s)\n", static_cast<unsigned long>(clock),
                  cameraError, esp_err_to_name(cameraError));
    if (cameraError == ESP_OK) {
      sensor_t *sensor = esp_camera_sensor_get();
      if (sensor) Serial.printf("Sensor PID=0x%04x VER=0x%02x\n", sensor->id.PID, sensor->id.VER);
      Serial.printf("Capture %ux%u, PSRAM=%s, buffers=%u\n",
                    cameraPsram ? 640U : 320U, cameraPsram ? 480U : 240U,
                    cameraPsram ? "yes" : "no", cameraPsram ? 2U : 1U);
      break;
    }
    delay(500);
  }
  WiFi.setHostname("esp32cam");
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  if (!servers()) Serial.println("HTTP server startup failed");
  if (!controller_bridge::start()) Serial.println("Controller UART bridge startup failed (port 82)");
}

void loop() {
  static bool connected = false;
  bool now = WiFi.status() == WL_CONNECTED;
  if (now && !connected) {
    Serial.printf("MINIMAL_CAMERA IP=%s\n", WiFi.localIP().toString().c_str());
    MDNS.end();
    if (MDNS.begin("esp32cam")) MDNS.addService("http", "tcp", 80);
  }
  connected = now;
  delay(1000);
}
