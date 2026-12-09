#include <Arduino.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "camera_pins.h"
#include "wifi_config.h"

namespace {
SemaphoreHandle_t cameraMutex;
bool cameraReady = false;
uint32_t generation = 0;
esp_err_t lastError = ESP_OK;
httpd_handle_t controlServer = nullptr;
httpd_handle_t videoServer = nullptr;
constexpr int targetFps = 15;
constexpr char boundary[] = "esp32cam-frame";

// Called only with cameraMutex held, including boot.
esp_err_t startCameraLocked() {
  if (cameraReady) return ESP_OK;
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_VGA;
  config.jpeg_quality = 12;
  config.fb_count = psramFound() ? 2 : 1;
  config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  config.grab_mode = psramFound() ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;
  // Without PSRAM, QVGA reduces internal memory pressure.
  if (!psramFound()) config.frame_size = FRAMESIZE_QVGA;
  lastError = esp_camera_init(&config);
  cameraReady = lastError == ESP_OK;
  if (cameraReady) ++generation;
  return lastError;
}

esp_err_t json(httpd_req_t *req, const char *body, const char *status = "200 OK") {
  httpd_resp_set_status(req, status);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}

esp_err_t startHandler(httpd_req_t *req) {
  xSemaphoreTake(cameraMutex, portMAX_DELAY);
  esp_err_t result = startCameraLocked();
  xSemaphoreGive(cameraMutex);
  if (result != ESP_OK) return json(req, "{\"error\":\"camera_init_failed\"}", "500 Internal Server Error");
  return json(req, "{\"status\":\"started\"}");
}

esp_err_t stopHandler(httpd_req_t *req) {
  xSemaphoreTake(cameraMutex, portMAX_DELAY);
  esp_err_t result = ESP_OK;
  if (cameraReady) {
    ++generation; // Existing streams cannot resume after a quick stop/start.
    result = esp_camera_deinit();
    if (result == ESP_OK) cameraReady = false;
    lastError = result;
  }
  xSemaphoreGive(cameraMutex);
  if (result != ESP_OK) return json(req, "{\"error\":\"camera_stop_failed\"}", "500 Internal Server Error");
  return json(req, "{\"status\":\"stopped\"}");
}

esp_err_t statusHandler(httpd_req_t *req) {
  xSemaphoreTake(cameraMutex, portMAX_DELAY);
  bool ready = cameraReady;
  esp_err_t error = lastError;
  xSemaphoreGive(cameraMutex);
  char body[240];
  snprintf(body, sizeof(body), "{\"mock\":false,\"sleeping\":%s,\"uptime\":%lu,\"width\":%d,\"height\":%d,\"fps\":%d,\"last_error\":%d}",
           ready ? "false" : "true", static_cast<unsigned long>(millis()/1000),
           psramFound() ? 640 : 320, psramFound() ? 480 : 240, targetFps, static_cast<int>(error));
  return json(req, body);
}

// Copy the JPEG while protected; return the driver buffer before any network IO.
// Stop can safely deinit the driver even when a consumer is slow or disconnected.
esp_err_t copyFrame(uint8_t **data, size_t *length, uint32_t expectedGeneration) {
  xSemaphoreTake(cameraMutex, portMAX_DELAY);
  if (!cameraReady || generation != expectedGeneration) {
    xSemaphoreGive(cameraMutex);
    return ESP_ERR_INVALID_STATE;
  }
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    xSemaphoreGive(cameraMutex);
    return ESP_FAIL;
  }
  *length = fb->len;
  *data = static_cast<uint8_t *>(heap_caps_malloc(*length, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!*data) *data = static_cast<uint8_t *>(malloc(*length));
  if (*data) memcpy(*data, fb->buf, *length);
  esp_camera_fb_return(fb);
  xSemaphoreGive(cameraMutex);
  return *data ? ESP_OK : ESP_ERR_NO_MEM;
}

bool session(uint32_t *value) {
  xSemaphoreTake(cameraMutex, portMAX_DELAY);
  *value = generation;
  bool ready = cameraReady;
  xSemaphoreGive(cameraMutex);
  return ready;
}

esp_err_t captureHandler(httpd_req_t *req) {
  uint32_t current;
  if (!session(&current)) return json(req, "{\"error\":\"camera_sleeping\"}", "503 Service Unavailable");
  uint8_t *data = nullptr;
  size_t length = 0;
  esp_err_t result = copyFrame(&data, &length, current);
  if (result != ESP_OK) return json(req, "{\"error\":\"capture_unavailable\"}", "503 Service Unavailable");
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  result = httpd_resp_send(req, reinterpret_cast<char *>(data), length);
  free(data);
  return result;
}

esp_err_t streamHandler(httpd_req_t *req) {
  uint32_t current;
  if (!session(&current)) return json(req, "{\"error\":\"camera_sleeping\"}", "503 Service Unavailable");
  httpd_resp_set_type(req, "multipart/x-mixed-replace; boundary=esp32cam-frame");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  while (true) {
    TickType_t started = xTaskGetTickCount();
    uint8_t *data = nullptr;
    size_t length = 0;
    esp_err_t result = copyFrame(&data, &length, current);
    if (result == ESP_ERR_INVALID_STATE) {
      httpd_resp_send_chunk(req, "--esp32cam-frame--\r\n", HTTPD_RESP_USE_STRLEN);
      return httpd_resp_send_chunk(req, nullptr, 0);
    }
    if (result != ESP_OK) return ESP_FAIL;
    char header[128];
    int count = snprintf(header, sizeof(header), "--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", boundary, static_cast<unsigned>(length));
    result = httpd_resp_send_chunk(req, header, count);
    if (result == ESP_OK) result = httpd_resp_send_chunk(req, reinterpret_cast<char *>(data), length);
    if (result == ESP_OK) result = httpd_resp_send_chunk(req, "\r\n", 2);
    free(data);
    if (result != ESP_OK) return result;
    TickType_t spent = xTaskGetTickCount() - started;
    TickType_t interval = pdMS_TO_TICKS(1000/targetFps);
    if (spent < interval) vTaskDelay(interval-spent);
  }
}

esp_err_t indexHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  return httpd_resp_send(req, R"HTML(<!doctype html><html lang="pt-BR"><meta charset="utf-8"><title>ESP32-CAM</title><h1>ESP32-CAM</h1><button onclick="fetch('/start').then(r=>{if(r.ok) document.querySelector('img').src='http://'+location.hostname+':81/stream?'+Date.now()})">Iniciar</button><button onclick="fetch('/stop')">Parar</button><p><a href="/capture">Captura</a> | <a href="/status">Status</a></p><img alt="Camera" style="max-width:100%"><script>document.querySelector('img').src='http://'+location.hostname+':81/stream';</script></html>)HTML", HTTPD_RESP_USE_STRLEN);
}

bool registerRoute(httpd_handle_t server, const char *path, esp_err_t (*handler)(httpd_req_t *)) {
  httpd_uri_t route = {};
  route.uri = path;
  route.method = HTTP_GET;
  route.handler = handler;
  return httpd_register_uri_handler(server, &route) == ESP_OK;
}

bool startServers() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  config.max_uri_handlers = 5;
  config.send_wait_timeout = 3;
  config.recv_wait_timeout = 3;
  if (httpd_start(&controlServer, &config) != ESP_OK) return false;
  bool ok = registerRoute(controlServer, "/", indexHandler) &&
            registerRoute(controlServer, "/status", statusHandler) &&
            registerRoute(controlServer, "/start", startHandler) &&
            registerRoute(controlServer, "/stop", stopHandler) &&
            registerRoute(controlServer, "/capture", captureHandler);
  config.server_port = 81;
  ++config.ctrl_port;
  config.max_uri_handlers = 1;
  if (ok && httpd_start(&videoServer, &config) == ESP_OK && registerRoute(videoServer, "/stream", streamHandler)) return true;
  if (videoServer) httpd_stop(videoServer);
  httpd_stop(controlServer);
  return false;
}
} // namespace

void setup() {
  Serial.begin(115200);
  cameraMutex = xSemaphoreCreateMutex();
  if (!cameraMutex) { Serial.println("Falha ao criar mutex"); return; }
  xSemaphoreTake(cameraMutex, portMAX_DELAY);
  esp_err_t result = startCameraLocked();
  xSemaphoreGive(cameraMutex);
  if (result != ESP_OK) Serial.printf("Camera indisponivel: 0x%x; use /start para tentar novamente\n", result);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  WiFi.setSleep(false);
  // HTTP servers start independently of DHCP; loop reports the assigned IP.
  if (!startServers()) Serial.println("Falha ao iniciar servidores HTTP; reinicie a placa");
}

void loop() {
  static bool connected = false;
  bool now = WiFi.status() == WL_CONNECTED;
  if (now && !connected) Serial.printf("Controle: http://%s/ | Stream: http://%s:81/stream\n", WiFi.localIP().toString().c_str(), WiFi.localIP().toString().c_str());
  connected = now;
  delay(1000);
}
