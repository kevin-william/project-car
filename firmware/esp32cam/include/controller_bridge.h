#pragma once
#include <Arduino.h>
#include "cJSON.h"
#include "control_protocol.h"
#include "esp_http_server.h"

namespace controller_bridge {
SemaphoreHandle_t lock = nullptr;
uint32_t sequence = 0;

esp_err_t send(httpd_req_t *request, const char *body, const char *status = "200 OK") {
  httpd_resp_set_status(request, status);
  httpd_resp_set_type(request, "application/json");
  httpd_resp_set_hdr(request, "Cache-Control", "no-store");
  return httpd_resp_send(request, body, HTTPD_RESP_USE_STRLEN);
}
bool jsonNumber(cJSON *root, const char *name, double &out) {
  const auto item = cJSON_GetObjectItemCaseSensitive(root, name);
  if (!cJSON_IsNumber(item) || !std::isfinite(item->valuedouble)) return false;
  out = item->valuedouble; return true;
}
bool uniqueKeys(cJSON *root) {
  for (auto item = root->child; item; item = item->next)
    for (auto other = item->next; other; other = other->next)
      if (!std::strcmp(item->string, other->string)) return false;
  return true;
}
esp_err_t forward(httpd_req_t *request, const char *command) {
  if (!lock || xSemaphoreTake(lock, pdMS_TO_TICKS(30)) != pdTRUE)
    return send(request, "{\"error\":\"bridge_busy\"}", "503 Service Unavailable");
  while (Serial2.available()) Serial2.read();
  if (++sequence == 0) ++sequence;
  const uint32_t id = sequence;
  char frame[256];
  car::encodeFrame(frame, sizeof(frame), id, command);
  Serial2.print(frame);
  car::BoundedLineReader<1100> reader;
  char response[1024] = {};
  const uint32_t start = millis();
  bool received = false;
  while (uint32_t(millis() - start) < 180 && !received) {
    for (unsigned budget = 0; budget < 256 && Serial2.available(); ++budget) {
      if (reader.feed(char(Serial2.read())) != decltype(reader)::Event::ready) continue;
      uint32_t received_id; const char *payload;
      if (car::decodeFrame(reader.line(), received_id, payload) && received_id == id &&
          std::strlen(payload) < sizeof(response)) {
        std::strcpy(response, payload); received = true; break;
      }
    }
    if (!received) delay(1);
  }
  xSemaphoreGive(lock);
  if (!received) return send(request, "{\"error\":\"controller_timeout\"}", "504 Gateway Timeout");
  cJSON *json = cJSON_Parse(response);
  if (!cJSON_IsObject(json)) {
    cJSON_Delete(json); return send(request, "{\"error\":\"invalid_controller_response\"}", "502 Bad Gateway");
  }
  const auto error = cJSON_GetObjectItemCaseSensitive(json, "error");
  const bool failed = error != nullptr;
  cJSON_Delete(json);
  return send(request, response, failed ? "409 Conflict" : "200 OK");
}
esp_err_t status(httpd_req_t *request) { return forward(request, "status"); }
esp_err_t action(httpd_req_t *request) {
  if (request->content_len > 256) return send(request, "{\"error\":\"body_too_large\"}", "413 Payload Too Large");
  char body[257] = {}; unsigned used = 0;
  while (used < request->content_len) {
    const int count = httpd_req_recv(request, body + used, request->content_len - used);
    if (count <= 0) return send(request, "{\"error\":\"body_incomplete\"}", "400 Bad Request");
    used += unsigned(count);
  }
  const char *end = nullptr;
  cJSON *root = cJSON_ParseWithOpts(used ? body : "{}", &end, true);
  if (!cJSON_IsObject(root) || (used && end != body + used) || !uniqueKeys(root)) {
    cJSON_Delete(root); return send(request, "{\"error\":\"invalid_json\"}", "400 Bad Request");
  }
  char command[192] = {};
  bool valid = false;
  const unsigned fields = cJSON_GetArraySize(root);
  if ((!std::strcmp(request->uri, "/arm") || !std::strcmp(request->uri, "/stop") ||
       !std::strcmp(request->uri, "/heartbeat")) && fields == 0) {
    std::strcpy(command, request->uri + 1); valid = true;
  } else if (!std::strcmp(request->uri, "/gimbal") && fields == 2) {
    double pan, tilt;
    if (jsonNumber(root, "pan_deg", pan) && jsonNumber(root, "tilt_deg", tilt) &&
        std::abs(pan) <= 180 && std::abs(tilt) <= 180) {
      std::snprintf(command, sizeof(command), "gimbal %.17g %.17g", pan, tilt); valid = true;
    }
  } else if (!std::strcmp(request->uri, "/drive") && fields == 4) {
    double seq, linear, turn;
    const auto session = cJSON_GetObjectItemCaseSensitive(root, "session_id");
    uint64_t value;
    if (cJSON_IsString(session) && std::strlen(session->valuestring) == 16 &&
        car::hexWord(session->valuestring, 16, value) && value != 0 &&
        jsonNumber(root, "seq", seq) && seq >= 1 && seq <= UINT32_MAX && std::floor(seq) == seq &&
        jsonNumber(root, "linear", linear) && std::abs(linear) <= 1 &&
        jsonNumber(root, "turn", turn) && std::abs(turn) <= 1) {
      std::snprintf(command, sizeof(command), "drive %s %lu %.17g %.17g", session->valuestring,
                    static_cast<unsigned long>(seq), linear, turn); valid = true;
    }
  }
  cJSON_Delete(root);
  if (!valid) return send(request, "{\"error\":\"invalid_fields\"}", "400 Bad Request");
  // Never renew or retry an old DRIVE here. Only the Raspberry originates renewals.
  return forward(request, command);
}
bool start() {
  sequence = esp_random();  // Distinguish late ACKs across camera restarts.
  lock = xSemaphoreCreateMutex();
  if (!lock) return false;
  Serial2.setRxBufferSize(1536);
  Serial2.begin(115200, SERIAL_8N1, 14, 13);  // Camera RX14 / TX13; no microSD.
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 82; config.ctrl_port += 2; config.stack_size = 8192;
  config.recv_wait_timeout = 1; config.send_wait_timeout = 1;
  httpd_handle_t server = nullptr;
  if (httpd_start(&server, &config) != ESP_OK) return false;
  for (const char *path : {"/arm", "/drive", "/gimbal", "/stop", "/status", "/heartbeat"}) {
    httpd_uri_t uri = {}; uri.uri = path;
    uri.method = !std::strcmp(path, "/status") ? HTTP_GET : HTTP_POST;
    uri.handler = uri.method == HTTP_GET ? status : action;
    if (httpd_register_uri_handler(server, &uri) != ESP_OK) return false;
  }
  return true;
}
}  // namespace controller_bridge
