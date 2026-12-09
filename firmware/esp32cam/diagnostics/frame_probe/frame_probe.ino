#include <Arduino.h>
#include <WiFi.h>
#include "driver/pulse_cnt.h"
#include "esp_camera.h"
#include "esp_log.h"

camera_config_t configuration(uint32_t clock, bool psram) {
  camera_config_t c = {};
  c.pin_pwdn = 32; c.pin_reset = -1; c.pin_xclk = 0;
  c.pin_sccb_sda = 26; c.pin_sccb_scl = 27;
  c.pin_d0 = 5; c.pin_d1 = 18; c.pin_d2 = 19; c.pin_d3 = 21;
  c.pin_d4 = 36; c.pin_d5 = 39; c.pin_d6 = 34; c.pin_d7 = 35;
  c.pin_vsync = 25; c.pin_href = 23; c.pin_pclk = 22;
  c.xclk_freq_hz = clock; c.ledc_timer = LEDC_TIMER_0; c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_JPEG; c.frame_size = FRAMESIZE_QVGA;
  c.jpeg_quality = 15; c.fb_count = 1;
  c.fb_location = psram ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  return c;
}

int countEdges(int pin, unsigned duration, bool loopback = false) {
  pcnt_unit_handle_t unit = nullptr;
  pcnt_channel_handle_t channel = nullptr;
  pcnt_unit_config_t uc = {};
  uc.high_limit = 30000;
  uc.low_limit = -30000;
  if (pcnt_new_unit(&uc, &unit) != ESP_OK) return -1;
  pcnt_chan_config_t cc = {};
  cc.edge_gpio_num = pin;
  cc.level_gpio_num = -1;
  cc.flags.io_loop_back = loopback;
  int count = -1;
  if (pcnt_new_channel(unit, &cc, &channel) == ESP_OK) {
    if (pcnt_channel_set_edge_action(channel, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                     PCNT_CHANNEL_EDGE_ACTION_HOLD) == ESP_OK &&
        pcnt_unit_enable(unit) == ESP_OK) {
      if (pcnt_unit_start(unit) == ESP_OK) {
        delay(duration);
        pcnt_unit_stop(unit);
        pcnt_unit_get_count(unit, &count);
      }
      pcnt_unit_disable(unit);
    }
    pcnt_del_channel(channel);
  }
  pcnt_del_unit(unit);
  return count;
}

void probe(uint32_t clock, bool psram) {
  pinMode(32, OUTPUT);
  digitalWrite(32, HIGH);
  delay(150);
  digitalWrite(32, LOW);
  delay(150);
  auto c = configuration(clock, psram);
  esp_err_t error = esp_camera_init(&c);
  Serial.printf("INIT clock=%lu psram=%d result=%s heap=%lu\n",
                (unsigned long)clock, psram, esp_err_to_name(error), (unsigned long)ESP.getFreeHeap());
  if (error != ESP_OK) return;
  auto *sensor = esp_camera_sensor_get();
  if (sensor) Serial.printf("SENSOR pid=0x%x ver=0x%x\n", sensor->id.PID, sensor->id.VER);
  for (unsigned i = 0; i < 2; ++i) {
    uint32_t start = millis();
    auto *frame = esp_camera_fb_get();
    bool jpeg = frame && frame->len >= 4 && frame->buf[0] == 0xff && frame->buf[1] == 0xd8 &&
                frame->buf[frame->len - 2] == 0xff && frame->buf[frame->len - 1] == 0xd9;
    Serial.printf("FRAME attempt=%u ms=%lu bytes=%u jpeg=%d\n",
                  i + 1, (unsigned long)(millis() - start), frame ? unsigned(frame->len) : 0, jpeg);
    if (frame) esp_camera_fb_return(frame);
  }
  // Sample signals only after the frame test. PCLK count wraps at 30000.
  const int vsync = countEdges(25, 500);
  const int href = countEdges(23, 200);
  const int pclk = countEdges(22, 17);
  const int pclk_again = countEdges(22, 23);
  const int xclk = countEdges(0, 13, true);
  Serial.printf("EDGES vsync_500ms=%d href_200ms=%d pclk_17ms_mod30000=%d pclk_23ms_mod30000=%d xclk_13ms_mod30000=%d\n",
                vsync, href, pclk, pclk_again, xclk);
  esp_camera_deinit();
}

void setup() {
  Serial.begin(115200);
  delay(1600);
  WiFi.mode(WIFI_OFF);
  esp_log_level_set("camera", ESP_LOG_VERBOSE);
  esp_log_level_set("cam_hal", ESP_LOG_VERBOSE);
  esp_log_level_set("sccb", ESP_LOG_VERBOSE);
  Serial.printf("FRAME_PROBE_BEGIN psram_bytes=%lu\n", (unsigned long)ESP.getPsramSize());
  for (uint32_t clock : {20000000U, 16000000U, 10000000U}) probe(clock, false);
  if (psramFound()) probe(20000000U, true);
  Serial.println("FRAME_PROBE_END");
}

void loop() { delay(1000); }
