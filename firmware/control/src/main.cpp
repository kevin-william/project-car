// ESP32-WROOM-32 / Arduino-ESP32 3.3.5. GPIO ownership belongs to controlTask.
#include <Arduino.h>
#include <WiFi.h>
#include <atomic>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_random.h"
#include "bench_protocol.h"
#include "drive_config.h"
#include "gimbal_config.h"
#include "link_policy.h"
#if __has_include("reserve_wifi_config.h")
#include "reserve_wifi_config.h"
#else
constexpr char RESERVE_WIFI_SSID[] = "";
constexpr char RESERVE_WIFI_PASSWORD[] = "";
#endif

namespace {
constexpr int pan_pin = 18, tilt_pin = 19, ena_pin = 32, enb_pin = 33;
constexpr auto mode = LEDC_LOW_SPEED_MODE;
constexpr uint32_t notify_command = 1, notify_stop = 2;
enum Source : uint8_t { usb = 0, uart = 1, reserve_wifi = 2 };
struct Request { car::Command command; uint32_t id; uint32_t received; Source source; };
struct Response { Source source; uint32_t id; char body[1024]; };
QueueHandle_t requests, stops, responses;
TaskHandle_t controller_task;
car::Gimbal *gimbal;
car::Drive *drive;
car::LinkPolicy *link_policy;
std::atomic<bool> reserve_radio_requested{false};
std::atomic<bool> reserve_wifi_connected{false};
car::LineReader usb_input;
car::BoundedLineReader<256> uart_input;
car::BoundedLineReader<256> reserve_input;
WiFiServer reserve_server(82);
WiFiClient reserve_client;
bool servo_ready = false, motor_ready = false;
bool pan_attached = false, tilt_attached = false, left_attached = false, right_attached = false;
int left_direction = 0, right_direction = 0;
const char *servo_fault = "starting", *motor_fault = "starting";

void low(int pin) {
  gpio_set_level(static_cast<gpio_num_t>(pin), 0);
  gpio_set_direction(static_cast<gpio_num_t>(pin), GPIO_MODE_OUTPUT);
}
bool timer(ledc_timer_t id, unsigned frequency, ledc_timer_bit_t resolution) {
  ledc_timer_config_t config = {};
  config.speed_mode = mode; config.timer_num = id; config.freq_hz = frequency;
  config.duty_resolution = resolution; config.clk_cfg = LEDC_AUTO_CLK;
  return ledc_timer_config(&config) == ESP_OK;
}
bool attach(int pin, ledc_channel_t channel, ledc_timer_t timer_id, uint32_t value) {
  ledc_channel_config_t config = {};
  config.gpio_num = pin; config.speed_mode = mode; config.channel = channel;
  config.intr_type = LEDC_INTR_DISABLE; config.timer_sel = timer_id; config.duty = value;
  return ledc_channel_config(&config) == ESP_OK;
}
bool pwm(ledc_channel_t channel, uint32_t value) {
  return ledc_set_duty(mode, channel, value) == ESP_OK && ledc_update_duty(mode, channel) == ESP_OK;
}
uint32_t servoDuty(double pulse) { return uint32_t(std::lround(pulse * 65536.0 / 20000.0)); }
void servoOff(const char *reason) {
  if (pan_attached) ledc_stop(mode, LEDC_CHANNEL_2, 0);
  if (tilt_attached) ledc_stop(mode, LEDC_CHANNEL_3, 0);
  gpio_reset_pin(GPIO_NUM_18); low(pan_pin);
  gpio_reset_pin(GPIO_NUM_19); low(tilt_pin);
  servo_ready = false; servo_fault = reason;
}
void motorOff(const char *reason) {
  if (left_attached) ledc_stop(mode, LEDC_CHANNEL_0, 0);
  if (right_attached) ledc_stop(mode, LEDC_CHANNEL_1, 0);
  // A latched hardware error disconnects LEDC completely, holding enables low.
  gpio_reset_pin(GPIO_NUM_32); low(ena_pin);
  gpio_reset_pin(GPIO_NUM_33); low(enb_pin);
  motor_ready = false; motor_fault = reason; drive->stop(reason);
}
void initializePwm() {
  if (!gimbal->valid()) servo_fault = "invalid_calibration";
  else if (!SERVOS_ENABLED) servo_fault = "servos_disabled";
  else if (!timer(LEDC_TIMER_1, 50, LEDC_TIMER_16_BIT)) servo_fault = "pwm_init_failed";
  else {
    pan_attached = attach(pan_pin, LEDC_CHANNEL_2, LEDC_TIMER_1, servoDuty(gimbal->panPulse()));
    if (pan_attached) tilt_attached = attach(tilt_pin, LEDC_CHANNEL_3, LEDC_TIMER_1, servoDuty(gimbal->tiltPulse()));
    if (pan_attached && tilt_attached) { servo_ready = true; servo_fault = "none"; }
    else servoOff("pwm_init_failed");
  }
  if (!drive->valid()) motor_fault = "invalid_drive_config";
  else if (!TRACTION_ENABLED) motor_fault = "traction_disabled";
  else if (!timer(LEDC_TIMER_0, 20000, LEDC_TIMER_10_BIT)) motor_fault = "pwm_init_failed";
  else {
    left_attached = attach(ena_pin, LEDC_CHANNEL_0, LEDC_TIMER_0, 0);
    if (left_attached) right_attached = attach(enb_pin, LEDC_CHANNEL_1, LEDC_TIMER_0, 0);
    if (left_attached && right_attached) { motor_ready = true; motor_fault = "none"; }
    else motorOff("pwm_init_failed");
  }
}
void cutTraction() {
  bool ok = true;
  if (left_attached && motor_ready) ok = ledc_stop(mode, LEDC_CHANNEL_0, 0) == ESP_OK;
  if (right_attached && motor_ready) ok = (ledc_stop(mode, LEDC_CHANNEL_1, 0) == ESP_OK) && ok;
  for (int pin : {25, 26, 27, 14}) low(pin);
  left_direction = right_direction = 0;
  if (!ok) motorOff("pwm_write_failed");
}
bool writeMotor(ledc_channel_t channel, int first, int second, double output, int &direction) {
  const int next_direction = (output > 0) - (output < 0);
  if (next_direction != direction) {
    // Force the enable low before changing direction. Duty updates alone
    // take effect on a PWM cycle boundary.
    if (ledc_stop(mode, channel, 0) != ESP_OK) return false;
    if (gpio_set_level(static_cast<gpio_num_t>(first), next_direction > 0) != ESP_OK ||
        gpio_set_level(static_cast<gpio_num_t>(second), next_direction < 0) != ESP_OK) return false;
    direction = next_direction;
  }
  return pwm(channel, uint32_t(std::floor(std::abs(output) * 1023.0)));
}
void applyTraction() {
  if (!motor_ready) return;
  if (!drive->armed()) { cutTraction(); return; }
  if (!writeMotor(LEDC_CHANNEL_0, 25, 26, drive->leftPhysical(), left_direction) ||
      !writeMotor(LEDC_CHANNEL_1, 27, 14, drive->rightPhysical(), right_direction)) motorOff("pwm_write_failed");
}
void reply(const Request &request, const char *error = nullptr) {
  Response response = {}; response.source = request.source; response.id = request.id;
  if (error) std::snprintf(response.body, sizeof(response.body), "{\"error\":\"%s\"}", error);
  else std::snprintf(response.body, sizeof(response.body),
      "{\"ok\":true,\"session_id\":\"%016llx\",\"seq\":%lu}",
      static_cast<unsigned long long>(drive->session()), static_cast<unsigned long>(drive->sequence()));
  xQueueSend(responses, &response, 0);  // Never block the control task on a client.
}
void status(const Request &request) {
  Response response = {}; response.source = request.source; response.id = request.id;
  const auto &pan = gimbal->pan(); const auto &tilt = gimbal->tilt();
  const uint32_t now = millis();
  std::snprintf(response.body, sizeof(response.body),
      "{\"firmware\":\"control-v2\",\"wifi_connected\":%s,\"armed\":%s,"
      "\"session_id\":\"%016llx\",\"seq\":%lu,\"owner\":\"%s\",\"reserve_requested\":%s,"
      "\"stop_reason\":\"%s\",\"timeout_ms\":300,\"control_cycle_ms\":10,"
      "\"traction_ready\":%s,\"motor_fault\":\"%s\",\"left\":%.6f,\"right\":%.6f,"
      "\"left_target\":%.6f,\"right_target\":%.6f,\"pwm_enabled\":%s,\"servo_fault\":\"%s\","
      "\"calibration_valid\":%s,\"pan\":{\"target_deg\":%.3f,\"commanded_deg\":%.3f,"
      "\"pulse_us\":%.1f,\"settled_estimated\":%s},\"tilt\":{\"target_deg\":%.3f,"
      "\"commanded_deg\":%.3f,\"pulse_us\":%.1f,\"settled_estimated\":%s}}",
      reserve_wifi_connected.load() ? "true" : "false",
      drive->armed() ? "true" : "false", static_cast<unsigned long long>(drive->session()),
      static_cast<unsigned long>(drive->sequence()),
      drive->armed() ? (drive->owner() == uart ? "uart" : drive->owner() == reserve_wifi ? "wifi" : "usb") : "none",
      link_policy->reserve() ? "true" : "false",
      drive->stopReason(), motor_ready ? "true" : "false", motor_fault,
      drive->leftPhysical(), drive->rightPhysical(), drive->leftTarget(), drive->rightTarget(),
      servo_ready ? "true" : "false", servo_fault, gimbal->valid() ? "true" : "false",
      pan.target_deg, pan.commanded_deg, servo_ready ? gimbal->panPulse() : 0,
      servo_ready && gimbal->panSettled(now) ? "true" : "false", tilt.target_deg, tilt.commanded_deg,
      servo_ready ? gimbal->tiltPulse() : 0, servo_ready && gimbal->tiltSettled(now) ? "true" : "false");
  xQueueSend(responses, &response, 0);
}
void execute(const Request &request) {
  const auto &cmd = request.command;
  const uint32_t now = millis();
  if (drive->expire(now)) cutTraction();
  if (uint32_t(now - request.received) > 100) { reply(request, "stale_request"); return; }
  if (cmd.kind == car::CommandKind::status) { status(request); return; }
  if (cmd.kind == car::CommandKind::heartbeat) {
    if (request.source != uart) { reply(request, "wrong_source"); return; }
    link_policy->heartbeat(now);
    reply(request);
    return;
  }
  const bool reserve = reserve_radio_requested.load();
  if ((request.source == uart && reserve) ||
      (request.source == reserve_wifi && (!reserve || !reserve_wifi_connected.load()))) {
    reply(request, "inactive_link");
    return;
  }
  if (cmd.kind == car::CommandKind::gimbal || cmd.kind == car::CommandKind::center) {
    if (!servo_ready) reply(request, servo_fault);
    else if (!gimbal->target(cmd.pan, cmd.tilt, now)) reply(request, "out_of_range");
    else status(request);
    return;
  }
  if (!motor_ready) { reply(request, motor_fault); return; }
  car::DriveResult result = car::DriveResult::invalid;
  if (cmd.kind == car::CommandKind::arm) {
    uint64_t session;
    do { session = (uint64_t(esp_random()) << 32) | esp_random(); } while (!session);
    result = drive->arm(session, request.source, now);
  } else if (cmd.kind == car::CommandKind::drive) {
    result = drive->command(cmd.session, request.source, cmd.sequence, cmd.linear, cmd.turn, now);
  }
  applyTraction();
  reply(request, result == car::DriveResult::ok ? nullptr : car::resultName(result));
}
void controlTask(void *) {
  for (;;) {
    uint32_t bits = 0;
    xTaskNotifyWait(0, UINT32_MAX, &bits, pdMS_TO_TICKS(car::Drive::cycle_ms));
    Request request;
    if (bits & notify_stop) {
      drive->stop(); cutTraction();
      // No pending ARM/DRIVE from before STOP can survive into a new session.
      while (xQueueReceive(requests, &request, 0) == pdTRUE) reply(request, "cancelled_by_stop");
      while (xQueueReceive(stops, &request, 0) == pdTRUE) reply(request);
    }
    drive->tick(millis()); applyTraction();
    const auto transition = link_policy->tick(millis(), drive->armed());
    if (RESERVE_WIFI_SSID[0] && transition == car::LinkPolicy::Transition::start_reserve) {
      if (drive->armed() && drive->owner() == uart) {
        drive->stop("primary_link_lost");
        cutTraction();
      }
      reserve_radio_requested.store(true);
    } else if (transition == car::LinkPolicy::Transition::use_primary) {
      reserve_radio_requested.store(false);
    }
    for (unsigned budget = 0; budget < 8 && xQueueReceive(requests, &request, 0) == pdTRUE; ++budget) execute(request);
    if (servo_ready && gimbal->tick(millis()) &&
        (!pwm(LEDC_CHANNEL_2, servoDuty(gimbal->panPulse())) || !pwm(LEDC_CHANNEL_3, servoDuty(gimbal->tiltPulse()))))
      servoOff("pwm_write_failed");
  }
}
void accept(char *line, Source source) {
  uint32_t id = 0; const char *payload = line;
  if (source != usb && !car::decodeFrame(line, id, payload)) return;
  Request request = {}; request.source = source; request.id = id; request.received = millis();
  request.command = car::parseCommand(payload);
  if (request.command.kind == car::CommandKind::invalid) { reply(request, "invalid_command"); return; }
  if (request.command.kind == car::CommandKind::stop) {
    const bool queued = xQueueSend(stops, &request, 0) == pdTRUE;
    xTaskNotify(controller_task, notify_stop, eSetBits);  // STOP still cuts if its ACK queue is full.
    if (!queued) reply(request, "busy");
  } else {
    if (xQueueSend(requests, &request, 0) == pdTRUE) xTaskNotify(controller_task, notify_command, eSetBits);
    else reply(request, "busy");
  }
}
}  // namespace
void setup() {
  for (int pin : {32, 33, 25, 26, 27, 14, 18, 19}) low(pin);
  Serial.begin(115200); Serial2.begin(115200, SERIAL_8N1, 16, 17);
  WiFi.mode(WIFI_OFF);
  static car::Gimbal gimbal_state(PAN_CONFIG, TILT_CONFIG, millis());
  static car::Drive drive_state(DRIVE_CONFIG, millis());
  static car::LinkPolicy link_state(millis());
  link_policy = &link_state;
  gimbal = &gimbal_state; drive = &drive_state;
  requests = xQueueCreate(8, sizeof(Request)); stops = xQueueCreate(4, sizeof(Request));
  responses = xQueueCreate(12, sizeof(Response));
  if (!requests || !stops || !responses) { Serial.println("{\"error\":\"queue_init_failed\"}"); return; }
  initializePwm();
  if (xTaskCreatePinnedToCore(controlTask, "car-control", 8192, nullptr, 4, &controller_task, 1) != pdPASS) {
    servoOff("task_init_failed"); motorOff("task_init_failed");
    Serial.println("{\"error\":\"task_init_failed\"}"); controller_task = nullptr; return;
  }
  char initial[] = "status"; accept(initial, usb);
}
void loop() {
  if (!controller_task) { delay(100); return; }
  static bool radio_on = false;
  static bool server_running = false;
  const bool requested = reserve_radio_requested.load();
  if (requested != radio_on) {
    radio_on = requested;
    if (radio_on) {
      WiFi.mode(WIFI_STA);
      WiFi.setAutoReconnect(true);
      WiFi.begin(RESERVE_WIFI_SSID, RESERVE_WIFI_PASSWORD);
    } else {
      reserve_client.stop();
      reserve_server.end();
      server_running = false;
      WiFi.mode(WIFI_OFF);
    }
  }
  reserve_wifi_connected.store(radio_on && WiFi.status() == WL_CONNECTED);
  if (reserve_wifi_connected.load()) {
    if (!server_running) { reserve_server.begin(); server_running = true; }
    if (!reserve_client.connected() && !reserve_client.available()) {
      reserve_client.stop();
      reserve_client = reserve_server.accept();
      reserve_input = {};
    }
    for (unsigned budget = 0; budget < 128 && reserve_client.available(); ++budget) {
      if (reserve_input.feed(char(reserve_client.read())) == decltype(reserve_input)::Event::ready)
        accept(reserve_input.line(), reserve_wifi);
    }
  }
  for (unsigned budget = 0; budget < 128 && Serial2.available(); ++budget) {
    if (uart_input.feed(char(Serial2.read())) == decltype(uart_input)::Event::ready) accept(uart_input.line(), uart);
  }
  for (unsigned budget = 0; budget < 64 && Serial.available(); ++budget) {
    const auto event = usb_input.feed(char(Serial.read()));
    if (event == car::LineReader::Event::ready) accept(usb_input.line(), usb);
    else if (event == car::LineReader::Event::rejected) Serial.println("{\"error\":\"invalid_line\"}");
  }
  Response response;
  // All potentially blocking serial I/O is outside the GPIO/timeout owner task.
  for (unsigned budget = 0; budget < 4 && xQueueReceive(responses, &response, 0) == pdTRUE; ++budget) {
    if (response.source == usb) Serial.println(response.body);
    else {
      char frame[1100];
      if (car::encodeFrame(frame, sizeof(frame), response.id, response.body)) {
        if (response.source == uart) Serial2.print(frame);
        else if (reserve_client.connected() && reserve_client.availableForWrite() >= int(strlen(frame)))
          reserve_client.print(frame);
      }
    }
  }
  delay(1);
}
