#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace car {
struct DriveConfig { double max_duty; double ramp_per_s; bool invert_left; bool invert_right; };
enum class DriveResult { ok, disabled, already_armed, expired, wrong_session, wrong_source, bad_sequence, invalid };
inline const char *resultName(DriveResult value) {
  switch (value) {
    case DriveResult::ok: return "ok";
    case DriveResult::disabled: return "traction_disabled";
    case DriveResult::already_armed: return "already_armed";
    case DriveResult::expired: return "session_expired";
    case DriveResult::wrong_session: return "wrong_session";
    case DriveResult::wrong_source: return "wrong_source";
    case DriveResult::bad_sequence: return "bad_sequence";
    default: return "invalid_command";
  }
}
class Drive {
 public:
  static constexpr uint32_t cycle_ms = 10, timeout_ms = 300;
  explicit Drive(DriveConfig config, uint32_t now)
      : config_(config), last_tick_(now), valid_(std::isfinite(config.max_duty) &&
        config.max_duty > 0 && config.max_duty <= 0.5 &&
        std::isfinite(config.ramp_per_s) && config.ramp_per_s > 0 && config.ramp_per_s <= 10) {}
  bool valid() const { return valid_; }
  bool armed() const { return session_ != 0; }
  uint64_t session() const { return session_; }
  uint32_t sequence() const { return sequence_; }
  uint8_t owner() const { return owner_; }
  const char *stopReason() const { return stop_reason_; }
  double left() const { return left_; }
  double right() const { return right_; }
  double leftTarget() const { return left_target_; }
  double rightTarget() const { return right_target_; }
  double leftPhysical() const { return config_.invert_left ? -left_ : left_; }
  double rightPhysical() const { return config_.invert_right ? -right_ : right_; }
  DriveResult arm(uint64_t fresh_session, uint8_t source, uint32_t now) {
    expire(now);
    if (!valid_ || !fresh_session || fresh_session == last_session_) return DriveResult::disabled;
    if (armed()) return DriveResult::already_armed;
    session_ = last_session_ = fresh_session; owner_ = source; sequence_ = 0;
    last_valid_ = last_tick_ = now;
    left_ = right_ = left_target_ = right_target_ = 0;
    return DriveResult::ok;
  }
  DriveResult command(uint64_t session, uint8_t source, uint32_t seq, double linear, double turn, uint32_t now) {
    if (expire(now)) return DriveResult::expired;
    if (!armed() || session != session_) return DriveResult::wrong_session;
    if (source != owner_) return DriveResult::wrong_source;
    if (seq <= sequence_) return DriveResult::bad_sequence;
    if (!std::isfinite(linear) || !std::isfinite(turn) || std::abs(linear) > 1 || std::abs(turn) > 1) return DriveResult::invalid;
    double l = linear - turn, r = linear + turn;
    const double scale = std::max(1.0, std::max(std::abs(l), std::abs(r)));
    left_target_ = l / scale * config_.max_duty; right_target_ = r / scale * config_.max_duty;
    sequence_ = seq; last_valid_ = now;
    return DriveResult::ok;
  }
  void stop(const char *reason = "stop") {
    session_ = 0; left_ = right_ = left_target_ = right_target_ = 0; stop_reason_ = reason;
  }
  bool expire(uint32_t now) {
    if (armed() && uint32_t(now - last_valid_) >= timeout_ms) { stop("timeout"); return true; }
    return false;
  }
  void tick(uint32_t now) {
    expire(now);
    if (uint32_t(now - last_tick_) < cycle_ms) return;
    last_tick_ = now;
    const double step = config_.ramp_per_s * cycle_ms / 1000.0;
    advance(left_, left_target_, step); advance(right_, right_target_, step);
  }
 private:
  DriveConfig config_;
  uint32_t last_tick_, last_valid_ = 0, sequence_ = 0;
  uint64_t session_ = 0, last_session_ = 0;
  uint8_t owner_ = 0;
  bool valid_;
  double left_ = 0, right_ = 0, left_target_ = 0, right_target_ = 0;
  const char *stop_reason_ = "boot";
  static void advance(double &value, double target, double step) {
    if (value * target < 0) target = 0;  // One full update at zero before reversal.
    if (std::abs(target - value) <= step) value = target;
    else value += std::copysign(step, target - value);
  }
};
}  // namespace car
