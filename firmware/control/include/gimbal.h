#pragma once

#include <cmath>
#include <cstdint>

namespace car {

struct AxisConfig {
  double min_deg;
  double max_deg;
  double min_us;     // Pulse at min_deg; may exceed max_us on a reversed axis.
  double center_us;
  double max_us;     // Pulse at max_deg.
  double speed_deg_s;
  uint32_t settle_ms;
};

inline bool validAxis(const AxisConfig &c) {
  return std::isfinite(c.min_deg) && std::isfinite(c.max_deg) &&
         std::isfinite(c.min_us) && std::isfinite(c.center_us) &&
         std::isfinite(c.max_us) && std::isfinite(c.speed_deg_s) &&
         c.min_deg >= -180 && c.min_deg < 0 && c.max_deg > 0 && c.max_deg <= 180 &&
         c.speed_deg_s > 0 && c.speed_deg_s <= 360 &&
         c.settle_ms < 0x80000000U &&
         c.min_us >= 500 && c.min_us <= 2500 &&
         c.center_us >= 500 && c.center_us <= 2500 &&
         c.max_us >= 500 && c.max_us <= 2500 &&
         ((c.min_us < c.center_us && c.center_us < c.max_us) ||
          (c.min_us > c.center_us && c.center_us > c.max_us));
}

struct AxisState {
  double target_deg = 0;
  double commanded_deg = 0;
  uint32_t arrived_ms = 0;
};

class Gimbal {
 public:
  static constexpr uint32_t cycle_ms = 20;

  Gimbal(AxisConfig pan, AxisConfig tilt, uint32_t now)
      : pan_config_(pan), tilt_config_(tilt), last_tick_(now),
        valid_(validAxis(pan) && validAxis(tilt)) {
    pan_.arrived_ms = tilt_.arrived_ms = now;
  }

  bool valid() const { return valid_; }
  const AxisState &pan() const { return pan_; }
  const AxisState &tilt() const { return tilt_; }

  // Validate the complete command before changing either target.
  bool target(double pan, double tilt, uint32_t now) {
    if (!valid_ || !inRange(pan, pan_config_) || !inRange(tilt, tilt_config_)) return false;
    setTarget(pan_, pan, now);
    setTarget(tilt_, tilt, now);
    return true;
  }

  bool tick(uint32_t now) {
    if (!valid_ || uint32_t(now - last_tick_) < cycle_ms) return false;
    // Never catch up with a large jump after a blocked task or a clock gap.
    last_tick_ = now;
    advance(pan_, pan_config_, now);
    advance(tilt_, tilt_config_, now);
    return true;
  }

  bool panSettled(uint32_t now) const { return settled(pan_, pan_config_, now); }
  bool tiltSettled(uint32_t now) const { return settled(tilt_, tilt_config_, now); }
  double panPulse() const { return pulse(pan_, pan_config_); }
  double tiltPulse() const { return pulse(tilt_, tilt_config_); }

 private:
  AxisConfig pan_config_, tilt_config_;
  AxisState pan_, tilt_;
  uint32_t last_tick_;
  bool valid_;

  static bool inRange(double value, const AxisConfig &c) {
    return std::isfinite(value) && value >= c.min_deg && value <= c.max_deg;
  }
  static void setTarget(AxisState &s, double value, uint32_t now) {
    if (s.target_deg != value) {
      s.target_deg = value;
      s.arrived_ms = now;
    }
  }
  static void advance(AxisState &s, const AxisConfig &c, uint32_t now) {
    const double remaining = s.target_deg - s.commanded_deg;
    if (remaining == 0) return;
    const double step = c.speed_deg_s * (cycle_ms / 1000.0);
    if (std::abs(remaining) <= step) {
      s.commanded_deg = s.target_deg;
      s.arrived_ms = now;
    } else {
      s.commanded_deg += std::copysign(step, remaining);
    }
  }
  bool settled(const AxisState &s, const AxisConfig &c, uint32_t now) const {
    return valid_ && s.commanded_deg == s.target_deg &&
           uint32_t(now - s.arrived_ms) >= c.settle_ms;
  }
  double pulse(const AxisState &s, const AxisConfig &c) const {
    if (!valid_) return 0;
    const double angle = s.commanded_deg;
    return angle < 0
        ? c.center_us + (angle / c.min_deg) * (c.min_us - c.center_us)
        : c.center_us + (angle / c.max_deg) * (c.max_us - c.center_us);
  }
};

}  // namespace car
