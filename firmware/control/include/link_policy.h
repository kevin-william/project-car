#pragma once

#include <cstdint>

namespace car {

// The hardware owner must apply each transition while traction is stopped.
class LinkPolicy {
 public:
  enum class Transition { none, start_reserve, use_primary };
  static constexpr uint32_t heartbeat_timeout_ms = 1000;
  static constexpr uint32_t recovery_window_ms = 600;

  explicit LinkPolicy(uint32_t now) : last_heartbeat_(now) {}

  void heartbeat(uint32_t now) {
    if (!seen_ || uint32_t(now - last_heartbeat_) >= heartbeat_timeout_ms) {
      recovery_start_ = now;
      recovered_ = false;
    }
    seen_ = true;
    last_heartbeat_ = now;
    recovered_ = uint32_t(now - recovery_start_) >= recovery_window_ms;
  }

  bool reserve() const { return reserve_; }

  Transition tick(uint32_t now, bool armed) {
    const bool expired = uint32_t(now - last_heartbeat_) >= heartbeat_timeout_ms;
    if (!reserve_ && expired) {
      reserve_ = true;
      seen_ = false;
      return Transition::start_reserve;  // Caller cuts traction before enabling Wi-Fi.
    }
    if (reserve_ && !armed && seen_ && recovered_ && !expired) {
      reserve_ = false;
      return Transition::use_primary;
    }
    return Transition::none;
  }

 private:
  uint32_t last_heartbeat_;
  uint32_t recovery_start_ = 0;
  bool seen_ = false;
  bool recovered_ = false;
  bool reserve_ = false;
};

}  // namespace car
