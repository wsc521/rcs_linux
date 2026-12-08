#pragma once

#include <cstdint>

#include "core/types.hpp"

namespace rcs {

struct WatchdogConfig {
  uint64_t stream_timeout_ns = 20'000'000ULL;     // 20 ms tight closed-loop stream timeout
  uint64_t override_timeout_ns = 50'000'000ULL;   // 50 ms override mode timeout
  uint64_t heartbeat_timeout_ns = 500'000'000ULL; // 500 ms general RPC heartbeat timeout
};

enum class WatchdogStatus : uint8_t {
  Ok = 0,
  StreamTimeout = 1,
  OverrideTimeout = 2,
  HeartbeatTimeout = 3,
};

class GradedWatchdog {
 public:
  explicit GradedWatchdog(WatchdogConfig config = {}) noexcept : config_(config) {}

  void set_config(WatchdogConfig config) noexcept { config_ = config; }

  // [RT]
  void feed_heartbeat(uint64_t now_ns) noexcept {
    last_heartbeat_ns_ = now_ns;
    heartbeat_armed_ = true;
  }

  // [RT]
  void feed_stream(uint64_t now_ns) noexcept {
    last_stream_ns_ = now_ns;
    stream_armed_ = true;
  }

  // [RT]
  void disarm() noexcept {
    heartbeat_armed_ = false;
    stream_armed_ = false;
  }

  // [RT]
  void disarm_stream() noexcept { stream_armed_ = false; }

  // [RT] Evaluate graded timeout tiers based on current operating state and mode.
  WatchdogStatus check(uint64_t now_ns, ArmState state, MotionMode mode) const noexcept {
    const bool is_active_motion = (state == ArmState::Moving);
    const bool is_enabled =
        (state == ArmState::EnableWait || state == ArmState::Idle || state == ArmState::Moving ||
         state == ArmState::Paused);

    if (is_active_motion &&
        (mode == MotionMode::Streaming || mode == MotionMode::RingBuffer)) {
      if (!stream_armed_ || elapsed_ns(now_ns, last_stream_ns_) > config_.stream_timeout_ns) {
        return WatchdogStatus::StreamTimeout;
      }
    }

    if (is_active_motion && mode == MotionMode::Override) {
      if (!stream_armed_ || elapsed_ns(now_ns, last_stream_ns_) > config_.override_timeout_ns) {
        return WatchdogStatus::OverrideTimeout;
      }
    }

    if (is_enabled && heartbeat_armed_) {
      if (elapsed_ns(now_ns, last_heartbeat_ns_) > config_.heartbeat_timeout_ns) {
        return WatchdogStatus::HeartbeatTimeout;
      }
    }

    return WatchdogStatus::Ok;
  }

 private:
  static constexpr uint64_t elapsed_ns(uint64_t now_ns, uint64_t prev_ns) noexcept {
    return (now_ns >= prev_ns) ? (now_ns - prev_ns) : 0ULL;
  }

  WatchdogConfig config_{};
  uint64_t last_heartbeat_ns_ = 0;
  uint64_t last_stream_ns_ = 0;
  bool heartbeat_armed_ = false;
  bool stream_armed_ = false;
};

}  // namespace rcs
