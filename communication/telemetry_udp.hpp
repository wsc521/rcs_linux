#pragma once

#include <cstdint>
#include <netinet/in.h>
#include <string>

#include "communication/comm_types.hpp"
#include "core/types.hpp"
#include "modules/arm/arm_controller.hpp"
#include "modules/gripper/gripper_module.hpp"
#include "modules/sensor/sensor_hub.hpp"

namespace rcs::comm {

struct TelemetryConfig {
  bool enabled = false;
  std::string host = "127.0.0.1";
  uint16_t port = 9870;
  uint32_t rate_hz = 100;
};

struct TelemetrySnapshot {
  uint64_t now_ns = 0;
  arm::ArmFeedbackPod arm{};
  gripper::GripperStatePod gripper{};
  sensor::FtStatePod ft{};
  sensor::UlStatePod ul{};
  SystemStatePod sys{};
};

// Non-RT PlotJuggler UDP JSON telemetry publisher.
// Reads RtCommBridge SeqLocks independently using private sequence counters so it
// never interferes with GatewayCore::poll_*_state() or ZeroMQ PUB delivery.
class TelemetryUdpPublisher {
 public:
  TelemetryUdpPublisher() = default;
  ~TelemetryUdpPublisher() { shutdown(); }

  TelemetryUdpPublisher(const TelemetryUdpPublisher&) = delete;
  TelemetryUdpPublisher& operator=(const TelemetryUdpPublisher&) = delete;

  bool init(const TelemetryConfig& config);
  void shutdown() noexcept;

  bool is_enabled() const noexcept { return enabled_ && sock_fd_ >= 0; }
  const TelemetryConfig& config() const noexcept { return config_; }

  // Polls RtCommBridge SeqLocks and emits a rate-limited non-blocking UDP JSON datagram.
  // Returns true if a UDP packet was sent on this call.
  bool poll_and_send(const RtCommBridge& bridge, uint64_t now_ns);

  // Formats a TelemetrySnapshot into a PlotJuggler-compatible JSON object.
  static bool format_json(const TelemetrySnapshot& snap, std::string& out);

 private:
  template <typename T>
  static bool try_read_newer(const SeqLock<T>& lock, uint64_t& last_seq, T& cached) noexcept {
    T snap{};
    if (!lock.try_read(snap)) {
      return false;
    }
    if (!snap.header.valid || snap.header.seq <= last_seq) {
      return false;
    }
    last_seq = snap.header.seq;
    cached = snap;
    return true;
  }

  TelemetryConfig config_{};
  bool enabled_ = false;
  int sock_fd_ = -1;
  sockaddr_in dest_addr_{};
  uint64_t min_interval_ns_ = 10'000'000ULL;
  uint64_t last_send_ns_ = 0;

  uint64_t last_arm_seq_ = 0;
  uint64_t last_gripper_seq_ = 0;
  uint64_t last_ft_seq_ = 0;
  uint64_t last_ul_seq_ = 0;
  uint64_t last_sys_seq_ = 0;

  TelemetrySnapshot cached_{};
  std::string json_buf_;
};

}  // namespace rcs::comm
