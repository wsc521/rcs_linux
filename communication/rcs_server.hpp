#pragma once

#include <atomic>
#include <cstdint>
#include <string>
#include <thread>
#include <utility>

#include "communication/comm_types.hpp"
#include "communication/gateway_core.hpp"
#include "communication/telemetry_udp.hpp"
#include "modules/arm/joint_config.hpp"

namespace rcs::comm {

struct EndpointConfig {
  std::string rpc_endpoint = "ipc:///tmp/rcs_rpc.sock";
  std::string pub_endpoint = "ipc:///tmp/rcs_pub.sock";
  std::string stream_endpoint = "ipc:///tmp/rcs_stream.sock";
  int pub_sndhwm = 64;
  int stream_rcvhwm = 16;
  int rpc_rcvtimeo_ms = 100;
  int linger_ms = 0;
  uint32_t ack_wait_timeout_ms = 50;
  uint32_t default_lease_ttl_ms = 2000;
  TelemetryConfig telemetry{};
};

// Non-RT 3-channel ZeroMQ + Protobuf v3 gateway.
// Channel 1: ROUTER <-> DEALER (RPC commands, config injection, lease, heartbeat)
// Channel 2: PUB -> SUB (multipart [topic, protobuf] per-device state broadcast)
// Channel 3: PULL <- PUSH (unacknowledged low-latency closed-loop streaming targets)
class RcsServer {
 public:
  RcsServer(EndpointConfig config,
            RtCommBridge& bridge,
            const arm::ArmParameters& base_arm_params = arm::make_default_tbm_arm_parameters())
      : config_(std::move(config)),
        base_arm_params_(base_arm_params),
        gateway_(bridge, config_.ack_wait_timeout_ms, config_.default_lease_ttl_ms) {}

  ~RcsServer() { stop(); }

  RcsServer(const RcsServer&) = delete;
  RcsServer& operator=(const RcsServer&) = delete;

  bool start();
  void stop() noexcept;

  bool is_running() const noexcept { return running_.load(std::memory_order_acquire); }
  ControlLease& lease() noexcept { return gateway_.lease(); }
  GatewayCore& gateway() noexcept { return gateway_; }
  const EndpointConfig& config() const noexcept { return config_; }
  const TelemetryUdpPublisher& telemetry_publisher() const noexcept { return telemetry_pub_; }

 private:
#if defined(RCS_ENABLE_COMM)
  void io_loop();
  void handle_rpc_frame();
  void drain_stream_frames();
  void publish_state_updates();
  void close_sockets() noexcept;

  void* zmq_ctx_ = nullptr;
  void* router_sock_ = nullptr;
  void* pub_sock_ = nullptr;
  void* pull_sock_ = nullptr;
  std::thread io_thread_;
  std::string serialize_buf_;
  bool logged_arm_state_ = false;
  ArmState last_logged_arm_state_ = ArmState::Disabled;
  ErrorCode last_logged_arm_err_ = ErrorCode::None;
  bool logged_sys_state_ = false;
  bool last_logged_ethercat_op_ = false;
  FieldbusStatusPod last_logged_fieldbus_{};
#endif

  EndpointConfig config_;
  arm::ArmParameters base_arm_params_{};
  GatewayCore gateway_;
  TelemetryUdpPublisher telemetry_pub_;
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> running_{false};
};

}  // namespace rcs::comm
