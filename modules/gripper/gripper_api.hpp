#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>

#include "communication/comm_types.hpp"
#include "core/types.hpp"
#include "modules/gripper/gripper_module.hpp"

namespace rcs::gripper {

// Explicit thread-safe lower-layer C++ API for dual-jaw gripper control via lock-free bridge.
class GripperApi {
 public:
  explicit GripperApi(comm::RtCommBridge& bridge, uint32_t ack_timeout_ms = 200)
      : bridge_(bridge), ack_timeout_ms_(ack_timeout_ms) {}

  GripperApi(const GripperApi&) = delete;
  GripperApi& operator=(const GripperApi&) = delete;

  // --- Read-only state queries ---
  bool read_feedback(GripperStatePod& out) const noexcept;
  GripperStatePod feedback() const noexcept;
  GripperState state() const noexcept;
  ErrorCode error_code() const noexcept;
  bool is_enabled() const noexcept;
  bool is_busy() const noexcept;
  bool is_fully_open() const noexcept;
  bool is_fully_closed() const noexcept;

  // --- Explicit lifecycle & motion control ---
  ErrorCode apply_config(const GripperHwConfigPod& config);
  ErrorCode enable(uint32_t wait_timeout_ms = 3000);
  ErrorCode disable(uint32_t wait_timeout_ms = 1000);
  ErrorCode reset_fault(uint32_t wait_timeout_ms = 2000);
  ErrorCode open(int16_t torque_permil = 0);
  ErrorCode close(int16_t torque_permil = 0);
  ErrorCode stop();

  bool wait_for_state(GripperState target_state,
                      uint32_t timeout_ms = 5000,
                      uint64_t min_seq = 0) const;

 private:
  ErrorCode send_command_sync(GripperCommandPod& cmd);
  ErrorCode wait_for_ack(uint64_t request_id);

  comm::RtCommBridge& bridge_;
  uint32_t ack_timeout_ms_ = 200;
  std::atomic<uint64_t> next_request_id_{1};
  mutable std::mutex tx_mutex_;
};

}  // namespace rcs::gripper
