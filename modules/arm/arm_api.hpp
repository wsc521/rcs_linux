#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <span>
#include <vector>

#include "communication/comm_types.hpp"
#include "core/types.hpp"
#include "modules/arm/arm_controller.hpp"

namespace rcs::arm {

// Ergonomic thread-safe lower-layer C++ API for local joint-space arm control.
// Communicates directly with the 1 ms [RT] thread via lock-free SPSC queues and SeqLocks
// (no ZeroMQ/Protobuf overhead). Intended for local C++ applications and examples when
// RcsServer is not claiming the single-producer command bridge.
class ArmApi {
 public:
  ArmApi(comm::RtCommBridge& bridge, std::size_t num_joints, uint32_t ack_timeout_ms = 200)
      : bridge_(bridge), num_joints_(num_joints), ack_timeout_ms_(ack_timeout_ms) {}

  ArmApi(const ArmApi&) = delete;
  ArmApi& operator=(const ArmApi&) = delete;

  // --- Read-only state queries (lock-free SeqLock reads, always safe) ---
  bool read_feedback(ArmFeedbackPod& out) const noexcept;
  ArmFeedbackPod feedback() const noexcept;
  ArmState state() const noexcept;
  ErrorCode error_code() const noexcept;
  std::size_t num_joints() const noexcept { return num_joints_; }
  bool is_enabled() const noexcept;
  bool is_busy() const noexcept;
  bool is_in_position() const noexcept;
  bool is_paused() const noexcept;
  bool is_stream_starving() const noexcept;
  uint32_t ring_buffer_count() const noexcept;
  std::vector<double> positions_si() const;
  std::vector<double> velocities_si_s() const;
  std::vector<double> efforts_si() const;

  // --- Lifecycle & configuration control ---
  ErrorCode apply_config(const ArmParameters& params);
  ErrorCode enable(uint32_t wait_timeout_ms = 3000);
  ErrorCode disable(uint32_t wait_timeout_ms = 1000);
  ErrorCode reset_fault(uint32_t wait_timeout_ms = 2000);
  ErrorCode stop();
  ErrorCode pause();
  ErrorCode resume();

  // --- Explicit joint-space motion mode APIs ---

  // Sequential synchronized PTP motion (Trapezoidal or S-Curve).
  ErrorCode move_ptp(std::span<const double> target_pos_si,
                     double vel_scale_ratio = 0.2,
                     TrajectoryType traj_type = TrajectoryType::SCurve,
                     bool wait = true,
                     uint32_t wait_timeout_ms = 30000);
  ErrorCode move_ptp_scurve(std::span<const double> target_pos_si,
                            double vel_scale_ratio = 0.2,
                            bool wait = true,
                            uint32_t wait_timeout_ms = 30000);
  ErrorCode move_ptp_trapezoidal(std::span<const double> target_pos_si,
                                 double vel_scale_ratio = 0.2,
                                 bool wait = true,
                                 uint32_t wait_timeout_ms = 30000);

  // Continuous online jerk-limited Override motion (smoothly retargetable in flight).
  ErrorCode move_override(std::span<const double> target_pos_si,
                          double vel_scale_ratio = 0.2);

  // Auto-completing jerk-limited FirmwareRuckig motion (also smoothly retargetable in flight).
  ErrorCode move_ruckig(std::span<const double> target_pos_si,
                        double vel_scale_ratio = 0.2,
                        bool wait = true,
                        uint32_t wait_timeout_ms = 30000);

  // Low-latency unacknowledged streaming position push (Channel 3 SPSC path).
  ErrorCode stream_position(std::span<const double> target_pos_si);

  // Offline trajectory buffer upload (automatically chunked) & playback.
  ErrorCode upload_offline_trajectory(std::span<const TrajectoryPointPod> points);
  ErrorCode start_offline_trajectory(bool wait = true, uint32_t wait_timeout_ms = 60000);
  ErrorCode execute_offline_trajectory(std::span<const TrajectoryPointPod> points,
                                       bool wait = true,
                                       uint32_t wait_timeout_ms = 60000);

  // Dynamic RingBuffer continuous chunked trajectory APIs.
  ErrorCode append_ring_buffer(std::span<const TrajectoryPointPod> points);
  ErrorCode start_ring_buffer();
  ErrorCode clear_ring_buffer_tail(uint32_t keep_points = 0);

  // --- Blocking wait helpers ---
  bool wait_for_state(ArmState target_state,
                      uint32_t timeout_ms = 10000,
                      uint64_t min_seq = 0) const;
  bool wait_until_idle(uint32_t timeout_ms = 30000, uint64_t min_seq = 0) const;

 private:
  ErrorCode send_command_sync(ArmCommandPod& cmd);
  ErrorCode send_chunk_sync(comm::TrajectoryChunkPod& chunk);
  ErrorCode wait_for_ack(uint64_t request_id);
  bool fill_target_array(std::span<const double> target_pos_si,
                         std::array<double, kMaxJoints>& out_arr,
                         uint8_t& out_count) const noexcept;

  comm::RtCommBridge& bridge_;
  std::size_t num_joints_ = kDefaultNumJoints;
  uint32_t ack_timeout_ms_ = 200;
  std::atomic<uint64_t> next_request_id_{1};
  std::atomic<uint64_t> next_stream_seq_{1};
  mutable std::mutex tx_mutex_;
};

}  // namespace rcs::arm
