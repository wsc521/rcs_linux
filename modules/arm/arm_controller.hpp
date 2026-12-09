#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "core/types.hpp"
#include "core/watchdog.hpp"
#include "hardware/drive_io.hpp"
#include "modules/arm/arm_drive.hpp"
#include "modules/arm/arm_indicator.hpp"
#include "modules/arm/arm_motion.hpp"
#include "modules/arm/joint_config.hpp"
#include "modules/arm/trajectory_buffer.hpp"

namespace rcs::arm {

enum class ArmAction : uint8_t {
  None = 0,
  Enable = 1,
  Disable = 2,
  ResetFault = 3,
  Pause = 4,
  Resume = 5,
  Stop = 6,
  Move = 7,
};

struct ArmCommandPod {
  uint64_t request_id = 0;
  ArmAction action = ArmAction::None;
  MotionMode mode = MotionMode::Sequential;
  TrajectoryType traj_type = TrajectoryType::SCurve;
  std::array<double, kMaxJoints> target_pos_si{};
  double vel_scale_ratio = 0.2;
  // 0 = direct C++ caller (full array); >0 = protocol-supplied count (validated == num_joints).
  uint8_t target_count = 0;
};

struct ArmStreamTargetPod {
  uint64_t seq = 0;
  uint64_t stamp_ns = 0;
  std::array<double, kMaxJoints> target_pos_si{};
  // 0 = direct C++ caller (full array); >0 = protocol-supplied count (validated == num_joints).
  uint8_t target_count = 0;
};

struct ArmFeedbackPod {
  MsgHeaderPod header{};
  ArmState state = ArmState::Disabled;
  MotionMode active_mode = MotionMode::Sequential;
  ErrorCode error_code = ErrorCode::None;
  uint8_t num_joints = static_cast<uint8_t>(kDefaultNumJoints);
  bool enabled = false;
  bool busy = false;
  bool in_position = true;
  bool paused = false;
  bool stream_starving = false;
  uint32_t ring_buffer_count = 0;
  std::array<double, kMaxJoints> actual_pos_si{};
  std::array<double, kMaxJoints> actual_vel_si_s{};
  std::array<double, kMaxJoints> actual_effort_si{};
};

// High-level real-time arm orchestrator: state machine, graded watchdog, and indicator
// coordinating the ArmDrive (IO/DS402) and ArmMotion (planning/safety) layers.
class ArmController {
 public:
  bool init(const ArmParameters& params, WatchdogConfig watchdog_cfg = {}) noexcept;

  // [RT] Apply validated runtime configuration update (allowed only in Disabled state).
  ErrorCode apply_config(const ArmParameters& params) noexcept;

  // [RT] Submit a validated RPC command from the non-RT gateway queue.
  ErrorCode apply_command(const ArmCommandPod& cmd, uint64_t now_ns) noexcept;

  // [RT] Submit a low-latency streaming target (PUSH -> PULL path).
  ErrorCode apply_stream_target(const ArmStreamTargetPod& target, uint64_t now_ns) noexcept;

  // [RT] Direct lower-layer C++ joint-space lifecycle and motion APIs (zero-alloc, noexcept).
  ErrorCode enable_rt(uint64_t now_ns) noexcept;
  ErrorCode disable_rt(uint64_t now_ns) noexcept;
  ErrorCode reset_fault_rt(uint64_t now_ns) noexcept;
  ErrorCode pause_rt(uint64_t now_ns) noexcept;
  ErrorCode resume_rt(uint64_t now_ns) noexcept;
  ErrorCode stop_rt(uint64_t now_ns) noexcept;

  ErrorCode move_ptp_rt(std::span<const double> target_pos_si,
                        double vel_scale_ratio,
                        TrajectoryType traj_type,
                        uint64_t now_ns) noexcept;
  ErrorCode move_override_rt(std::span<const double> target_pos_si,
                             double vel_scale_ratio,
                             uint64_t now_ns) noexcept;
  ErrorCode move_ruckig_rt(std::span<const double> target_pos_si,
                           double vel_scale_ratio,
                           uint64_t now_ns) noexcept;
  ErrorCode stream_position_rt(std::span<const double> target_pos_si,
                               uint64_t now_ns) noexcept;
  ErrorCode start_offline_buffer_rt(uint64_t now_ns) noexcept;
  ErrorCode start_ring_buffer_rt(uint64_t now_ns) noexcept;

  // [RT] Direct drive mode & dynamics feedforward hooks (for 1 kHz local C++ control loops).
  ErrorCode set_op_mode_rt(hal::OpMode mode) noexcept;
  ErrorCode set_joint_op_mode_rt(std::size_t joint_idx, hal::OpMode mode) noexcept;
  ErrorCode set_feedforward_rt(std::span<const double> vel_ff_si_s,
                               std::span<const double> torque_ff_si) noexcept;
  void clear_feedforward_rt() noexcept;

  // [RT] Offline Buffer mode upload APIs (zero-alloc into pre-allocated buffer).
  ErrorCode begin_buffer_upload(std::size_t total_points) noexcept;
  ErrorCode append_buffer_chunk(std::size_t start_index,
                                std::span<const TrajectoryPointPod> points) noexcept;
  ErrorCode load_offline_buffer(std::span<const TrajectoryPointPod> points) noexcept;

  // [RT] Dynamic RingBuffer mode APIs.
  ErrorCode append_ring_buffer(std::span<const TrajectoryPointPod> points,
                               uint64_t now_ns) noexcept;
  void clear_ring_buffer_tail(uint32_t keep_points) noexcept;
  void clear_ring_buffer() noexcept;

  // [RT] Refresh general RPC heartbeat timestamp.
  void feed_heartbeat(uint64_t now_ns) noexcept;

  // [RT] Execute one 1 ms control cycle. Zero allocation, zero locks, zero syscalls.
  void cycle_update(uint64_t now_ns,
                    ClockDomain clock_domain,
                    const std::array<hal::DriveInput, kMaxJoints>& inputs,
                    std::array<hal::DriveOutput, kMaxJoints>& outputs) noexcept;

  // [RT]
  const ArmFeedbackPod& feedback() const noexcept { return feedback_; }
  // [RT]
  ArmState state() const noexcept { return state_; }
  // [RT]
  ErrorCode error_code() const noexcept { return error_code_; }
  // [RT] Brake is released ONLY when enabled and all drives are OperationEnabled.
  bool brake_release() const noexcept { return drive_.brake_release(); }
  // [RT] Status lamp / buzzer output.
  const IndicatorOutputPod& indicator_output() const noexcept { return indicator_.output(); }
  // [RT] Combined IO_16 output word (bit 0 = brake, bits 3..6 = indicator).
  uint16_t io_16_output() const noexcept { return io_16_output_; }
  // [RT]
  uint32_t ring_buffer_count() const noexcept { return motion_.ring_buffer_count(); }
  // [RT]
  std::size_t offline_buffer_total_points() const noexcept {
    return motion_.offline_buffer_total_points();
  }
  // [RT]
  const ArmParameters& parameters() const noexcept { return params_; }
  // [RT]
  const ArmDrive& drive() const noexcept { return drive_; }
  // [RT]
  const ArmMotion& motion() const noexcept { return motion_; }

 private:
  // [RT]
  void enter_error(ErrorCode code) noexcept;

  ArmParameters params_{};
  ArmDrive drive_{};
  ArmMotion motion_{};
  GradedWatchdog watchdog_{};
  ArmIndicator indicator_{};

  ArmState state_ = ArmState::Disabled;
  ErrorCode error_code_ = ErrorCode::None;
  bool seen_online_ = false;

  uint16_t io_16_output_ = 0;
  uint32_t enable_wait_cycles_ = 0;
  uint64_t feedback_seq_ = 0;

  bool has_vel_ff_ = false;
  bool has_torque_ff_ = false;
  std::array<double, kMaxJoints> vel_ff_si_s_{};
  std::array<double, kMaxJoints> torque_ff_si_{};

  ArmFeedbackPod feedback_{};
};

}  // namespace rcs::arm
