#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "core/safety_guard.hpp"
#include "core/types.hpp"
#include "modules/arm/joint_config.hpp"
#include "modules/arm/trajectory_buffer.hpp"
#include "modules/arm/trajectory_profile.hpp"

namespace rcs::arm {

// Single-cycle output produced by ArmMotion::update() in internal SI units.
struct MotionOutput {
  std::array<double, kMaxJoints> cmd_pos_si{};
  std::array<double, kMaxJoints> cmd_vel_si_s{};
  bool active = false;
  bool completed = false;
  bool in_position = false;
  // True when RingBuffer consumed a queued node or is actively slewing toward end_pos.
  bool ring_buffer_fed = false;
};

// Unified multi-mode motion planning facade (Sequential PTP, Override, FirmwareRuckig,
// Streaming, Offline Buffer, Dynamic RingBuffer) with defense-in-depth joint safety guards.
class ArmMotion {
 public:
  // Position tolerance (SI: m for prismatic, rad for revolute) for in-position detection.
  static constexpr double kInPositionTolSi = 1e-4;

  bool init(const ArmParameters& params) noexcept;

  // [RT] Apply validated runtime config update while preserving pre-allocated buffer capacity.
  ErrorCode apply_config(const ArmParameters& params) noexcept;

  // [RT] Plan synchronized multi-axis PTP motion (Trapezoidal or S-Curve).
  ErrorCode plan_ptp(const std::array<double, kMaxJoints>& target_pos_si,
                     double vel_scale_ratio,
                     TrajectoryType traj_type = TrajectoryType::SCurve,
                     uint8_t target_count = 0) noexcept;

  // [RT] Plan or override continuous online jerk-limited trajectory (Override mode).
  ErrorCode plan_override(const std::array<double, kMaxJoints>& target_pos_si,
                          double vel_scale_ratio,
                          uint8_t target_count = 0) noexcept;

  // [RT] Plan or override online jerk-limited trajectory that auto-completes at target.
  ErrorCode plan_ruckig(const std::array<double, kMaxJoints>& target_pos_si,
                        double vel_scale_ratio,
                        uint8_t target_count = 0) noexcept;

  // [RT] Initialize low-latency streaming interpolator at start_pos_si.
  void init_streaming(const std::array<double, kMaxJoints>& start_pos_si) noexcept;

  // [RT] Push a validated streaming target; initializes streaming automatically if needed.
  ErrorCode push_stream_target(const std::array<double, kMaxJoints>& target_pos_si,
                               double vel_scale_ratio = 1.0,
                               uint8_t target_count = 0) noexcept;

  // [RT] Offline Buffer mode upload & playback APIs (zero-alloc into pre-allocated buffer).
  ErrorCode begin_buffer_upload(std::size_t total_points) noexcept;
  ErrorCode append_buffer_chunk(std::size_t start_index,
                                std::span<const TrajectoryPointPod> points) noexcept;
  ErrorCode load_offline_buffer(std::span<const TrajectoryPointPod> points) noexcept;
  ErrorCode start_offline_buffer() noexcept;

  // [RT] Dynamic RingBuffer mode APIs.
  ErrorCode append_ring_buffer(std::span<const TrajectoryPointPod> points) noexcept;
  ErrorCode start_ring_buffer() noexcept;
  void clear_ring_buffer_tail(uint32_t keep_points) noexcept;
  void clear_ring_buffer() noexcept;

  // [RT] Advance active planner by dt_s and apply soft-limit + slew-rate safety clamp.
  ErrorCode update(double dt_s, MotionOutput& out) noexcept;

  // [RT] Align all planners and internal command state to actual joint positions.
  void sync_to_actual(const std::array<double, kMaxJoints>& actual_pos_si) noexcept;

  // [RT] Freeze goal at current command position, zero velocity, and resync planners.
  void hold_current_position(bool reset_buffer_counter = false) noexcept;

  // [RT] Update streaming starvation flag (driven by watchdog timeout / recovery).
  void set_stream_starving(bool starving) noexcept { stream_starving_ = starving; }

  // [RT]
  bool is_active() const noexcept { return active_; }
  // [RT]
  bool is_completed() const noexcept { return completed_; }
  // [RT]
  bool is_in_position() const noexcept { return in_position_; }
  // [RT]
  bool is_stream_starving() const noexcept { return stream_starving_; }
  // [RT]
  MotionMode active_mode() const noexcept { return active_mode_; }
  // [RT]
  TrajectoryType active_traj_type() const noexcept { return active_traj_type_; }
  // [RT]
  const std::array<double, kMaxJoints>& cmd_pos_si() const noexcept { return cmd_pos_si_; }
  // [RT]
  const std::array<double, kMaxJoints>& cmd_vel_si_s() const noexcept { return cmd_vel_si_s_; }
  // [RT]
  const std::array<double, kMaxJoints>& goal_pos_si() const noexcept { return goal_pos_si_; }
  // [RT]
  uint32_t ring_buffer_count() const noexcept { return ring_buffer_.count(); }
  // [RT]
  std::size_t offline_buffer_total_points() const noexcept {
    return offline_buffer_.total_points();
  }
  // [RT]
  std::size_t offline_buffer_capacity() const noexcept { return offline_buffer_.capacity(); }

 private:
  // [RT]
  ErrorCode validate_target_command(const std::array<double, kMaxJoints>& target_pos_si,
                                    double vel_scale_ratio,
                                    uint8_t target_count) const noexcept;
  // [RT]
  ErrorCode validate_trajectory_points(std::span<const TrajectoryPointPod> points) const noexcept;
  // [RT]
  void sync_planners_to_command() noexcept;
  // [RT]
  ErrorCode plan_online_mode(MotionMode mode,
                             const std::array<double, kMaxJoints>& target_pos_si,
                             double vel_scale_ratio,
                             uint8_t target_count) noexcept;

  ArmRingBuffer ring_buffer_{};
  ArmParameters params_{};
  std::array<JointLimitSpec, kMaxJoints> limits_{};

  JointGroupTrajectory group_traj_{};
  OnlineGroupTrajectory online_traj_{};
  StreamingManager streaming_mgr_{};
  ArmTrajectoryBuffer offline_buffer_{};

  double vel_scale_ratio_ = 0.2;
  std::size_t buffer_step_counter_ = 0;

  std::array<double, kMaxJoints> cmd_pos_si_{};
  std::array<double, kMaxJoints> cmd_vel_si_s_{};
  std::array<double, kMaxJoints> goal_pos_si_{};

  MotionMode active_mode_ = MotionMode::Sequential;
  TrajectoryType active_traj_type_ = TrajectoryType::SCurve;
  bool initialized_ = false;
  bool active_ = false;
  bool completed_ = true;
  bool in_position_ = true;
  bool streaming_initialized_ = false;
  bool stream_starving_ = false;
};

}  // namespace rcs::arm
