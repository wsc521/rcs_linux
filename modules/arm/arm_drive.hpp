#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "core/types.hpp"
#include "hardware/drive_io.hpp"
#include "hardware/ds402.hpp"
#include "modules/arm/joint_config.hpp"

namespace rcs::arm {

// Per-joint drive command in internal SI units for CSP/CSV/CST and dynamics feedforward.
struct JointDriveCommand {
  double target_pos_si = 0.0;
  double target_vel_si_s = 0.0;       // CSV target velocity or CSP velocity feedforward
  double torque_ff_si = 0.0;          // CST target torque or Pinocchio dynamics torque feedforward
  uint32_t profile_dec_pulses_s2 = 0; // 0 = use drive-configured profile deceleration
};

struct ArmDriveFeedback {
  std::array<double, kMaxJoints> actual_pos_si{};
  std::array<double, kMaxJoints> actual_vel_si_s{};
  std::array<double, kMaxJoints> actual_effort_si{};
  bool all_op_enabled = false;
  bool any_op_enabled = false;
  bool any_fault = false;
  bool any_offline = false;
};

// Drive/IO boundary layer encapsulating CiA 402 state machines, SI <-> pulse/per-mil
// conversion, dynamic MaxMotorSpeed limiting, following-error protection, and brake interlock.
class ArmDrive {
 public:
  static constexpr uint32_t kDefaultProfileDecPulsesS2 = 0xFFFFFFFFU;

  bool init(const ArmParameters& params) noexcept;

  // [RT] Apply validated runtime drive parameter update without dynamic allocation.
  ErrorCode apply_config(const ArmParameters& params) noexcept;

  // [RT] Decode raw TxPDOs into SI units and update per-axis health/DS402 status.
  void read_feedback(const std::array<hal::DriveInput, kMaxJoints>& inputs) noexcept;

  // [RT] Drive lifecycle requests (applied on next step_ds402 / write_all_joints).
  void enable_all() noexcept;
  void disable_all() noexcept;
  void reset_faults() noexcept;
  void quick_stop_all() noexcept;
  void clear_reset_request() noexcept;

  // [RT] Operation mode configuration (CSP / CSV / CST / PP / PV).
  ErrorCode set_op_mode(hal::OpMode mode) noexcept;
  ErrorCode set_joint_op_mode(std::size_t joint_idx, hal::OpMode mode) noexcept;

  // [RT] Profile deceleration (0x6084) configuration for QuickStop/profile ramps.
  void set_profile_dec(uint32_t dec_pulses_s2) noexcept;
  ErrorCode set_joint_profile_dec(std::size_t joint_idx, uint32_t dec_pulses_s2) noexcept;

  // [RT] Brake interlock: releases ONLY when requested AND all drives are online/fault-free/OpEnabled.
  void set_brake(bool release) noexcept;

  // [RT] Step all CiA 402 axes with fail-safe hold RxPDO defaults (actual_pos, zero vel/torque).
  void step_ds402(std::array<hal::DriveOutput, kMaxJoints>& outputs) noexcept;

  // [RT] Write a single joint's SI command into an RxPDO output (expects read_feedback already called).
  ErrorCode write_joint(std::size_t joint_idx,
                        const JointDriveCommand& cmd,
                        hal::DriveOutput& output) noexcept;

  // [RT] Step CiA 402 and atomically write all active joints; any fault triggers same-cycle QuickStop
  //      across all axes so no axis receives a partial/unvalidated target.
  ErrorCode write_all_joints(
      const std::array<double, kMaxJoints>& target_pos_si,
      std::array<hal::DriveOutput, kMaxJoints>& outputs,
      const std::array<double, kMaxJoints>* target_vel_si_s = nullptr,
      const std::array<double, kMaxJoints>* torque_ff_si = nullptr) noexcept;

  // [RT]
  const ArmDriveFeedback& feedback() const noexcept { return feedback_; }
  // [RT]
  const std::array<double, kMaxJoints>& actual_pos_si() const noexcept {
    return feedback_.actual_pos_si;
  }
  // [RT]
  const std::array<double, kMaxJoints>& actual_vel_si_s() const noexcept {
    return feedback_.actual_vel_si_s;
  }
  // [RT]
  const std::array<double, kMaxJoints>& actual_effort_si() const noexcept {
    return feedback_.actual_effort_si;
  }
  // [RT]
  bool all_op_enabled() const noexcept { return feedback_.all_op_enabled; }
  // [RT]
  bool any_op_enabled() const noexcept { return feedback_.any_op_enabled; }
  // [RT]
  bool any_fault() const noexcept { return feedback_.any_fault; }
  // [RT]
  bool any_offline() const noexcept { return feedback_.any_offline; }
  // [RT]
  bool has_drive_fault() const noexcept { return feedback_.any_offline || feedback_.any_fault; }
  // [RT]
  bool enable_requested() const noexcept { return enable_requested_; }
  // [RT]
  bool reset_requested() const noexcept { return reset_requested_; }
  // [RT]
  bool quick_stop_requested() const noexcept { return quick_stop_requested_; }
  // [RT]
  bool brake_release() const noexcept {
    return brake_release_ && feedback_.all_op_enabled && !feedback_.any_offline &&
           !feedback_.any_fault;
  }
  // [RT]
  hal::OpMode op_mode(std::size_t joint_idx) const noexcept {
    return (joint_idx < kMaxJoints) ? op_modes_[joint_idx] : hal::OpMode::None;
  }
  // [RT]
  hal::OpMode op_mode_display(std::size_t joint_idx) const noexcept {
    return (joint_idx < kMaxJoints) ? static_cast<hal::OpMode>(last_inputs_[joint_idx].op_mode_display)
                                    : hal::OpMode::None;
  }
  // [RT]
  bool is_op_mode_matched(std::size_t joint_idx) const noexcept {
    return initialized_ && joint_idx < params_.num_joints &&
           last_inputs_[joint_idx].op_mode_display == static_cast<int8_t>(op_modes_[joint_idx]);
  }
  // [RT]
  bool all_op_modes_matched() const noexcept;
  // [RT]
  uint32_t profile_dec(std::size_t joint_idx) const noexcept {
    return (joint_idx < kMaxJoints) ? profile_dec_pulses_s2_[joint_idx] : kDefaultProfileDecPulsesS2;
  }
  // [RT]
  hal::Ds402State axis_state(std::size_t joint_idx) const noexcept {
    return (joint_idx < kMaxJoints) ? axes_[joint_idx].state() : hal::Ds402State::Unknown;
  }
  // [RT]
  const ArmParameters& parameters() const noexcept { return params_; }

 private:
  // [RT]
  ErrorCode convert_and_check_csp_target(std::size_t joint_idx,
                                         double target_pos_si,
                                         int32_t& out_target_pulses) const noexcept;
  // [RT]
  void fill_quick_stop_output(std::size_t joint_idx, hal::DriveOutput& output) const noexcept;
  // [RT]
  void apply_validated_joint_output(std::size_t joint_idx,
                                    const JointDriveCommand& cmd,
                                    int32_t target_pulses,
                                    hal::DriveOutput& output) const noexcept;

  ArmParameters params_{};
  std::array<hal::Ds402Axis, kMaxJoints> axes_{};
  std::array<hal::DriveInput, kMaxJoints> last_inputs_{};
  std::array<hal::OpMode, kMaxJoints> op_modes_{};
  std::array<uint32_t, kMaxJoints> profile_dec_pulses_s2_{};
  ArmDriveFeedback feedback_{};

  bool initialized_ = false;
  bool enable_requested_ = false;
  bool reset_requested_ = false;
  bool quick_stop_requested_ = false;
  bool brake_release_ = false;
};

}  // namespace rcs::arm
