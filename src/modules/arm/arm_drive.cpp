#include "modules/arm/arm_drive.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rcs::arm {

namespace {

constexpr bool is_supported_op_mode(hal::OpMode mode) noexcept {
  switch (mode) {
    case hal::OpMode::ProfilePosition:
    case hal::OpMode::ProfileVelocity:
    case hal::OpMode::CyclicSyncPosition:
    case hal::OpMode::CyclicSyncVelocity:
    case hal::OpMode::CyclicSyncTorque:
      return true;
    case hal::OpMode::None:
    default:
      return false;
  }
}

uint32_t clamp_rpm_u32(double rpm) noexcept {
  constexpr auto kMaxU32 = static_cast<double>(std::numeric_limits<uint32_t>::max());
  if (!std::isfinite(rpm) || rpm <= 0.0) {
    return 0U;
  }
  return static_cast<uint32_t>(std::llround(std::clamp(rpm, 0.0, kMaxU32)));
}

}  // namespace

bool ArmDrive::init(const ArmParameters& params) noexcept {
  if (!is_valid_arm_parameters(params)) {
    return false;
  }
  params_ = params;
  for (std::size_t i = 0; i < kMaxJoints; ++i) {
    axes_[i] = hal::Ds402Axis{};
    last_inputs_[i] = hal::DriveInput{};
    op_modes_[i] = hal::OpMode::CyclicSyncPosition;
    profile_dec_pulses_s2_[i] = kDefaultProfileDecPulsesS2;
  }
  feedback_ = ArmDriveFeedback{};
  initialized_ = true;
  enable_requested_ = false;
  reset_requested_ = false;
  quick_stop_requested_ = false;
  brake_release_ = false;
  return true;
}

// [RT]
ErrorCode ArmDrive::apply_config(const ArmParameters& params) noexcept {
  if (!initialized_ || enable_requested_ || !is_valid_arm_parameters(params)) {
    return ErrorCode::InvalidCmd;
  }
  const std::size_t old_num_joints = params_.num_joints;
  params_ = params;

  for (std::size_t i = params_.num_joints; i < kMaxJoints; ++i) {
    axes_[i] = hal::Ds402Axis{};
    last_inputs_[i] = hal::DriveInput{};
    feedback_.actual_pos_si[i] = 0.0;
    feedback_.actual_vel_si_s[i] = 0.0;
    feedback_.actual_effort_si[i] = 0.0;
  }
  if (params_.num_joints > old_num_joints) {
    for (std::size_t i = old_num_joints; i < params_.num_joints; ++i) {
      axes_[i] = hal::Ds402Axis{};
      last_inputs_[i] = hal::DriveInput{};
      op_modes_[i] = hal::OpMode::CyclicSyncPosition;
      profile_dec_pulses_s2_[i] = kDefaultProfileDecPulsesS2;
      feedback_.actual_pos_si[i] = 0.0;
      feedback_.actual_vel_si_s[i] = 0.0;
      feedback_.actual_effort_si[i] = 0.0;
    }
    feedback_.all_op_enabled = false;
    feedback_.any_offline = true;
    brake_release_ = false;
  }
  return ErrorCode::None;
}

// [RT]
void ArmDrive::read_feedback(const std::array<hal::DriveInput, kMaxJoints>& inputs) noexcept {
  if (!initialized_) {
    feedback_.any_offline = true;
    feedback_.all_op_enabled = false;
    brake_release_ = false;
    return;
  }
  bool any_offline = false;
  bool any_fault = false;
  bool all_op_enabled = (params_.num_joints > 0);
  bool any_op_enabled = false;

  for (std::size_t i = 0; i < params_.num_joints; ++i) {
    const auto& in = inputs[i];
    const auto& jp = params_.joints[i];
    last_inputs_[i] = in;

    feedback_.actual_pos_si[i] = jp.pulses_to_si(in.actual_pos_pulses);
    feedback_.actual_vel_si_s[i] = jp.pulses_vel_to_si_s(in.actual_vel_pulses_s);
    feedback_.actual_effort_si[i] = jp.permil_to_effort_si(in.actual_torque_permil);

    const hal::Ds402State ds_state = hal::decode_ds402_state(in.status_word);
    if (!in.online) {
      any_offline = true;
      all_op_enabled = false;
    } else if (ds_state == hal::Ds402State::Fault ||
               ds_state == hal::Ds402State::FaultReactionActive) {
      any_fault = true;
      all_op_enabled = false;
    } else if (ds_state == hal::Ds402State::OperationEnabled) {
      any_op_enabled = true;
    } else {
      all_op_enabled = false;
    }
  }
  for (std::size_t i = params_.num_joints; i < kMaxJoints; ++i) {
    feedback_.actual_pos_si[i] = 0.0;
    feedback_.actual_vel_si_s[i] = 0.0;
    feedback_.actual_effort_si[i] = 0.0;
  }

  feedback_.any_offline = any_offline;
  feedback_.any_fault = any_fault;
  feedback_.all_op_enabled = all_op_enabled;
  feedback_.any_op_enabled = any_op_enabled;

  // Fail-safe brake interlock latch: engage brake immediately on any drive fault or drop-out.
  if (!all_op_enabled || any_offline || any_fault) {
    brake_release_ = false;
  }
}

// [RT]
void ArmDrive::enable_all() noexcept {
  enable_requested_ = true;
  reset_requested_ = false;
  quick_stop_requested_ = false;
}

// [RT]
void ArmDrive::disable_all() noexcept {
  enable_requested_ = false;
  reset_requested_ = false;
  quick_stop_requested_ = false;
  brake_release_ = false;
}

// [RT]
void ArmDrive::reset_faults() noexcept {
  enable_requested_ = false;
  quick_stop_requested_ = false;
  brake_release_ = false;
  reset_requested_ = true;
}

// [RT]
void ArmDrive::quick_stop_all() noexcept {
  enable_requested_ = false;
  reset_requested_ = false;
  quick_stop_requested_ = true;
  brake_release_ = false;
}

// [RT]
void ArmDrive::clear_reset_request() noexcept {
  reset_requested_ = false;
  quick_stop_requested_ = false;
}

// [RT]
ErrorCode ArmDrive::set_op_mode(hal::OpMode mode) noexcept {
  if (!initialized_ || !is_supported_op_mode(mode)) {
    return ErrorCode::InvalidCmd;
  }
  for (std::size_t i = 0; i < params_.num_joints; ++i) {
    op_modes_[i] = mode;
  }
  return ErrorCode::None;
}

// [RT]
ErrorCode ArmDrive::set_joint_op_mode(std::size_t joint_idx, hal::OpMode mode) noexcept {
  if (!initialized_ || joint_idx >= params_.num_joints || !is_supported_op_mode(mode)) {
    return ErrorCode::InvalidCmd;
  }
  op_modes_[joint_idx] = mode;
  return ErrorCode::None;
}

// [RT]
void ArmDrive::set_profile_dec(uint32_t dec_pulses_s2) noexcept {
  if (!initialized_) {
    return;
  }
  for (std::size_t i = 0; i < params_.num_joints; ++i) {
    profile_dec_pulses_s2_[i] = dec_pulses_s2;
  }
}

// [RT]
ErrorCode ArmDrive::set_joint_profile_dec(std::size_t joint_idx, uint32_t dec_pulses_s2) noexcept {
  if (!initialized_ || joint_idx >= params_.num_joints) {
    return ErrorCode::InvalidCmd;
  }
  profile_dec_pulses_s2_[joint_idx] = dec_pulses_s2;
  return ErrorCode::None;
}

// [RT]
bool ArmDrive::all_op_modes_matched() const noexcept {
  if (!initialized_ || params_.num_joints == 0) {
    return false;
  }
  for (std::size_t i = 0; i < params_.num_joints; ++i) {
    if (last_inputs_[i].op_mode_display != static_cast<int8_t>(op_modes_[i])) {
      return false;
    }
  }
  return true;
}

// [RT]
void ArmDrive::set_brake(bool release) noexcept {
  brake_release_ =
      release && feedback_.all_op_enabled && !feedback_.any_offline && !feedback_.any_fault;
}

// [RT]
void ArmDrive::step_ds402(std::array<hal::DriveOutput, kMaxJoints>& outputs) noexcept {
  if (!initialized_) {
    outputs.fill(hal::DriveOutput{});
    return;
  }
  const uint32_t min_rpm = clamp_rpm_u32(params_.motor_min_speed_rpm);
  for (std::size_t i = 0; i < params_.num_joints; ++i) {
    outputs[i] = hal::DriveOutput{};
    outputs[i].target_pos_pulses = last_inputs_[i].actual_pos_pulses;
    outputs[i].profile_dec_pulses_s2 = profile_dec_pulses_s2_[i];
    outputs[i].max_motor_speed_rpm = min_rpm;
    axes_[i].step(last_inputs_[i], enable_requested_, reset_requested_, quick_stop_requested_,
                  outputs[i], op_modes_[i]);
  }
}

// [RT]
ErrorCode ArmDrive::convert_and_check_csp_target(std::size_t joint_idx,
                                                 double target_pos_si,
                                                 int32_t& out_target_pulses) const noexcept {
  constexpr auto kMinI32 = static_cast<double>(std::numeric_limits<int32_t>::min());
  constexpr auto kMaxI32 = static_cast<double>(std::numeric_limits<int32_t>::max());

  const auto& jp = params_.joints[joint_idx];
  const auto& in = last_inputs_[joint_idx];
  const double dir = (jp.direction < 0) ? -1.0 : 1.0;
  const double raw_pulses = jp.zero_offset_pulses + dir * target_pos_si * jp.pulses_per_si_unit();
  if (!std::isfinite(raw_pulses) || raw_pulses < kMinI32 || raw_pulses > kMaxI32) {
    return ErrorCode::FollowingError;
  }

  const int32_t target_pulses = jp.si_to_pulses(target_pos_si);
  const double following_err = std::abs(static_cast<double>(target_pulses) -
                                        static_cast<double>(in.actual_pos_pulses));
  if (following_err > params_.max_following_error_pulses) {
    return ErrorCode::FollowingError;
  }
  out_target_pulses = target_pulses;
  return ErrorCode::None;
}

// [RT]
ErrorCode ArmDrive::write_joint(std::size_t joint_idx,
                                const JointDriveCommand& cmd,
                                hal::DriveOutput& output) noexcept {
  if (!initialized_ || joint_idx >= params_.num_joints) {
    return ErrorCode::InvalidCmd;
  }

  const auto& in = last_inputs_[joint_idx];
  const hal::Ds402State ds_state = hal::decode_ds402_state(in.status_word);
  if (!enable_requested_ || quick_stop_requested_ || !in.online ||
      ds_state != hal::Ds402State::OperationEnabled) {
    if (quick_stop_requested_) {
      fill_quick_stop_output(joint_idx, output);
    } else {
      output.target_pos_pulses = in.actual_pos_pulses;
      output.target_vel_pulses_s = 0;
      output.target_torque_permil = 0;
      output.op_mode = static_cast<int8_t>(op_modes_[joint_idx]);
      output.max_motor_speed_rpm = clamp_rpm_u32(params_.motor_min_speed_rpm);
      output.profile_dec_pulses_s2 = profile_dec_pulses_s2_[joint_idx];
      if ((!enable_requested_ && !reset_requested_) ||
          output.control_word == static_cast<uint16_t>(hal::Ds402Command::EnableOperation)) {
        output.control_word = static_cast<uint16_t>(hal::Ds402Command::DisableVoltage);
      }
    }
    return ErrorCode::NotEnabled;
  }

  if (!std::isfinite(cmd.target_pos_si) || !std::isfinite(cmd.target_vel_si_s) ||
      !std::isfinite(cmd.torque_ff_si)) {
    quick_stop_all();
    fill_quick_stop_output(joint_idx, output);
    return ErrorCode::NonFiniteInput;
  }

  int32_t target_pulses = in.actual_pos_pulses;
  if (op_modes_[joint_idx] == hal::OpMode::CyclicSyncPosition ||
      op_modes_[joint_idx] == hal::OpMode::ProfilePosition) {
    const ErrorCode csp_err = convert_and_check_csp_target(joint_idx, cmd.target_pos_si, target_pulses);
    if (csp_err != ErrorCode::None) {
      quick_stop_all();
      fill_quick_stop_output(joint_idx, output);
      return csp_err;
    }
  }

  apply_validated_joint_output(joint_idx, cmd, target_pulses, output);
  return ErrorCode::None;
}

// [RT]
ErrorCode ArmDrive::write_all_joints(
    const std::array<double, kMaxJoints>& target_pos_si,
    std::array<hal::DriveOutput, kMaxJoints>& outputs,
    const std::array<double, kMaxJoints>* target_vel_si_s,
    const std::array<double, kMaxJoints>* torque_ff_si) noexcept {
  if (!initialized_) {
    outputs.fill(hal::DriveOutput{});
    return ErrorCode::InvalidCmd;
  }
  step_ds402(outputs);

  if (!enable_requested_ || quick_stop_requested_ || !feedback_.all_op_enabled) {
    return ErrorCode::NotEnabled;
  }

  std::array<int32_t, kMaxJoints> target_pulses{};
  ErrorCode fault_err = ErrorCode::None;

  // Validate all joints before writing any target so a fault on one axis triggers
  // an atomic same-cycle QuickStop across all axes.
  for (std::size_t i = 0; i < params_.num_joints; ++i) {
    const double pos = target_pos_si[i];
    const double vel = (target_vel_si_s != nullptr) ? (*target_vel_si_s)[i] : 0.0;
    const double torque = (torque_ff_si != nullptr) ? (*torque_ff_si)[i] : 0.0;
    if (!std::isfinite(pos) || !std::isfinite(vel) || !std::isfinite(torque)) {
      fault_err = ErrorCode::NonFiniteInput;
      break;
    }

    target_pulses[i] = last_inputs_[i].actual_pos_pulses;
    if (op_modes_[i] == hal::OpMode::CyclicSyncPosition ||
        op_modes_[i] == hal::OpMode::ProfilePosition) {
      const ErrorCode csp_err = convert_and_check_csp_target(i, pos, target_pulses[i]);
      if (csp_err != ErrorCode::None) {
        fault_err = csp_err;
        break;
      }
    }
  }

  if (fault_err != ErrorCode::None) {
    quick_stop_all();
    for (std::size_t i = 0; i < params_.num_joints; ++i) {
      fill_quick_stop_output(i, outputs[i]);
    }
    return fault_err;
  }

  for (std::size_t i = 0; i < params_.num_joints; ++i) {
    JointDriveCommand cmd{};
    cmd.target_pos_si = target_pos_si[i];
    cmd.target_vel_si_s = (target_vel_si_s != nullptr) ? (*target_vel_si_s)[i] : 0.0;
    cmd.torque_ff_si = (torque_ff_si != nullptr) ? (*torque_ff_si)[i] : 0.0;
    apply_validated_joint_output(i, cmd, target_pulses[i], outputs[i]);
  }
  return ErrorCode::None;
}

// [RT]
void ArmDrive::fill_quick_stop_output(std::size_t joint_idx,
                                      hal::DriveOutput& output) const noexcept {
  output.target_pos_pulses = last_inputs_[joint_idx].actual_pos_pulses;
  output.target_vel_pulses_s = 0;
  output.target_torque_permil = 0;
  output.control_word = static_cast<uint16_t>(hal::Ds402Command::QuickStop);
  output.op_mode = static_cast<int8_t>(op_modes_[joint_idx]);
  output.max_motor_speed_rpm = clamp_rpm_u32(params_.motor_min_speed_rpm);
  output.profile_dec_pulses_s2 = profile_dec_pulses_s2_[joint_idx];
}

// [RT]
void ArmDrive::apply_validated_joint_output(std::size_t joint_idx,
                                            const JointDriveCommand& cmd,
                                            int32_t target_pulses,
                                            hal::DriveOutput& output) const noexcept {
  const auto& jp = params_.joints[joint_idx];
  const auto& in = last_inputs_[joint_idx];
  const hal::OpMode mode = op_modes_[joint_idx];

  output.control_word = static_cast<uint16_t>(hal::Ds402Command::EnableOperation);
  output.op_mode = static_cast<int8_t>(mode);
  output.profile_dec_pulses_s2 =
      (cmd.profile_dec_pulses_s2 != 0U) ? cmd.profile_dec_pulses_s2
                                        : profile_dec_pulses_s2_[joint_idx];

  switch (mode) {
    case hal::OpMode::CyclicSyncVelocity:
    case hal::OpMode::ProfileVelocity:
      output.target_pos_pulses = in.actual_pos_pulses;
      output.target_vel_pulses_s = jp.si_vel_to_pulses_s(cmd.target_vel_si_s);
      output.target_torque_permil = jp.effort_si_to_permil(cmd.torque_ff_si);
      output.max_motor_speed_rpm = clamp_rpm_u32(params_.motor_max_speed_rpm);
      break;

    case hal::OpMode::CyclicSyncTorque:
      output.target_pos_pulses = in.actual_pos_pulses;
      output.target_vel_pulses_s = 0;
      output.target_torque_permil = jp.effort_si_to_permil(cmd.torque_ff_si);
      output.max_motor_speed_rpm = clamp_rpm_u32(params_.motor_max_speed_rpm);
      break;

    case hal::OpMode::CyclicSyncPosition:
    case hal::OpMode::ProfilePosition:
    default:
      output.target_pos_pulses = target_pulses;
      output.target_vel_pulses_s = jp.si_vel_to_pulses_s(cmd.target_vel_si_s);
      output.target_torque_permil = jp.effort_si_to_permil(cmd.torque_ff_si);
      output.max_motor_speed_rpm = jp.compute_max_motor_speed_rpm(
          target_pulses, in.actual_pos_pulses, params_.motor_min_speed_rpm,
          params_.motor_max_speed_rpm, params_.motor_lag_rate);
      break;
  }
}

}  // namespace rcs::arm
