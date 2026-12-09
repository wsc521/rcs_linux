#include "modules/gripper/gripper_drive.hpp"

#include <algorithm>

namespace rcs::gripper {

void GripperDrive::init() noexcept {
  for (std::size_t i = 0; i < kNumGripperJaws; ++i) {
    axes_[i] = hal::Ds402Axis{};
    last_inputs_[i] = hal::DriveInput{};
    cmd_torque_permil_[i] = 0;
  }
  all_ready_ = false;
  any_op_enabled_ = false;
  any_fault_ = false;
  any_offline_ = false;
  enable_requested_ = false;
  reset_requested_ = false;
  quick_stop_requested_ = false;
}

// [RT]
void GripperDrive::read_feedback(
    const std::array<hal::DriveInput, kNumGripperJaws>& inputs) noexcept {
  bool any_offline = false;
  bool any_fault = false;
  bool all_ready = true;
  bool any_op_enabled = false;

  for (std::size_t i = 0; i < kNumGripperJaws; ++i) {
    const auto& in = inputs[i];
    last_inputs_[i] = in;
    const hal::Ds402State ds = hal::decode_ds402_state(in.status_word);
    if (!in.online) {
      any_offline = true;
      all_ready = false;
    } else if (ds == hal::Ds402State::Fault || ds == hal::Ds402State::FaultReactionActive) {
      any_fault = true;
      all_ready = false;
    } else if (ds == hal::Ds402State::OperationEnabled) {
      any_op_enabled = true;
    } else {
      all_ready = false;
    }
  }

  any_offline_ = any_offline;
  any_fault_ = any_fault;
  all_ready_ = all_ready;
  any_op_enabled_ = any_op_enabled;
  if (any_offline_ || any_fault_) {
    set_zero_torque();
  }
}

// [RT]
void GripperDrive::enable_all() noexcept {
  enable_requested_ = true;
  reset_requested_ = false;
  quick_stop_requested_ = false;
  set_zero_torque();
}

// [RT]
void GripperDrive::disable_all() noexcept {
  enable_requested_ = false;
  reset_requested_ = false;
  quick_stop_requested_ = false;
  set_zero_torque();
}

// [RT]
void GripperDrive::reset_faults() noexcept {
  enable_requested_ = false;
  quick_stop_requested_ = false;
  reset_requested_ = true;
  set_zero_torque();
}

// [RT]
void GripperDrive::quick_stop_all() noexcept {
  enable_requested_ = false;
  reset_requested_ = false;
  quick_stop_requested_ = true;
  set_zero_torque();
}

// [RT]
void GripperDrive::clear_reset_request() noexcept {
  reset_requested_ = false;
  quick_stop_requested_ = false;
}

// [RT]
void GripperDrive::set_torque(int16_t up_torque_permil, int16_t down_torque_permil) noexcept {
  cmd_torque_permil_[kUpJaw] =
      std::clamp<int16_t>(up_torque_permil, static_cast<int16_t>(-kMaxTorquePermil),
                          kMaxTorquePermil);
  cmd_torque_permil_[kDownJaw] =
      std::clamp<int16_t>(down_torque_permil, static_cast<int16_t>(-kMaxTorquePermil),
                          kMaxTorquePermil);
}

// [RT]
void GripperDrive::set_zero_torque() noexcept {
  cmd_torque_permil_[kUpJaw] = 0;
  cmd_torque_permil_[kDownJaw] = 0;
}

// [RT]
void GripperDrive::write_outputs(
    std::array<hal::DriveOutput, kNumGripperJaws>& outputs) noexcept {
  const bool can_drive_torque = enable_requested_ && !quick_stop_requested_ && all_ready_;
  for (std::size_t i = 0; i < kNumGripperJaws; ++i) {
    outputs[i] = hal::DriveOutput{};
    outputs[i].target_pos_pulses = last_inputs_[i].actual_pos_pulses;
    axes_[i].step(last_inputs_[i], enable_requested_, reset_requested_, quick_stop_requested_,
                  outputs[i], hal::OpMode::CyclicSyncTorque);
    outputs[i].target_torque_permil =
        can_drive_torque ? cmd_torque_permil_[i] : static_cast<int16_t>(0);
  }
}

}  // namespace rcs::gripper
