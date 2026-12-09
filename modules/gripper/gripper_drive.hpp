#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "core/types.hpp"
#include "hardware/drive_io.hpp"
#include "hardware/ds402.hpp"
#include "modules/gripper/gripper_module.hpp"

namespace rcs::gripper {

// Dual-jaw (ZHUA1 upper, ZHUA2 lower) CiA 402 CST torque-mode drive boundary layer.
class GripperDrive {
 public:
  static constexpr std::size_t kUpJaw = 0;
  static constexpr std::size_t kDownJaw = 1;

  void init() noexcept;

  // [RT] Decode dual-jaw TxPDOs and update online/fault/OperationEnabled status.
  void read_feedback(const std::array<hal::DriveInput, kNumGripperJaws>& inputs) noexcept;

  // [RT] Drive lifecycle requests (applied on next write_outputs).
  void enable_all() noexcept;
  void disable_all() noexcept;
  void reset_faults() noexcept;
  void quick_stop_all() noexcept;
  void clear_reset_request() noexcept;

  // [RT] Command per-jaw torque in per-mil of rated torque (clamped to +/-kMaxTorquePermil).
  void set_torque(int16_t up_torque_permil, int16_t down_torque_permil) noexcept;
  void set_zero_torque() noexcept;

  // [RT] Step CiA 402 state machines in CST mode and emit safe RxPDO outputs.
  //      Non-zero torque is emitted ONLY when enabled, not quick-stopping, and both jaws are ready.
  void write_outputs(std::array<hal::DriveOutput, kNumGripperJaws>& outputs) noexcept;

  // [RT]
  bool all_ready() const noexcept { return all_ready_; }
  // [RT]
  bool any_op_enabled() const noexcept { return any_op_enabled_; }
  // [RT]
  bool any_fault() const noexcept { return any_fault_; }
  // [RT]
  bool any_offline() const noexcept { return any_offline_; }
  // [RT]
  bool has_drive_fault() const noexcept { return any_offline_ || any_fault_; }
  // [RT]
  bool enable_requested() const noexcept { return enable_requested_; }
  // [RT]
  bool reset_requested() const noexcept { return reset_requested_; }
  // [RT]
  bool quick_stop_requested() const noexcept { return quick_stop_requested_; }

  // [RT]
  int32_t actual_pos_pulses(std::size_t jaw_idx) const noexcept {
    return (jaw_idx < kNumGripperJaws) ? last_inputs_[jaw_idx].actual_pos_pulses : 0;
  }
  // [RT]
  int16_t actual_torque_permil(std::size_t jaw_idx) const noexcept {
    return (jaw_idx < kNumGripperJaws) ? last_inputs_[jaw_idx].actual_torque_permil : int16_t{0};
  }
  // [RT]
  int16_t target_torque_permil(std::size_t jaw_idx) const noexcept {
    return (jaw_idx < kNumGripperJaws) ? cmd_torque_permil_[jaw_idx] : int16_t{0};
  }
  // [RT]
  hal::Ds402State axis_state(std::size_t jaw_idx) const noexcept {
    return (jaw_idx < kNumGripperJaws) ? axes_[jaw_idx].state() : hal::Ds402State::Unknown;
  }
  // [RT]
  hal::OpMode op_mode_display(std::size_t jaw_idx) const noexcept {
    return (jaw_idx < kNumGripperJaws)
               ? static_cast<hal::OpMode>(last_inputs_[jaw_idx].op_mode_display)
               : hal::OpMode::None;
  }

 private:
  std::array<hal::Ds402Axis, kNumGripperJaws> axes_{};
  std::array<hal::DriveInput, kNumGripperJaws> last_inputs_{};
  std::array<int16_t, kNumGripperJaws> cmd_torque_permil_{0, 0};

  bool all_ready_ = false;
  bool any_op_enabled_ = false;
  bool any_fault_ = false;
  bool any_offline_ = false;

  bool enable_requested_ = false;
  bool reset_requested_ = false;
  bool quick_stop_requested_ = false;
};

}  // namespace rcs::gripper
