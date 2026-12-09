#pragma once

#include <array>
#include <cstdint>

#include "core/types.hpp"
#include "hardware/drive_io.hpp"
#include "modules/gripper/gripper_drive.hpp"
#include "modules/gripper/gripper_module.hpp"

namespace rcs::gripper {

// High-level dual-jaw CST gripper orchestrator: state machine, per-jaw open-degree
// limit guards, and feedback packaging coordinating GripperDrive.
class GripperController {
 public:
  static constexpr std::size_t kUpJaw = GripperDrive::kUpJaw;
  static constexpr std::size_t kDownJaw = GripperDrive::kDownJaw;

  bool init(const GripperHwConfigPod& config = make_default_gripper_config()) noexcept;

  // [RT] Runtime calibration update (rejected while actively Opening/Closing or invalid).
  ErrorCode apply_config(const GripperHwConfigPod& config) noexcept;

  // [RT] Submit a validated RPC command from the non-RT gateway queue.
  ErrorCode apply_command(const GripperCommandPod& cmd) noexcept;

  // [RT] Execute one 1 ms control cycle in CST torque mode. Zero alloc, zero locks, zero syscalls.
  void cycle_update(uint64_t now_ns,
                    ClockDomain clock_domain,
                    const std::array<hal::DriveInput, kNumGripperJaws>& inputs,
                    std::array<hal::DriveOutput, kNumGripperJaws>& outputs) noexcept;

  // [RT]
  const GripperStatePod& feedback() const noexcept { return feedback_; }
  // [RT]
  GripperState state() const noexcept { return state_; }
  // [RT]
  ErrorCode error_code() const noexcept { return error_code_; }
  // [RT]
  const GripperHwConfigPod& config() const noexcept { return config_; }
  // [RT]
  const GripperDrive& drive() const noexcept { return drive_; }

  // [RT] Convert raw jaw encoder pulses to clamped 0..100% open degree.
  static double compute_open_degree_pct(int32_t actual_pulses,
                                        int32_t closed_pulses,
                                        int32_t open_pulses) noexcept;

 private:
  // [RT]
  void enter_error(ErrorCode code) noexcept;

  GripperHwConfigPod config_{};
  GripperDrive drive_{};

  GripperState state_ = GripperState::Disabled;
  ErrorCode error_code_ = ErrorCode::None;
  bool seen_online_ = false;

  int16_t active_torque_permil_ = 0;
  uint32_t enable_wait_cycles_ = 0;
  uint64_t feedback_seq_ = 0;

  GripperStatePod feedback_{};
};

}  // namespace rcs::gripper
