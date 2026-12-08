#pragma once

#include <cstdint>

#include "core/types.hpp"

namespace rcs::gripper {

inline constexpr int16_t kMaxTorquePermil = 3000;

enum class GripperState : uint8_t {
  Disabled = 0,
  Enabling = 1,
  Idle = 2,
  Opening = 3,
  Closing = 4,
  Error = 5,
};

enum class GripperAction : uint8_t {
  None = 0,
  Enable = 1,
  Disable = 2,
  ResetFault = 3,
  Open = 4,
  Close = 5,
  Stop = 6,
};

// Runtime hardware calibration parameters ported from TwinCAT GripperHwConfig.
struct GripperHwConfigPod {
  int32_t up_pulse_closed = -2211918;
  int32_t up_pulse_open = 0;
  int32_t down_pulse_closed = -3042611;
  int32_t down_pulse_open = -781760;
  int16_t percent_min = 5;
  int16_t percent_max = 90;
  int16_t torque_open_permil = 1000;
  int16_t torque_close_permil = -1000;
  uint32_t enable_timeout_cycles = kEnableTimeoutCycles;

  constexpr bool is_valid() const noexcept {
    if (up_pulse_open == up_pulse_closed || down_pulse_open == down_pulse_closed) {
      return false;
    }
    if (percent_min < 0 || percent_max > 100 || percent_min >= percent_max) {
      return false;
    }
    if (torque_open_permil == 0 || torque_open_permil < -kMaxTorquePermil ||
        torque_open_permil > kMaxTorquePermil) {
      return false;
    }
    if (torque_close_permil == 0 || torque_close_permil < -kMaxTorquePermil ||
        torque_close_permil > kMaxTorquePermil) {
      return false;
    }
    // Open and close torques must have opposite signs to drive the jaws in opposite directions.
    const bool opposite_signs =
        (torque_open_permil > 0 && torque_close_permil < 0) ||
        (torque_open_permil < 0 && torque_close_permil > 0);
    if (!opposite_signs) {
      return false;
    }
    return enable_timeout_cycles > 0;
  }
};

constexpr GripperHwConfigPod make_default_gripper_config() noexcept {
  return GripperHwConfigPod{};
}

// Published on topic "state/gripper".
struct GripperStatePod {
  MsgHeaderPod header{};
  GripperState state = GripperState::Disabled;
  ErrorCode error_code = ErrorCode::None;
  bool enabled = false;
  bool busy = false;
  bool fully_open = false;
  bool fully_closed = false;
  double open_degree_up_pct = 0.0;
  double open_degree_down_pct = 0.0;
  double actual_torque_up_permil = 0.0;
  double actual_torque_down_permil = 0.0;
  // Backward-compatible summary fields (average normalized opening [0..1] and torque).
  double position_m = 0.0;
  double force_n = 0.0;
};

struct GripperCommandPod {
  uint64_t request_id = 0;
  GripperAction action = GripperAction::None;
  // Optional override torque in per-mil; 0 uses default from GripperHwConfigPod.
  int16_t target_torque_permil = 0;
};

constexpr const char* gripper_state_name(GripperState state) noexcept {
  switch (state) {
    case GripperState::Disabled:
      return "DISABLED";
    case GripperState::Enabling:
      return "ENABLING";
    case GripperState::Idle:
      return "IDLE";
    case GripperState::Opening:
      return "OPENING";
    case GripperState::Closing:
      return "CLOSING";
    case GripperState::Error:
      return "ERROR";
  }
  return "UNKNOWN";
}

}  // namespace rcs::gripper
