#pragma once

#include <cstdint>

#include "hardware/drive_io.hpp"

namespace rcs::hal {

// [RT] Decodes CiA 402 status word (0x6041) per standard bit masks.
constexpr Ds402State decode_ds402_state(uint16_t status_word) noexcept {
  const uint16_t masked_4f = status_word & 0x004FU;
  if (masked_4f == 0x0000U) {
    return Ds402State::NotReadyToSwitchOn;
  }
  if (masked_4f == 0x0040U) {
    return Ds402State::SwitchOnDisabled;
  }
  if (masked_4f == 0x000FU) {
    return Ds402State::FaultReactionActive;
  }
  if (masked_4f == 0x0008U) {
    return Ds402State::Fault;
  }

  const uint16_t masked_6f = status_word & 0x006FU;
  if (masked_6f == 0x0021U) {
    return Ds402State::ReadyToSwitchOn;
  }
  if (masked_6f == 0x0023U) {
    return Ds402State::SwitchedOn;
  }
  if (masked_6f == 0x0027U) {
    return Ds402State::OperationEnabled;
  }
  if (masked_6f == 0x0007U) {
    return Ds402State::QuickStopActive;
  }
  return Ds402State::Unknown;
}

// [RT] Computes the next CiA 402 control word for enable / disable / fault-reset transitions.
class Ds402Axis {
 public:
  // [RT]
  void step(const DriveInput& in,
            bool enable_request,
            bool reset_fault_request,
            bool quick_stop_request,
            DriveOutput& out,
            OpMode requested_op_mode = OpMode::CyclicSyncPosition) noexcept {
    state_ = decode_ds402_state(in.status_word);
    out.op_mode = static_cast<int8_t>(requested_op_mode);
    out.target_torque_permil = 0;

    if (state_ == Ds402State::Fault || state_ == Ds402State::FaultReactionActive) {
      if (reset_fault_request) {
        // CiA 402 fault reset is rising-edge triggered on bit 7. Assert bit 7 immediately on
        // cycle 0 and hold each phase for 50 cycles (50 ms at 1 kHz) so physical drives
        // reliably register the alarm-clear pulse before retrying a fresh rising edge.
        const bool assert_reset = (fault_reset_phase_ < kFaultResetHalfPeriodCycles);
        fault_reset_phase_ = static_cast<uint16_t>((fault_reset_phase_ + 1U) %
                                                   (2U * kFaultResetHalfPeriodCycles));
        out.control_word = assert_reset
                               ? static_cast<uint16_t>(Ds402Command::FaultReset)
                               : static_cast<uint16_t>(Ds402Command::DisableVoltage);
      } else {
        fault_reset_phase_ = 0;
        out.control_word = static_cast<uint16_t>(Ds402Command::DisableVoltage);
      }
      out.target_pos_pulses = in.actual_pos_pulses;
      return;
    }

    fault_reset_phase_ = 0;

    if (quick_stop_request) {
      out.control_word = static_cast<uint16_t>(Ds402Command::QuickStop);
      out.target_pos_pulses = in.actual_pos_pulses;
      return;
    }

    if (!enable_request) {
      out.control_word = static_cast<uint16_t>(Ds402Command::DisableVoltage);
      out.target_pos_pulses = in.actual_pos_pulses;
      return;
    }

    switch (state_) {
      case Ds402State::SwitchOnDisabled:
      case Ds402State::QuickStopActive:
        out.control_word = static_cast<uint16_t>(Ds402Command::Shutdown);
        out.target_pos_pulses = in.actual_pos_pulses;
        break;
      case Ds402State::ReadyToSwitchOn:
        out.control_word = static_cast<uint16_t>(Ds402Command::SwitchOn);
        out.target_pos_pulses = in.actual_pos_pulses;
        break;
      case Ds402State::SwitchedOn:
        out.control_word = static_cast<uint16_t>(Ds402Command::EnableOperation);
        out.target_pos_pulses = in.actual_pos_pulses;
        break;
      case Ds402State::OperationEnabled:
        out.control_word = static_cast<uint16_t>(Ds402Command::EnableOperation);
        break;
      case Ds402State::NotReadyToSwitchOn:
      case Ds402State::Unknown:
      default:
        out.control_word = static_cast<uint16_t>(Ds402Command::DisableVoltage);
        out.target_pos_pulses = in.actual_pos_pulses;
        break;
    }
  }

  // [RT]
  Ds402State state() const noexcept { return state_; }

  // [RT]
  bool is_operation_enabled() const noexcept { return state_ == Ds402State::OperationEnabled; }

  // [RT]
  bool is_fault() const noexcept {
    return state_ == Ds402State::Fault || state_ == Ds402State::FaultReactionActive;
  }

  static constexpr uint16_t kFaultResetHalfPeriodCycles = 50;

 private:
  Ds402State state_ = Ds402State::NotReadyToSwitchOn;
  uint16_t fault_reset_phase_ = 0;
};

}  // namespace rcs::hal
