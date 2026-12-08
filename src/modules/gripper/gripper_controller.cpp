#include "modules/gripper/gripper_controller.hpp"

#include <algorithm>
#include <cmath>

namespace rcs::gripper {

bool GripperController::init(const GripperHwConfigPod& config) noexcept {
  if (!config.is_valid()) {
    return false;
  }
  config_ = config;
  drive_.init();
  state_ = GripperState::Disabled;
  error_code_ = ErrorCode::None;
  seen_online_ = false;
  active_torque_permil_ = 0;
  enable_wait_cycles_ = 0;
  feedback_seq_ = 0;
  feedback_ = GripperStatePod{};
  return true;
}

// [RT]
ErrorCode GripperController::apply_config(const GripperHwConfigPod& config) noexcept {
  if (!config.is_valid()) {
    return ErrorCode::InvalidCmd;
  }
  if (state_ == GripperState::Opening || state_ == GripperState::Closing) {
    return ErrorCode::InvalidCmd;
  }
  config_ = config;
  return ErrorCode::None;
}

// [RT]
ErrorCode GripperController::apply_command(const GripperCommandPod& cmd) noexcept {
  switch (cmd.action) {
    case GripperAction::None:
      return ErrorCode::None;

    case GripperAction::Enable:
      if (state_ == GripperState::Error) {
        return ErrorCode::MotorFault;
      }
      if (drive_.any_offline()) {
        return ErrorCode::EthercatFault;
      }
      if (state_ == GripperState::Disabled) {
        drive_.enable_all();
        active_torque_permil_ = 0;
        enable_wait_cycles_ = 0;
        state_ = GripperState::Enabling;
      }
      return ErrorCode::None;

    case GripperAction::Disable:
      drive_.disable_all();
      active_torque_permil_ = 0;
      if (state_ != GripperState::Error) {
        error_code_ = ErrorCode::None;
        state_ = GripperState::Disabled;
      }
      return ErrorCode::None;

    case GripperAction::ResetFault:
      if (state_ == GripperState::Error) {
        drive_.reset_faults();
        active_torque_permil_ = 0;
      }
      return ErrorCode::None;

    case GripperAction::Stop:
      if (state_ == GripperState::Opening || state_ == GripperState::Closing) {
        active_torque_permil_ = 0;
        drive_.set_zero_torque();
        state_ = GripperState::Idle;
      }
      return ErrorCode::None;

    case GripperAction::Open: {
      if (state_ == GripperState::Disabled || state_ == GripperState::Enabling) {
        return ErrorCode::NotEnabled;
      }
      if (state_ == GripperState::Error) {
        return ErrorCode::MotorFault;
      }
      int16_t torque = config_.torque_open_permil;
      if (cmd.target_torque_permil != 0) {
        const bool same_polarity =
            (cmd.target_torque_permil > 0) == (config_.torque_open_permil > 0);
        if (!same_polarity || cmd.target_torque_permil < -kMaxTorquePermil ||
            cmd.target_torque_permil > kMaxTorquePermil) {
          return ErrorCode::InvalidCmd;
        }
        torque = cmd.target_torque_permil;
      }
      active_torque_permil_ = torque;
      state_ = GripperState::Opening;
      return ErrorCode::None;
    }

    case GripperAction::Close: {
      if (state_ == GripperState::Disabled || state_ == GripperState::Enabling) {
        return ErrorCode::NotEnabled;
      }
      if (state_ == GripperState::Error) {
        return ErrorCode::MotorFault;
      }
      int16_t torque = config_.torque_close_permil;
      if (cmd.target_torque_permil != 0) {
        const bool same_polarity =
            (cmd.target_torque_permil > 0) == (config_.torque_close_permil > 0);
        if (!same_polarity || cmd.target_torque_permil < -kMaxTorquePermil ||
            cmd.target_torque_permil > kMaxTorquePermil) {
          return ErrorCode::InvalidCmd;
        }
        torque = cmd.target_torque_permil;
      }
      active_torque_permil_ = torque;
      state_ = GripperState::Closing;
      return ErrorCode::None;
    }
  }
  return ErrorCode::InvalidCmd;
}

// [RT]
double GripperController::compute_open_degree_pct(int32_t actual_pulses,
                                                  int32_t closed_pulses,
                                                  int32_t open_pulses) noexcept {
  const int64_t range = static_cast<int64_t>(open_pulses) - static_cast<int64_t>(closed_pulses);
  if (range == 0) {
    return 0.0;
  }
  const int64_t offset = static_cast<int64_t>(actual_pulses) - static_cast<int64_t>(closed_pulses);
  const double pct = (static_cast<double>(offset) / static_cast<double>(range)) * 100.0;
  if (!std::isfinite(pct)) {
    return 0.0;
  }
  return std::clamp(pct, 0.0, 100.0);
}

// [RT]
void GripperController::cycle_update(uint64_t now_ns,
                                     ClockDomain clock_domain,
                                     const std::array<hal::DriveInput, kNumGripperJaws>& inputs,
                                     std::array<hal::DriveOutput, kNumGripperJaws>& outputs) noexcept {
  // 1. Read dual-jaw TxPDOs and evaluate per-jaw open-degree limits.
  drive_.read_feedback(inputs);

  const double open_up_pct = compute_open_degree_pct(drive_.actual_pos_pulses(kUpJaw),
                                                     config_.up_pulse_closed,
                                                     config_.up_pulse_open);
  const double open_down_pct = compute_open_degree_pct(drive_.actual_pos_pulses(kDownJaw),
                                                       config_.down_pulse_closed,
                                                       config_.down_pulse_open);

  const auto pct_max = static_cast<double>(config_.percent_max);
  const auto pct_min = static_cast<double>(config_.percent_min);
  const bool up_at_open = (open_up_pct >= pct_max);
  const bool down_at_open = (open_down_pct >= pct_max);
  const bool up_at_close = (open_up_pct <= pct_min);
  const bool down_at_close = (open_down_pct <= pct_min);
  const bool fully_open = up_at_open && down_at_open;
  const bool fully_closed = up_at_close && down_at_close;

  if (!drive_.any_offline()) {
    seen_online_ = true;
  }

  if (drive_.any_offline() && state_ != GripperState::Error &&
      (seen_online_ || state_ != GripperState::Disabled)) {
    enter_error(ErrorCode::EthercatFault);
  } else if ((drive_.any_fault() && state_ != GripperState::Error) ||
             ((state_ == GripperState::Idle || state_ == GripperState::Opening ||
               state_ == GripperState::Closing) &&
              !drive_.all_ready())) {
    enter_error(ErrorCode::MotorFault);
  }

  // 2. Advance gripper state machine and compute per-jaw CST torque commands.
  drive_.set_zero_torque();

  switch (state_) {
    case GripperState::Disabled:
      break;

    case GripperState::Enabling:
      if (drive_.all_ready()) {
        enable_wait_cycles_ = 0;
        error_code_ = ErrorCode::None;
        state_ = GripperState::Idle;
      } else {
        ++enable_wait_cycles_;
        if (enable_wait_cycles_ >= config_.enable_timeout_cycles) {
          enter_error(ErrorCode::CommTimeout);
        }
      }
      break;

    case GripperState::Idle:
      active_torque_permil_ = 0;
      break;

    case GripperState::Opening:
      if (fully_open) {
        active_torque_permil_ = 0;
        state_ = GripperState::Idle;
      } else {
        // Per-jaw limit guard prevents stalling a jaw that reaches percent_max earlier.
        const int16_t up_torque = up_at_open ? static_cast<int16_t>(0) : active_torque_permil_;
        const int16_t down_torque = down_at_open ? static_cast<int16_t>(0) : active_torque_permil_;
        drive_.set_torque(up_torque, down_torque);
      }
      break;

    case GripperState::Closing:
      if (fully_closed) {
        active_torque_permil_ = 0;
        state_ = GripperState::Idle;
      } else {
        const int16_t up_torque = up_at_close ? static_cast<int16_t>(0) : active_torque_permil_;
        const int16_t down_torque = down_at_close ? static_cast<int16_t>(0) : active_torque_permil_;
        drive_.set_torque(up_torque, down_torque);
      }
      break;

    case GripperState::Error:
      active_torque_permil_ = 0;
      if (drive_.reset_requested() && !drive_.has_drive_fault()) {
        drive_.clear_reset_request();
        error_code_ = ErrorCode::None;
        state_ = GripperState::Disabled;
      }
      break;
  }

  // 3. Step CiA 402 state machines and emit CST RxPDO outputs via GripperDrive.
  drive_.write_outputs(outputs);

  // 4. Populate immutable feedback snapshot for SeqLock publication.
  const bool enabled_state = (state_ == GripperState::Idle || state_ == GripperState::Opening ||
                              state_ == GripperState::Closing);
  feedback_.header.seq = ++feedback_seq_;
  feedback_.header.stamp_ns = now_ns;
  feedback_.header.clock_domain = clock_domain;
  feedback_.header.valid = true;
  feedback_.state = state_;
  feedback_.error_code = error_code_;
  feedback_.enabled = enabled_state;
  feedback_.busy = (state_ == GripperState::Opening || state_ == GripperState::Closing);
  feedback_.fully_open = fully_open;
  feedback_.fully_closed = fully_closed;
  feedback_.open_degree_up_pct = open_up_pct;
  feedback_.open_degree_down_pct = open_down_pct;
  feedback_.actual_torque_up_permil = static_cast<double>(drive_.actual_torque_permil(kUpJaw));
  feedback_.actual_torque_down_permil = static_cast<double>(drive_.actual_torque_permil(kDownJaw));
  feedback_.position_m = 0.005 * (open_up_pct + open_down_pct);
  feedback_.force_n = 0.5 * (feedback_.actual_torque_up_permil + feedback_.actual_torque_down_permil);
}

// [RT]
void GripperController::enter_error(ErrorCode code) noexcept {
  error_code_ = code;
  drive_.quick_stop_all();
  active_torque_permil_ = 0;
  state_ = GripperState::Error;
}

}  // namespace rcs::gripper
