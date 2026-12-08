#include "modules/arm/arm_controller.hpp"

namespace rcs::arm {

namespace {

constexpr bool is_auto_completing_mode(MotionMode mode) noexcept {
  return mode == MotionMode::Sequential || mode == MotionMode::FirmwareRuckig ||
         mode == MotionMode::Buffer || mode == MotionMode::RingBuffer;
}

}  // namespace

bool ArmController::init(const ArmParameters& params, WatchdogConfig watchdog_cfg) noexcept {
  if (!is_valid_arm_parameters(params)) {
    return false;
  }
  if (!drive_.init(params) || !motion_.init(params)) {
    return false;
  }

  params_ = params;
  watchdog_.set_config(watchdog_cfg);
  watchdog_.disarm();
  indicator_.init(params_.indicator_blink_hz, params_.cycle_time_s);

  state_ = ArmState::Disabled;
  error_code_ = ErrorCode::None;
  seen_online_ = false;
  io_16_output_ = 0;
  enable_wait_cycles_ = 0;
  feedback_seq_ = 0;
  feedback_ = ArmFeedbackPod{};
  return true;
}

// [RT]
ErrorCode ArmController::apply_config(const ArmParameters& params) noexcept {
  if (state_ != ArmState::Disabled || !is_valid_arm_parameters(params)) {
    return ErrorCode::InvalidCmd;
  }
  const ErrorCode drive_err = drive_.apply_config(params);
  if (drive_err != ErrorCode::None) {
    return drive_err;
  }
  const ErrorCode motion_err = motion_.apply_config(params);
  if (motion_err != ErrorCode::None) {
    (void)drive_.apply_config(params_);
    return motion_err;
  }

  params_ = params;
  params_.offline_buffer_capacity = motion_.offline_buffer_capacity();
  indicator_.init(params_.indicator_blink_hz, params_.cycle_time_s);
  return ErrorCode::None;
}

// [RT]
void ArmController::feed_heartbeat(uint64_t now_ns) noexcept { watchdog_.feed_heartbeat(now_ns); }

// [RT]
ErrorCode ArmController::begin_buffer_upload(std::size_t total_points) noexcept {
  if (state_ == ArmState::Moving && motion_.active_mode() == MotionMode::Buffer) {
    return ErrorCode::InvalidCmd;
  }
  return motion_.begin_buffer_upload(total_points);
}

// [RT]
ErrorCode ArmController::append_buffer_chunk(std::size_t start_index,
                                             std::span<const TrajectoryPointPod> points) noexcept {
  if (state_ == ArmState::Moving && motion_.active_mode() == MotionMode::Buffer) {
    return ErrorCode::InvalidCmd;
  }
  return motion_.append_buffer_chunk(start_index, points);
}

// [RT]
ErrorCode ArmController::load_offline_buffer(std::span<const TrajectoryPointPod> points) noexcept {
  if (state_ == ArmState::Moving && motion_.active_mode() == MotionMode::Buffer) {
    return ErrorCode::InvalidCmd;
  }
  return motion_.load_offline_buffer(points);
}

// [RT]
ErrorCode ArmController::append_ring_buffer(std::span<const TrajectoryPointPod> points,
                                            uint64_t now_ns) noexcept {
  const ErrorCode err = motion_.append_ring_buffer(points);
  if (err != ErrorCode::None) {
    return err;
  }
  if (state_ == ArmState::Moving && motion_.active_mode() == MotionMode::RingBuffer) {
    watchdog_.feed_stream(now_ns);
  }
  return ErrorCode::None;
}

// [RT]
void ArmController::clear_ring_buffer_tail(uint32_t keep_points) noexcept {
  motion_.clear_ring_buffer_tail(keep_points);
}

// [RT]
void ArmController::clear_ring_buffer() noexcept { motion_.clear_ring_buffer(); }

// [RT]
ErrorCode ArmController::apply_command(const ArmCommandPod& cmd, uint64_t now_ns) noexcept {
  watchdog_.feed_heartbeat(now_ns);

  switch (cmd.action) {
    case ArmAction::None:
      return ErrorCode::None;

    case ArmAction::Enable:
      if (state_ == ArmState::Error) {
        return ErrorCode::MotorFault;
      }
      if (drive_.any_offline()) {
        return ErrorCode::EthercatFault;
      }
      if (state_ == ArmState::Disabled) {
        drive_.enable_all();
        enable_wait_cycles_ = 0;
        state_ = ArmState::EnableWait;
      }
      return ErrorCode::None;

    case ArmAction::Disable:
      drive_.disable_all();
      motion_.set_stream_starving(false);
      motion_.hold_current_position(true);
      watchdog_.disarm();
      if (state_ != ArmState::Error) {
        error_code_ = ErrorCode::None;
        state_ = ArmState::Disabled;
      }
      return ErrorCode::None;

    case ArmAction::ResetFault:
      if (state_ == ArmState::Error) {
        // Keep error_code_ intact until cycle_update confirms all drives are online and fault-free.
        drive_.reset_faults();
        watchdog_.disarm();
      }
      return ErrorCode::None;

    case ArmAction::Pause:
      if (state_ == ArmState::Moving) {
        motion_.hold_current_position(false);
        watchdog_.disarm_stream();
        state_ = ArmState::Paused;
      }
      return ErrorCode::None;

    case ArmAction::Resume:
      if (state_ == ArmState::Paused) {
        if (error_code_ == ErrorCode::WatchdogTimeout) {
          error_code_ = ErrorCode::None;
        }
        motion_.set_stream_starving(false);
        motion_.hold_current_position(false);
        state_ = ArmState::Idle;
      }
      return ErrorCode::None;

    case ArmAction::Stop:
      if (state_ == ArmState::Moving || state_ == ArmState::Paused) {
        motion_.set_stream_starving(false);
        motion_.hold_current_position(true);
        watchdog_.disarm_stream();
        if (error_code_ == ErrorCode::WatchdogTimeout) {
          error_code_ = ErrorCode::None;
        }
        state_ = ArmState::Idle;
      }
      return ErrorCode::None;

    case ArmAction::Move: {
      const MotionMode current_mode = motion_.active_mode();
      const bool can_override_in_flight =
          (state_ == ArmState::Moving) &&
          ((cmd.mode == MotionMode::Override && current_mode == MotionMode::Override) ||
           (cmd.mode == MotionMode::FirmwareRuckig && current_mode == MotionMode::FirmwareRuckig) ||
           (cmd.mode == MotionMode::Streaming && current_mode == MotionMode::Streaming));

      if (state_ != ArmState::Idle && !can_override_in_flight) {
        return (state_ == ArmState::Disabled || state_ == ArmState::EnableWait)
                   ? ErrorCode::NotEnabled
                   : ErrorCode::InvalidCmd;
      }

      ErrorCode err = ErrorCode::InvalidCmd;
      switch (cmd.mode) {
        case MotionMode::Sequential:
          err = motion_.plan_ptp(cmd.target_pos_si, cmd.vel_scale_ratio, cmd.traj_type,
                                 cmd.target_count);
          break;
        case MotionMode::Override:
          err = motion_.plan_override(cmd.target_pos_si, cmd.vel_scale_ratio, cmd.target_count);
          if (err == ErrorCode::None) {
            watchdog_.feed_stream(now_ns);
          }
          break;
        case MotionMode::FirmwareRuckig:
          err = motion_.plan_ruckig(cmd.target_pos_si, cmd.vel_scale_ratio, cmd.target_count);
          break;
        case MotionMode::Streaming:
          err = motion_.push_stream_target(cmd.target_pos_si, cmd.vel_scale_ratio,
                                           cmd.target_count);
          if (err == ErrorCode::None) {
            watchdog_.feed_stream(now_ns);
          }
          break;
        case MotionMode::Buffer:
          err = motion_.start_offline_buffer();
          break;
        case MotionMode::RingBuffer:
          err = motion_.start_ring_buffer();
          if (err == ErrorCode::None) {
            watchdog_.feed_stream(now_ns);
          }
          break;
      }

      if (err != ErrorCode::None) {
        return err;
      }
      state_ = ArmState::Moving;
      return ErrorCode::None;
    }
  }
  return ErrorCode::InvalidCmd;
}

// [RT]
ErrorCode ArmController::apply_stream_target(const ArmStreamTargetPod& target,
                                             uint64_t now_ns) noexcept {
  if (state_ == ArmState::Disabled || state_ == ArmState::EnableWait) {
    return ErrorCode::NotEnabled;
  }
  if (state_ != ArmState::Idle &&
      !(state_ == ArmState::Moving && motion_.active_mode() == MotionMode::Streaming)) {
    return ErrorCode::InvalidCmd;
  }

  const ErrorCode err = motion_.push_stream_target(target.target_pos_si, 1.0, target.target_count);
  if (err != ErrorCode::None) {
    return err;
  }

  watchdog_.feed_stream(now_ns);
  state_ = ArmState::Moving;
  return ErrorCode::None;
}

// [RT]
void ArmController::cycle_update(uint64_t now_ns,
                                 ClockDomain clock_domain,
                                 const std::array<hal::DriveInput, kMaxJoints>& inputs,
                                 std::array<hal::DriveOutput, kMaxJoints>& outputs) noexcept {
  // 1. Read drive TxPDOs into SI units and inspect drive health/DS402 states.
  drive_.read_feedback(inputs);
  if (!drive_.any_offline()) {
    seen_online_ = true;
  }

  // Wait cleanly in Disabled until EtherCAT first reaches OP; once online (or in any
  // active state), any drive drop-out immediately latches EthercatFault + QuickStop.
  if (drive_.any_offline() && state_ != ArmState::Error &&
      (seen_online_ || state_ != ArmState::Disabled)) {
    enter_error(ErrorCode::EthercatFault);
  } else if ((drive_.any_fault() && state_ != ArmState::Error) ||
             ((state_ == ArmState::Idle || state_ == ArmState::Moving ||
               state_ == ArmState::Paused) &&
              !drive_.all_op_enabled())) {
    // Drive fault or unexpected drive drop-out (e.g., STO/E-Stop): fail-safe to Error.
    enter_error(ErrorCode::MotorFault);
  }

  // 2. Check graded watchdog timeouts on active states.
  if (state_ != ArmState::Disabled && state_ != ArmState::Error) {
    const WatchdogStatus wd = watchdog_.check(now_ns, state_, motion_.active_mode());
    if (wd == WatchdogStatus::StreamTimeout || wd == WatchdogStatus::OverrideTimeout) {
      // Controlled fail-safe hold: freeze target at current command and transition to PAUSED.
      motion_.hold_current_position(false);
      motion_.set_stream_starving(true);
      watchdog_.disarm_stream();
      error_code_ = ErrorCode::WatchdogTimeout;
      state_ = ArmState::Paused;
    } else if (wd == WatchdogStatus::HeartbeatTimeout) {
      enter_error(ErrorCode::WatchdogTimeout);
    }
  }

  // 3. Advance high-level arm state machine BEFORE emitting CiA 402 outputs so any fault
  //    triggered in this cycle immediately emits QuickStop + actual_pos_pulses in the same cycle.
  bool in_position = false;
  bool motion_active = false;

  switch (state_) {
    case ArmState::Disabled:
      motion_.sync_to_actual(drive_.actual_pos_si());
      break;

    case ArmState::EnableWait:
      motion_.sync_to_actual(drive_.actual_pos_si());
      if (drive_.all_op_enabled()) {
        enable_wait_cycles_ = 0;
        error_code_ = ErrorCode::None;
        state_ = ArmState::Idle;
        in_position = true;
      } else {
        ++enable_wait_cycles_;
        if (enable_wait_cycles_ >= params_.enable_timeout_cycles) {
          enter_error(ErrorCode::CommTimeout);
        }
      }
      break;

    case ArmState::Idle:
      in_position = true;
      break;

    case ArmState::Paused:
      break;

    case ArmState::Moving: {
      MotionOutput m_out{};
      const ErrorCode m_err = motion_.update(params_.cycle_time_s, m_out);
      if (m_err != ErrorCode::None) {
        enter_error(m_err);
        break;
      }
      if (motion_.active_mode() == MotionMode::RingBuffer && m_out.ring_buffer_fed) {
        watchdog_.feed_stream(now_ns);
      }
      motion_active = m_out.active;
      in_position = m_out.in_position;

      if (is_auto_completing_mode(motion_.active_mode()) && m_out.completed) {
        watchdog_.disarm_stream();
        state_ = ArmState::Idle;
        motion_active = false;
      }
      break;
    }

    case ArmState::Error:
      motion_.sync_to_actual(drive_.actual_pos_si());
      if (drive_.reset_requested() && !drive_.has_drive_fault()) {
        drive_.clear_reset_request();
        error_code_ = ErrorCode::None;
        state_ = ArmState::Disabled;
      }
      break;
  }

  // 4. Step CiA 402 state machines and write SI commands via ArmDrive (with following-error guard).
  const bool active_drive_state =
      (state_ == ArmState::Idle || state_ == ArmState::Moving || state_ == ArmState::Paused);
  if (active_drive_state) {
    const ErrorCode write_err = drive_.write_all_joints(motion_.cmd_pos_si(), outputs);
    if (write_err != ErrorCode::None) {
      enter_error(write_err);
      in_position = false;
      motion_active = false;
    }
  } else {
    drive_.step_ds402(outputs);
  }

  // 5. Release hardware brake only after all drives are OperationEnabled in an active state,
  //    and update RGB/buzzer status indicator into IO_16 without disturbing brake bit 0.
  const bool enabled_state =
      (state_ == ArmState::Idle || state_ == ArmState::Moving || state_ == ArmState::Paused);
  drive_.set_brake(enabled_state);
  indicator_.update(state_, motion_active);
  io_16_output_ = drive_.brake_release() ? ArmIndicator::kBitBrake : 0U;
  indicator_.apply_to_io16(io_16_output_);

  // 6. Populate immutable feedback snapshot for non-RT SeqLock publication.
  feedback_.header.seq = ++feedback_seq_;
  feedback_.header.stamp_ns = now_ns;
  feedback_.header.clock_domain = clock_domain;
  feedback_.header.valid = true;
  feedback_.state = state_;
  feedback_.active_mode = motion_.active_mode();
  feedback_.error_code = error_code_;
  feedback_.num_joints = static_cast<uint8_t>(params_.num_joints);
  feedback_.enabled = enabled_state;
  feedback_.busy = (state_ == ArmState::Moving);
  feedback_.in_position = in_position;
  feedback_.paused = (state_ == ArmState::Paused);
  feedback_.stream_starving = motion_.is_stream_starving();
  feedback_.ring_buffer_count = motion_.ring_buffer_count();
  feedback_.actual_pos_si = drive_.actual_pos_si();
  feedback_.actual_vel_si_s = drive_.actual_vel_si_s();
  feedback_.actual_effort_si = drive_.actual_effort_si();
}

// [RT]
void ArmController::enter_error(ErrorCode code) noexcept {
  error_code_ = code;
  drive_.quick_stop_all();
  watchdog_.disarm();
  motion_.sync_to_actual(drive_.actual_pos_si());
  state_ = ArmState::Error;
}

}  // namespace rcs::arm
