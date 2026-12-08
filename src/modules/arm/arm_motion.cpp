#include "modules/arm/arm_motion.hpp"

#include <cmath>

namespace rcs::arm {

bool ArmMotion::init(const ArmParameters& params) noexcept {
  if (!is_valid_arm_parameters(params)) {
    return false;
  }

  params_ = params;
  for (std::size_t i = 0; i < kMaxJoints; ++i) {
    limits_[i] = (i < params_.num_joints) ? params_.joints[i].limit_spec() : JointLimitSpec{};
  }

  cmd_pos_si_.fill(0.0);
  cmd_vel_si_s_.fill(0.0);
  goal_pos_si_.fill(0.0);

  group_traj_.init(params_);
  online_traj_.init(params_);
  streaming_mgr_.init(params_, cmd_pos_si_);
  if (!ring_buffer_.init()) {
    return false;
  }
  if (!offline_buffer_.init(params_.offline_buffer_capacity)) {
    return false;
  }

  active_mode_ = MotionMode::Sequential;
  active_traj_type_ = TrajectoryType::SCurve;
  vel_scale_ratio_ = 0.2;
  buffer_step_counter_ = 0;
  initialized_ = true;
  active_ = false;
  completed_ = true;
  in_position_ = true;
  streaming_initialized_ = false;
  stream_starving_ = false;
  return true;
}

// [RT]
ErrorCode ArmMotion::apply_config(const ArmParameters& params) noexcept {
  if (!initialized_ || active_ || !is_valid_arm_parameters(params)) {
    return ErrorCode::InvalidCmd;
  }
  // Invalidate buffered trajectories if joint count or soft limits changed so points
  // authored for the previous kinematics/limits cannot be played back unvalidated.
  bool invalidate_buffers = (params.num_joints != params_.num_joints);
  if (!invalidate_buffers) {
    for (std::size_t i = 0; i < params.num_joints; ++i) {
      if (params.joints[i].limit_min_si != params_.joints[i].limit_min_si ||
          params.joints[i].limit_max_si != params_.joints[i].limit_max_si) {
        invalidate_buffers = true;
        break;
      }
    }
  }

  // Keep pre-allocated offline buffer storage intact (never allocate on [RT] path).
  const std::size_t preserved_cap = offline_buffer_.capacity();
  params_ = params;
  params_.offline_buffer_capacity = preserved_cap;
  for (std::size_t i = 0; i < kMaxJoints; ++i) {
    limits_[i] = (i < params_.num_joints) ? params_.joints[i].limit_spec() : JointLimitSpec{};
  }
  for (std::size_t i = params_.num_joints; i < kMaxJoints; ++i) {
    cmd_pos_si_[i] = 0.0;
    cmd_vel_si_s_[i] = 0.0;
    goal_pos_si_[i] = 0.0;
  }
  if (invalidate_buffers) {
    offline_buffer_.clear();
    ring_buffer_.clear();
    buffer_step_counter_ = 0;
  }
  group_traj_.init(params_);
  online_traj_.init(params_);
  sync_planners_to_command();
  streaming_initialized_ = false;
  return ErrorCode::None;
}

// [RT]
ErrorCode ArmMotion::validate_target_command(const std::array<double, kMaxJoints>& target_pos_si,
                                             double vel_scale_ratio,
                                             uint8_t target_count) const noexcept {
  if (!initialized_) {
    return ErrorCode::InvalidCmd;
  }
  if (!std::isfinite(vel_scale_ratio) || vel_scale_ratio <= 0.0 || vel_scale_ratio > 1.0) {
    return ErrorCode::InvalidCmd;
  }
  if (target_count != 0U && target_count != params_.num_joints) {
    return ErrorCode::InvalidCmd;
  }
  const std::span<const double> targets(target_pos_si.data(), params_.num_joints);
  const std::span<const JointLimitSpec> lims(limits_.data(), params_.num_joints);
  return validate_joint_targets(targets, lims);
}

// [RT]
ErrorCode ArmMotion::validate_trajectory_points(
    std::span<const TrajectoryPointPod> points) const noexcept {
  if (!initialized_ || points.empty()) {
    return ErrorCode::InvalidCmd;
  }
  const std::span<const JointLimitSpec> lims(limits_.data(), params_.num_joints);
  for (const auto& pt : points) {
    if (pt.joint_count != 0U && pt.joint_count != params_.num_joints) {
      return ErrorCode::InvalidCmd;
    }
    const ErrorCode err =
        validate_joint_targets(std::span<const double>(pt.joint_pos_si.data(), params_.num_joints),
                               lims);
    if (err != ErrorCode::None) {
      return err;
    }
  }
  return ErrorCode::None;
}

// [RT]
ErrorCode ArmMotion::plan_ptp(const std::array<double, kMaxJoints>& target_pos_si,
                              double vel_scale_ratio,
                              TrajectoryType traj_type,
                              uint8_t target_count) noexcept {
  const ErrorCode err = validate_target_command(target_pos_si, vel_scale_ratio, target_count);
  if (err != ErrorCode::None) {
    return err;
  }

  active_mode_ = MotionMode::Sequential;
  active_traj_type_ = traj_type;
  vel_scale_ratio_ = vel_scale_ratio;
  for (std::size_t i = 0; i < params_.num_joints; ++i) {
    goal_pos_si_[i] = target_pos_si[i];
  }
  group_traj_.set_profile_type(active_traj_type_);
  group_traj_.plan_ptp(cmd_pos_si_, goal_pos_si_, vel_scale_ratio_,
                       active_ ? &cmd_vel_si_s_ : nullptr);

  active_ = true;
  completed_ = false;
  in_position_ = false;
  streaming_initialized_ = false;
  stream_starving_ = false;
  return ErrorCode::None;
}

// [RT]
ErrorCode ArmMotion::plan_online_mode(MotionMode mode,
                                      const std::array<double, kMaxJoints>& target_pos_si,
                                      double vel_scale_ratio,
                                      uint8_t target_count) noexcept {
  const ErrorCode err = validate_target_command(target_pos_si, vel_scale_ratio, target_count);
  if (err != ErrorCode::None) {
    return err;
  }

  const bool need_sync = (active_mode_ != mode) || !active_ || !online_traj_.is_active();
  active_mode_ = mode;
  vel_scale_ratio_ = vel_scale_ratio;
  for (std::size_t i = 0; i < params_.num_joints; ++i) {
    goal_pos_si_[i] = target_pos_si[i];
  }
  if (need_sync) {
    online_traj_.sync(cmd_pos_si_, cmd_vel_si_s_);
  }
  online_traj_.set_target(goal_pos_si_, vel_scale_ratio_);

  active_ = true;
  completed_ = false;
  in_position_ = false;
  streaming_initialized_ = false;
  stream_starving_ = false;
  return ErrorCode::None;
}

// [RT]
ErrorCode ArmMotion::plan_override(const std::array<double, kMaxJoints>& target_pos_si,
                                   double vel_scale_ratio,
                                   uint8_t target_count) noexcept {
  return plan_online_mode(MotionMode::Override, target_pos_si, vel_scale_ratio, target_count);
}

// [RT]
ErrorCode ArmMotion::plan_ruckig(const std::array<double, kMaxJoints>& target_pos_si,
                                 double vel_scale_ratio,
                                 uint8_t target_count) noexcept {
  return plan_online_mode(MotionMode::FirmwareRuckig, target_pos_si, vel_scale_ratio, target_count);
}

// [RT]
void ArmMotion::init_streaming(const std::array<double, kMaxJoints>& start_pos_si) noexcept {
  if (!initialized_) {
    return;
  }
  // Copy before zeroing cmd_pos_si_ because callers (e.g. push_stream_target) may alias cmd_pos_si_.
  const std::array<double, kMaxJoints> seed = start_pos_si;
  for (std::size_t i = 0; i < params_.num_joints; ++i) {
    if (!std::isfinite(seed[i])) {
      return;
    }
  }
  cmd_pos_si_.fill(0.0);
  goal_pos_si_.fill(0.0);
  for (std::size_t i = 0; i < params_.num_joints; ++i) {
    cmd_pos_si_[i] = seed[i];
    goal_pos_si_[i] = seed[i];
  }
  cmd_vel_si_s_.fill(0.0);
  active_mode_ = MotionMode::Streaming;
  streaming_mgr_.init(params_, cmd_pos_si_);
  streaming_initialized_ = true;
  active_ = true;
  completed_ = false;
  in_position_ = true;
  stream_starving_ = false;
}

// [RT]
ErrorCode ArmMotion::push_stream_target(const std::array<double, kMaxJoints>& target_pos_si,
                                        double vel_scale_ratio,
                                        uint8_t target_count) noexcept {
  const ErrorCode err = validate_target_command(target_pos_si, vel_scale_ratio, target_count);
  if (err != ErrorCode::None) {
    return err;
  }

  if (active_mode_ != MotionMode::Streaming || !streaming_initialized_) {
    init_streaming(cmd_pos_si_);
  }
  vel_scale_ratio_ = vel_scale_ratio;
  for (std::size_t i = 0; i < params_.num_joints; ++i) {
    goal_pos_si_[i] = target_pos_si[i];
  }
  streaming_mgr_.push_target(goal_pos_si_, vel_scale_ratio_);

  active_ = true;
  completed_ = false;
  stream_starving_ = false;
  return ErrorCode::None;
}

// [RT]
ErrorCode ArmMotion::begin_buffer_upload(std::size_t total_points) noexcept {
  if (!initialized_ || (active_ && active_mode_ == MotionMode::Buffer)) {
    return ErrorCode::InvalidCmd;
  }
  if (!offline_buffer_.begin_upload(total_points)) {
    return ErrorCode::BufferOverflow;
  }
  return ErrorCode::None;
}

// [RT]
ErrorCode ArmMotion::append_buffer_chunk(std::size_t start_index,
                                         std::span<const TrajectoryPointPod> points) noexcept {
  if (!initialized_ || (active_ && active_mode_ == MotionMode::Buffer)) {
    return ErrorCode::InvalidCmd;
  }
  const ErrorCode err = validate_trajectory_points(points);
  if (err != ErrorCode::None) {
    return err;
  }
  if (!offline_buffer_.write_chunk(start_index, points)) {
    return ErrorCode::BufferOverflow;
  }
  return ErrorCode::None;
}

// [RT]
ErrorCode ArmMotion::load_offline_buffer(std::span<const TrajectoryPointPod> points) noexcept {
  if (!initialized_ || (active_ && active_mode_ == MotionMode::Buffer)) {
    return ErrorCode::InvalidCmd;
  }
  // Validate all points and capacity BEFORE mutating offline_buffer_ so a failed upload
  // never destroys a previously loaded valid trajectory.
  const ErrorCode val_err = validate_trajectory_points(points);
  if (val_err != ErrorCode::None) {
    return val_err;
  }
  if (points.size() > offline_buffer_.capacity()) {
    return ErrorCode::BufferOverflow;
  }
  const ErrorCode begin_err = begin_buffer_upload(points.size());
  if (begin_err != ErrorCode::None) {
    return begin_err;
  }
  return append_buffer_chunk(0, points);
}

// [RT]
ErrorCode ArmMotion::start_offline_buffer() noexcept {
  if (!initialized_ || offline_buffer_.total_points() == 0 ||
      offline_buffer_.loaded_points() < offline_buffer_.total_points()) {
    return ErrorCode::InvalidCmd;
  }
  active_mode_ = MotionMode::Buffer;
  buffer_step_counter_ = 0;
  active_ = true;
  completed_ = false;
  in_position_ = false;
  streaming_initialized_ = false;
  stream_starving_ = false;
  return ErrorCode::None;
}

// [RT]
ErrorCode ArmMotion::append_ring_buffer(std::span<const TrajectoryPointPod> points) noexcept {
  const ErrorCode err = validate_trajectory_points(points);
  if (err != ErrorCode::None) {
    return err;
  }
  if (points.size() > (ArmRingBuffer::kUsableCapacity - ring_buffer_.count())) {
    return ErrorCode::BufferOverflow;
  }
  (void)ring_buffer_.append(points);
  return ErrorCode::None;
}

// [RT]
ErrorCode ArmMotion::start_ring_buffer() noexcept {
  if (!initialized_ || ring_buffer_.is_empty()) {
    return ErrorCode::InvalidCmd;
  }
  active_mode_ = MotionMode::RingBuffer;
  streaming_mgr_.init(params_, cmd_pos_si_);
  active_ = true;
  completed_ = false;
  in_position_ = false;
  streaming_initialized_ = false;
  stream_starving_ = false;
  return ErrorCode::None;
}

// [RT]
void ArmMotion::clear_ring_buffer_tail(uint32_t keep_points) noexcept {
  ring_buffer_.clear_tail_and_keep(keep_points);
}

// [RT]
void ArmMotion::clear_ring_buffer() noexcept { ring_buffer_.clear(); }

// [RT]
ErrorCode ArmMotion::update(double dt_s, MotionOutput& out) noexcept {
  out = MotionOutput{};
  out.cmd_pos_si = cmd_pos_si_;
  out.cmd_vel_si_s.fill(0.0);
  out.active = false;
  out.completed = completed_;
  out.in_position = in_position_;
  out.ring_buffer_fed = false;

  if (!initialized_ || !std::isfinite(dt_s) || dt_s <= 0.0) {
    return ErrorCode::InvalidCmd;
  }

  if (!active_) {
    return ErrorCode::None;
  }

  std::array<double, kMaxJoints> desired_cmd = cmd_pos_si_;
  std::array<double, kMaxJoints> desired_vel{};
  bool mode_completed = false;
  bool ring_buffer_fed = false;

  switch (active_mode_) {
    case MotionMode::Sequential:
      mode_completed = group_traj_.update(dt_s, desired_cmd, desired_vel);
      break;

    case MotionMode::Override:
    case MotionMode::FirmwareRuckig:
      mode_completed = online_traj_.update(dt_s, desired_cmd, desired_vel);
      if (online_traj_.has_error()) {
        active_ = false;
        completed_ = false;
        cmd_vel_si_s_.fill(0.0);
        return ErrorCode::InvalidCmd;
      }
      break;

    case MotionMode::Streaming:
      streaming_mgr_.update(dt_s, desired_cmd, desired_vel);
      break;

    case MotionMode::Buffer: {
      TrajectoryPointPod pt{};
      if (!offline_buffer_.sample(buffer_step_counter_, pt)) {
        active_ = false;
        return ErrorCode::InvalidCmd;
      }
      desired_cmd = pt.joint_pos_si;
      goal_pos_si_ = pt.joint_pos_si;
      ++buffer_step_counter_;
      mode_completed = offline_buffer_.is_completed(buffer_step_counter_);
      break;
    }

    case MotionMode::RingBuffer: {
      TrajectoryPointPod pt{};
      const bool popped = ring_buffer_.try_pop(pt);
      if (popped) {
        streaming_mgr_.push_target(pt.joint_pos_si, 1.0);
        goal_pos_si_ = pt.joint_pos_si;
      }
      streaming_mgr_.update(dt_s, desired_cmd, desired_vel);
      bool at_end = true;
      for (std::size_t i = 0; i < params_.num_joints; ++i) {
        if (std::abs(streaming_mgr_.end_pos()[i] - desired_cmd[i]) > kInPositionTolSi) {
          at_end = false;
          break;
        }
      }
      ring_buffer_fed = popped || !at_end;
      mode_completed = ring_buffer_.is_empty() && at_end;
      break;
    }
  }

  // Final defense-in-depth safety guard: enforce soft limits and per-cycle slew limit.
  std::array<double, kMaxJoints> safe_cmd = cmd_pos_si_;
  const ErrorCode clamp_err = clamp_joint_step(
      std::span<const double>(cmd_pos_si_.data(), params_.num_joints),
      std::span<const double>(desired_cmd.data(), params_.num_joints),
      std::span<const JointLimitSpec>(limits_.data(), params_.num_joints),
      dt_s,
      std::span<double>(safe_cmd.data(), params_.num_joints));
  if (clamp_err != ErrorCode::None) {
    active_ = false;
    return clamp_err;
  }

  for (std::size_t i = 0; i < params_.num_joints; ++i) {
    cmd_vel_si_s_[i] = (safe_cmd[i] - cmd_pos_si_[i]) / dt_s;
    cmd_pos_si_[i] = safe_cmd[i];
  }

  bool in_position = true;
  for (std::size_t i = 0; i < params_.num_joints; ++i) {
    if (std::abs(goal_pos_si_[i] - cmd_pos_si_[i]) > kInPositionTolSi) {
      in_position = false;
      break;
    }
  }
  in_position_ = in_position;

  const bool finished = (active_mode_ != MotionMode::Streaming) && mode_completed && in_position;
  if (finished) {
    cmd_vel_si_s_.fill(0.0);
    active_ = false;
    completed_ = true;
  } else {
    completed_ = false;
  }

  out.cmd_pos_si = cmd_pos_si_;
  out.cmd_vel_si_s = cmd_vel_si_s_;
  out.active = active_;
  out.completed = completed_;
  out.in_position = in_position_;
  out.ring_buffer_fed = ring_buffer_fed;
  return ErrorCode::None;
}

// [RT]
void ArmMotion::sync_to_actual(const std::array<double, kMaxJoints>& actual_pos_si) noexcept {
  if (!initialized_) {
    return;
  }
  for (std::size_t i = 0; i < params_.num_joints; ++i) {
    if (std::isfinite(actual_pos_si[i])) {
      cmd_pos_si_[i] = actual_pos_si[i];
    }
  }
  for (std::size_t i = params_.num_joints; i < kMaxJoints; ++i) {
    cmd_pos_si_[i] = 0.0;
  }
  cmd_vel_si_s_.fill(0.0);
  goal_pos_si_ = cmd_pos_si_;
  buffer_step_counter_ = 0;
  active_ = false;
  completed_ = true;
  in_position_ = true;
  streaming_initialized_ = false;
  stream_starving_ = false;
  sync_planners_to_command();
}

// [RT]
void ArmMotion::hold_current_position(bool reset_buffer_counter) noexcept {
  goal_pos_si_ = cmd_pos_si_;
  cmd_vel_si_s_.fill(0.0);
  if (reset_buffer_counter) {
    buffer_step_counter_ = 0;
  }
  active_ = false;
  completed_ = true;
  in_position_ = true;
  streaming_initialized_ = false;
  sync_planners_to_command();
}

// [RT]
void ArmMotion::sync_planners_to_command() noexcept {
  group_traj_.sync(cmd_pos_si_);
  online_traj_.sync(cmd_pos_si_, cmd_vel_si_s_);
  streaming_mgr_.init(params_, cmd_pos_si_);
}

}  // namespace rcs::arm
