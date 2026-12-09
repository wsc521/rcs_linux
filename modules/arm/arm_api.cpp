#include "modules/arm/arm_api.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include "core/rt_clock.hpp"

namespace rcs::arm {

namespace {

using SteadyClock = std::chrono::steady_clock;

bool timed_out(const SteadyClock::time_point& deadline) {
  return SteadyClock::now() >= deadline;
}

}  // namespace

bool ArmApi::read_feedback(ArmFeedbackPod& out) const noexcept {
  return bridge_.arm_state.try_read(out);
}

ArmFeedbackPod ArmApi::feedback() const noexcept {
  ArmFeedbackPod fb{};
  (void)bridge_.arm_state.try_read(fb);
  return fb;
}

ArmState ArmApi::state() const noexcept { return feedback().state; }

ErrorCode ArmApi::error_code() const noexcept { return feedback().error_code; }

bool ArmApi::is_enabled() const noexcept { return feedback().enabled; }

bool ArmApi::is_busy() const noexcept { return feedback().busy; }

bool ArmApi::is_in_position() const noexcept { return feedback().in_position; }

bool ArmApi::is_paused() const noexcept { return feedback().paused; }

bool ArmApi::is_stream_starving() const noexcept { return feedback().stream_starving; }

uint32_t ArmApi::ring_buffer_count() const noexcept { return feedback().ring_buffer_count; }

std::vector<double> ArmApi::positions_si() const {
  const ArmFeedbackPod fb = feedback();
  const std::size_t n = std::min<std::size_t>(fb.num_joints > 0 ? fb.num_joints : num_joints_,
                                              kMaxJoints);
  return std::vector<double>(fb.actual_pos_si.begin(),
                             fb.actual_pos_si.begin() + static_cast<std::ptrdiff_t>(n));
}

std::vector<double> ArmApi::velocities_si_s() const {
  const ArmFeedbackPod fb = feedback();
  const std::size_t n = std::min<std::size_t>(fb.num_joints > 0 ? fb.num_joints : num_joints_,
                                              kMaxJoints);
  return std::vector<double>(fb.actual_vel_si_s.begin(),
                             fb.actual_vel_si_s.begin() + static_cast<std::ptrdiff_t>(n));
}

std::vector<double> ArmApi::efforts_si() const {
  const ArmFeedbackPod fb = feedback();
  const std::size_t n = std::min<std::size_t>(fb.num_joints > 0 ? fb.num_joints : num_joints_,
                                              kMaxJoints);
  return std::vector<double>(fb.actual_effort_si.begin(),
                             fb.actual_effort_si.begin() + static_cast<std::ptrdiff_t>(n));
}

bool ArmApi::fill_target_array(std::span<const double> target_pos_si,
                               std::array<double, kMaxJoints>& out_arr,
                               uint8_t& out_count) const noexcept {
  if (target_pos_si.size() != num_joints_ || num_joints_ == 0 || num_joints_ > kMaxJoints) {
    return false;
  }
  out_arr.fill(0.0);
  for (std::size_t i = 0; i < target_pos_si.size(); ++i) {
    if (!std::isfinite(target_pos_si[i])) {
      return false;
    }
    out_arr[i] = target_pos_si[i];
  }
  out_count = static_cast<uint8_t>(target_pos_si.size());
  return true;
}

ErrorCode ArmApi::wait_for_ack(uint64_t request_id) {
  const auto deadline = SteadyClock::now() + std::chrono::milliseconds(ack_timeout_ms_);
  comm::AckPod ack{};
  while (!timed_out(deadline)) {
    while (bridge_.arm_ack_queue.try_pop(ack)) {
      if (ack.request_id == request_id) {
        return ack.ok ? ErrorCode::None : ack.error_code;
      }
    }
    std::this_thread::sleep_for(std::chrono::microseconds(250));
  }
  return ErrorCode::CommTimeout;
}

ErrorCode ArmApi::send_command_sync(ArmCommandPod& cmd) {
  std::lock_guard<std::mutex> lock(tx_mutex_);
  // Drain stale acknowledgements before pushing the new command.
  comm::AckPod stale{};
  while (bridge_.arm_ack_queue.try_pop(stale)) {
  }

  const uint64_t req_id = next_request_id_.fetch_add(1, std::memory_order_relaxed);
  cmd.request_id = req_id;
  if (!bridge_.arm_cmd_queue.try_push(cmd)) {
    return ErrorCode::BufferOverflow;
  }
  return wait_for_ack(req_id);
}

ErrorCode ArmApi::send_chunk_sync(comm::TrajectoryChunkPod& chunk) {
  std::lock_guard<std::mutex> lock(tx_mutex_);
  comm::AckPod stale{};
  while (bridge_.arm_ack_queue.try_pop(stale)) {
  }

  const uint64_t req_id = next_request_id_.fetch_add(1, std::memory_order_relaxed);
  chunk.request_id = req_id;
  if (!bridge_.arm_traj_chunk_queue.try_push(chunk)) {
    return ErrorCode::BufferOverflow;
  }
  return wait_for_ack(req_id);
}

ErrorCode ArmApi::apply_config(const ArmParameters& params) {
  if (!is_valid_arm_parameters(params)) {
    return ErrorCode::InvalidCmd;
  }
  std::lock_guard<std::mutex> lock(tx_mutex_);
  comm::AckPod stale{};
  while (bridge_.arm_ack_queue.try_pop(stale)) {
  }
  const uint64_t req_id = next_request_id_.fetch_add(1, std::memory_order_relaxed);
  comm::ArmConfigRequestPod req{};
  req.request_id = req_id;
  req.params = params;
  if (!bridge_.arm_config_queue.try_push(req)) {
    return ErrorCode::BufferOverflow;
  }
  const ErrorCode err = wait_for_ack(req_id);
  if (err == ErrorCode::None) {
    num_joints_ = params.num_joints;
  }
  return err;
}

ErrorCode ArmApi::enable(uint32_t wait_timeout_ms) {
  const uint64_t seq_before = feedback().header.seq;
  ArmCommandPod cmd{};
  cmd.action = ArmAction::Enable;
  const ErrorCode err = send_command_sync(cmd);
  if (err != ErrorCode::None) {
    return err;
  }
  if (wait_timeout_ms > 0 && !wait_for_state(ArmState::Idle, wait_timeout_ms, seq_before + 1)) {
    const ArmFeedbackPod fb = feedback();
    return (fb.error_code != ErrorCode::None) ? fb.error_code : ErrorCode::CommTimeout;
  }
  return ErrorCode::None;
}

ErrorCode ArmApi::disable(uint32_t wait_timeout_ms) {
  const uint64_t seq_before = feedback().header.seq;
  ArmCommandPod cmd{};
  cmd.action = ArmAction::Disable;
  const ErrorCode err = send_command_sync(cmd);
  if (err != ErrorCode::None) {
    return err;
  }
  if (wait_timeout_ms > 0) {
    (void)wait_for_state(ArmState::Disabled, wait_timeout_ms, seq_before + 1);
  }
  return ErrorCode::None;
}

ErrorCode ArmApi::reset_fault(uint32_t wait_timeout_ms) {
  const uint64_t seq_before = feedback().header.seq;
  ArmCommandPod cmd{};
  cmd.action = ArmAction::ResetFault;
  const ErrorCode err = send_command_sync(cmd);
  if (err != ErrorCode::None) {
    return err;
  }
  if (wait_timeout_ms > 0 && !wait_for_state(ArmState::Disabled, wait_timeout_ms, seq_before + 1)) {
    const ArmFeedbackPod fb = feedback();
    return (fb.error_code != ErrorCode::None) ? fb.error_code : ErrorCode::CommTimeout;
  }
  return ErrorCode::None;
}

ErrorCode ArmApi::stop() {
  ArmCommandPod cmd{};
  cmd.action = ArmAction::Stop;
  return send_command_sync(cmd);
}

ErrorCode ArmApi::pause() {
  ArmCommandPod cmd{};
  cmd.action = ArmAction::Pause;
  return send_command_sync(cmd);
}

ErrorCode ArmApi::resume() {
  ArmCommandPod cmd{};
  cmd.action = ArmAction::Resume;
  return send_command_sync(cmd);
}

ErrorCode ArmApi::move_ptp(std::span<const double> target_pos_si,
                           double vel_scale_ratio,
                           TrajectoryType traj_type,
                           bool wait,
                           uint32_t wait_timeout_ms) {
  ArmCommandPod cmd{};
  cmd.action = ArmAction::Move;
  cmd.mode = MotionMode::Sequential;
  cmd.traj_type = traj_type;
  cmd.vel_scale_ratio = vel_scale_ratio;
  if (!fill_target_array(target_pos_si, cmd.target_pos_si, cmd.target_count)) {
    return ErrorCode::InvalidCmd;
  }
  const uint64_t seq_before = feedback().header.seq;
  const ErrorCode err = send_command_sync(cmd);
  if (err != ErrorCode::None) {
    return err;
  }
  if (wait && !wait_until_idle(wait_timeout_ms, seq_before + 2)) {
    const ArmFeedbackPod fb = feedback();
    return (fb.error_code != ErrorCode::None) ? fb.error_code : ErrorCode::CommTimeout;
  }
  return ErrorCode::None;
}

ErrorCode ArmApi::move_ptp_scurve(std::span<const double> target_pos_si,
                                  double vel_scale_ratio,
                                  bool wait,
                                  uint32_t wait_timeout_ms) {
  return move_ptp(target_pos_si, vel_scale_ratio, TrajectoryType::SCurve, wait, wait_timeout_ms);
}

ErrorCode ArmApi::move_ptp_trapezoidal(std::span<const double> target_pos_si,
                                       double vel_scale_ratio,
                                       bool wait,
                                       uint32_t wait_timeout_ms) {
  return move_ptp(target_pos_si, vel_scale_ratio, TrajectoryType::Trapezoidal, wait,
                  wait_timeout_ms);
}

ErrorCode ArmApi::move_override(std::span<const double> target_pos_si, double vel_scale_ratio) {
  ArmCommandPod cmd{};
  cmd.action = ArmAction::Move;
  cmd.mode = MotionMode::Override;
  cmd.vel_scale_ratio = vel_scale_ratio;
  if (!fill_target_array(target_pos_si, cmd.target_pos_si, cmd.target_count)) {
    return ErrorCode::InvalidCmd;
  }
  return send_command_sync(cmd);
}

ErrorCode ArmApi::move_ruckig(std::span<const double> target_pos_si,
                              double vel_scale_ratio,
                              bool wait,
                              uint32_t wait_timeout_ms) {
  ArmCommandPod cmd{};
  cmd.action = ArmAction::Move;
  cmd.mode = MotionMode::FirmwareRuckig;
  cmd.vel_scale_ratio = vel_scale_ratio;
  if (!fill_target_array(target_pos_si, cmd.target_pos_si, cmd.target_count)) {
    return ErrorCode::InvalidCmd;
  }
  const uint64_t seq_before = feedback().header.seq;
  const ErrorCode err = send_command_sync(cmd);
  if (err != ErrorCode::None) {
    return err;
  }
  if (wait && !wait_until_idle(wait_timeout_ms, seq_before + 2)) {
    const ArmFeedbackPod fb = feedback();
    return (fb.error_code != ErrorCode::None) ? fb.error_code : ErrorCode::CommTimeout;
  }
  return ErrorCode::None;
}

ErrorCode ArmApi::stream_position(std::span<const double> target_pos_si) {
  ArmStreamTargetPod target{};
  if (!fill_target_array(target_pos_si, target.target_pos_si, target.target_count)) {
    return ErrorCode::InvalidCmd;
  }
  target.seq = next_stream_seq_.fetch_add(1, std::memory_order_relaxed);
  target.stamp_ns = monotonic_now_ns();
  std::lock_guard<std::mutex> lock(tx_mutex_);
  return bridge_.arm_stream_queue.try_push(target) ? ErrorCode::None : ErrorCode::BufferOverflow;
}

ErrorCode ArmApi::upload_offline_trajectory(std::span<const TrajectoryPointPod> points) {
  if (points.empty()) {
    return ErrorCode::InvalidCmd;
  }
  const std::size_t total = points.size();
  std::size_t offset = 0;
  while (offset < total) {
    const std::size_t chunk_len = std::min(comm::kMaxPointsPerChunk, total - offset);
    comm::TrajectoryChunkPod chunk{};
    chunk.start_index = static_cast<uint64_t>(offset);
    chunk.total_points = static_cast<uint64_t>(total);
    chunk.point_count = static_cast<uint32_t>(chunk_len);
    chunk.begin_offline_upload = (offset == 0);
    chunk.is_ring_buffer = false;
    for (std::size_t i = 0; i < chunk_len; ++i) {
      chunk.points[i] = points[offset + i];
    }
    const ErrorCode err = send_chunk_sync(chunk);
    if (err != ErrorCode::None) {
      return err;
    }
    offset += chunk_len;
  }
  return ErrorCode::None;
}

ErrorCode ArmApi::start_offline_trajectory(bool wait, uint32_t wait_timeout_ms) {
  const uint64_t seq_before = feedback().header.seq;
  ArmCommandPod cmd{};
  cmd.action = ArmAction::Move;
  cmd.mode = MotionMode::Buffer;
  const ErrorCode err = send_command_sync(cmd);
  if (err != ErrorCode::None) {
    return err;
  }
  if (wait && !wait_until_idle(wait_timeout_ms, seq_before + 2)) {
    const ArmFeedbackPod fb = feedback();
    return (fb.error_code != ErrorCode::None) ? fb.error_code : ErrorCode::CommTimeout;
  }
  return ErrorCode::None;
}

ErrorCode ArmApi::execute_offline_trajectory(std::span<const TrajectoryPointPod> points,
                                             bool wait,
                                             uint32_t wait_timeout_ms) {
  const ErrorCode upload_err = upload_offline_trajectory(points);
  if (upload_err != ErrorCode::None) {
    return upload_err;
  }
  return start_offline_trajectory(wait, wait_timeout_ms);
}

ErrorCode ArmApi::append_ring_buffer(std::span<const TrajectoryPointPod> points) {
  if (points.empty()) {
    return ErrorCode::InvalidCmd;
  }
  const std::size_t total = points.size();
  std::size_t offset = 0;
  while (offset < total) {
    const std::size_t chunk_len = std::min(comm::kMaxPointsPerChunk, total - offset);
    comm::TrajectoryChunkPod chunk{};
    chunk.point_count = static_cast<uint32_t>(chunk_len);
    chunk.is_ring_buffer = true;
    for (std::size_t i = 0; i < chunk_len; ++i) {
      chunk.points[i] = points[offset + i];
    }
    const ErrorCode err = send_chunk_sync(chunk);
    if (err != ErrorCode::None) {
      return err;
    }
    offset += chunk_len;
  }
  return ErrorCode::None;
}

ErrorCode ArmApi::start_ring_buffer() {
  ArmCommandPod cmd{};
  cmd.action = ArmAction::Move;
  cmd.mode = MotionMode::RingBuffer;
  return send_command_sync(cmd);
}

ErrorCode ArmApi::clear_ring_buffer_tail(uint32_t keep_points) {
  comm::TrajectoryChunkPod chunk{};
  chunk.is_ring_buffer = true;
  chunk.clear_tail = true;
  chunk.clear_tail_keep_points = keep_points;
  return send_chunk_sync(chunk);
}

bool ArmApi::wait_for_state(ArmState target_state, uint32_t timeout_ms, uint64_t min_seq) const {
  const auto deadline = SteadyClock::now() + std::chrono::milliseconds(timeout_ms);
  while (!timed_out(deadline)) {
    ArmFeedbackPod fb{};
    if (bridge_.arm_state.try_read(fb) && fb.header.valid && fb.header.seq >= min_seq) {
      if (fb.state == target_state) {
        return true;
      }
      if (target_state != ArmState::Error && fb.state == ArmState::Error) {
        return false;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return false;
}

bool ArmApi::wait_until_idle(uint32_t timeout_ms, uint64_t min_seq) const {
  const auto deadline = SteadyClock::now() + std::chrono::milliseconds(timeout_ms);
  while (!timed_out(deadline)) {
    ArmFeedbackPod fb{};
    if (bridge_.arm_state.try_read(fb) && fb.header.valid && fb.header.seq >= min_seq) {
      if (fb.state == ArmState::Error || fb.state == ArmState::Disabled ||
          fb.state == ArmState::Paused) {
        return false;
      }
      if (fb.state == ArmState::Idle && !fb.busy) {
        return true;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return false;
}

}  // namespace rcs::arm
