#include "modules/gripper/gripper_api.hpp"

#include <chrono>
#include <thread>

namespace rcs::gripper {

namespace {

using SteadyClock = std::chrono::steady_clock;

}  // namespace

bool GripperApi::read_feedback(GripperStatePod& out) const noexcept {
  return bridge_.gripper_state.try_read(out);
}

GripperStatePod GripperApi::feedback() const noexcept {
  GripperStatePod fb{};
  (void)bridge_.gripper_state.try_read(fb);
  return fb;
}

GripperState GripperApi::state() const noexcept { return feedback().state; }

ErrorCode GripperApi::error_code() const noexcept { return feedback().error_code; }

bool GripperApi::is_enabled() const noexcept { return feedback().enabled; }

bool GripperApi::is_busy() const noexcept { return feedback().busy; }

bool GripperApi::is_fully_open() const noexcept { return feedback().fully_open; }

bool GripperApi::is_fully_closed() const noexcept { return feedback().fully_closed; }

ErrorCode GripperApi::wait_for_ack(uint64_t request_id) {
  const auto deadline = SteadyClock::now() + std::chrono::milliseconds(ack_timeout_ms_);
  comm::AckPod ack{};
  while (SteadyClock::now() < deadline) {
    while (bridge_.gripper_ack_queue.try_pop(ack)) {
      if (ack.request_id == request_id) {
        return ack.ok ? ErrorCode::None : ack.error_code;
      }
    }
    std::this_thread::sleep_for(std::chrono::microseconds(250));
  }
  return ErrorCode::CommTimeout;
}

ErrorCode GripperApi::send_command_sync(GripperCommandPod& cmd) {
  std::lock_guard<std::mutex> lock(tx_mutex_);
  comm::AckPod stale{};
  while (bridge_.gripper_ack_queue.try_pop(stale)) {
  }
  const uint64_t req_id = next_request_id_.fetch_add(1, std::memory_order_relaxed);
  cmd.request_id = req_id;
  if (!bridge_.gripper_cmd_queue.try_push(cmd)) {
    return ErrorCode::BufferOverflow;
  }
  return wait_for_ack(req_id);
}

ErrorCode GripperApi::apply_config(const GripperHwConfigPod& config) {
  if (!config.is_valid()) {
    return ErrorCode::InvalidCmd;
  }
  std::lock_guard<std::mutex> lock(tx_mutex_);
  comm::AckPod stale{};
  while (bridge_.gripper_ack_queue.try_pop(stale)) {
  }
  const uint64_t req_id = next_request_id_.fetch_add(1, std::memory_order_relaxed);
  comm::GripperConfigRequestPod req{};
  req.request_id = req_id;
  req.config = config;
  if (!bridge_.gripper_config_queue.try_push(req)) {
    return ErrorCode::BufferOverflow;
  }
  return wait_for_ack(req_id);
}

ErrorCode GripperApi::enable(uint32_t wait_timeout_ms) {
  const uint64_t seq_before = feedback().header.seq;
  GripperCommandPod cmd{};
  cmd.action = GripperAction::Enable;
  const ErrorCode err = send_command_sync(cmd);
  if (err != ErrorCode::None) {
    return err;
  }
  if (wait_timeout_ms > 0 && !wait_for_state(GripperState::Idle, wait_timeout_ms, seq_before + 1)) {
    const GripperStatePod fb = feedback();
    return (fb.error_code != ErrorCode::None) ? fb.error_code : ErrorCode::CommTimeout;
  }
  return ErrorCode::None;
}

ErrorCode GripperApi::disable(uint32_t wait_timeout_ms) {
  const uint64_t seq_before = feedback().header.seq;
  GripperCommandPod cmd{};
  cmd.action = GripperAction::Disable;
  const ErrorCode err = send_command_sync(cmd);
  if (err != ErrorCode::None) {
    return err;
  }
  if (wait_timeout_ms > 0) {
    (void)wait_for_state(GripperState::Disabled, wait_timeout_ms, seq_before + 1);
  }
  return ErrorCode::None;
}

ErrorCode GripperApi::reset_fault(uint32_t wait_timeout_ms) {
  const uint64_t seq_before = feedback().header.seq;
  GripperCommandPod cmd{};
  cmd.action = GripperAction::ResetFault;
  const ErrorCode err = send_command_sync(cmd);
  if (err != ErrorCode::None) {
    return err;
  }
  if (wait_timeout_ms > 0 &&
      !wait_for_state(GripperState::Disabled, wait_timeout_ms, seq_before + 1)) {
    const GripperStatePod fb = feedback();
    return (fb.error_code != ErrorCode::None) ? fb.error_code : ErrorCode::CommTimeout;
  }
  return ErrorCode::None;
}

ErrorCode GripperApi::open(int16_t torque_permil) {
  GripperCommandPod cmd{};
  cmd.action = GripperAction::Open;
  cmd.target_torque_permil = torque_permil;
  return send_command_sync(cmd);
}

ErrorCode GripperApi::close(int16_t torque_permil) {
  GripperCommandPod cmd{};
  cmd.action = GripperAction::Close;
  cmd.target_torque_permil = torque_permil;
  return send_command_sync(cmd);
}

ErrorCode GripperApi::stop() {
  GripperCommandPod cmd{};
  cmd.action = GripperAction::Stop;
  return send_command_sync(cmd);
}

bool GripperApi::wait_for_state(GripperState target_state,
                                uint32_t timeout_ms,
                                uint64_t min_seq) const {
  const auto deadline = SteadyClock::now() + std::chrono::milliseconds(timeout_ms);
  while (SteadyClock::now() < deadline) {
    GripperStatePod fb{};
    if (bridge_.gripper_state.try_read(fb) && fb.header.valid && fb.header.seq >= min_seq) {
      if (fb.state == target_state) {
        return true;
      }
      if (target_state != GripperState::Error && fb.state == GripperState::Error) {
        return false;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return false;
}

}  // namespace rcs::gripper
