#pragma once

#include <chrono>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <thread>

#include "communication/comm_types.hpp"
#include "core/rt_clock.hpp"
#include "core/types.hpp"

namespace rcs::comm {

// Single-writer control lease tracker (non-RT thread only).
class ControlLease {
 public:
  bool acquire(const std::string& client_id,
               uint64_t now_ns,
               uint64_t ttl_ns,
               bool force_takeover,
               std::string& out_session_id) {
    if (client_id.empty() || ttl_ns == 0) {
      return false;
    }
    if (!force_takeover && is_active(now_ns) && holder_client_id_ != client_id) {
      return false;
    }
    holder_client_id_ = client_id;
    ++session_counter_;
    session_id_ = client_id + "-" + std::to_string(session_counter_);
    expires_at_ns_ = saturating_add(now_ns, ttl_ns);
    out_session_id = session_id_;
    return true;
  }

  bool validate(const std::string& session_id, uint64_t now_ns) const noexcept {
    return is_active(now_ns) && !session_id.empty() && session_id == session_id_;
  }

  bool renew(const std::string& session_id, uint64_t now_ns, uint64_t ttl_ns) noexcept {
    if (ttl_ns == 0 || !validate(session_id, now_ns)) {
      return false;
    }
    expires_at_ns_ = saturating_add(now_ns, ttl_ns);
    return true;
  }

  bool release(const std::string& session_id) noexcept {
    if (session_id.empty() || session_id != session_id_) {
      return false;
    }
    holder_client_id_.clear();
    session_id_.clear();
    expires_at_ns_ = 0;
    return true;
  }

  bool is_active(uint64_t now_ns) const noexcept {
    return !session_id_.empty() && now_ns <= expires_at_ns_;
  }

  const std::string& active_session_id() const noexcept { return session_id_; }
  std::string active_session_id_at(uint64_t now_ns) const {
    return is_active(now_ns) ? session_id_ : std::string{};
  }
  uint64_t default_ttl_ns() const noexcept { return last_ttl_ns_; }
  void set_last_ttl_ns(uint64_t ttl_ns) noexcept { last_ttl_ns_ = ttl_ns; }

 private:
  static constexpr uint64_t saturating_add(uint64_t a, uint64_t b) noexcept {
    return (std::numeric_limits<uint64_t>::max() - a < b)
               ? std::numeric_limits<uint64_t>::max()
               : (a + b);
  }

  std::string holder_client_id_;
  std::string session_id_;
  uint64_t expires_at_ns_ = 0;
  uint64_t session_counter_ = 0;
  uint64_t last_ttl_ns_ = 5'000'000'000ULL;
};

struct GatewayAck {
  uint64_t request_id = 0;
  bool ok = false;
  ErrorCode error_code = ErrorCode::None;
  std::string message;
  std::string session_id;
  uint64_t server_stamp_ns = 0;
};

// Pure C++20 non-RT gateway business logic decoupled from ZeroMQ/Protobuf transport.
// Shared between RcsServer (production ZMQ gateway) and off-target unit tests.
class GatewayCore {
 public:
  explicit GatewayCore(RtCommBridge& bridge,
                       uint32_t ack_wait_timeout_ms = 50,
                       uint32_t default_lease_ttl_ms = 2000) noexcept
      : bridge_(bridge),
        ack_wait_timeout_ms_(ack_wait_timeout_ms),
        default_lease_ttl_ms_(default_lease_ttl_ms > 0 ? default_lease_ttl_ms : 2000U) {
    lease_.set_last_ttl_ns(static_cast<uint64_t>(default_lease_ttl_ms_) * 1'000'000ULL);
  }

  ControlLease& lease() noexcept { return lease_; }
  const ControlLease& lease() const noexcept { return lease_; }
  const RtCommBridge& bridge() const noexcept { return bridge_; }

  GatewayAck handle_lease_request(uint64_t request_id,
                                  const std::string& client_id,
                                  uint32_t ttl_ms,
                                  bool force_takeover,
                                  uint64_t now_ns) {
    GatewayAck ack{};
    ack.request_id = request_id;
    ack.server_stamp_ns = now_ns;
    const uint32_t effective_ttl_ms = (ttl_ms == 0U) ? default_lease_ttl_ms_ : ttl_ms;
    const uint64_t ttl_ns = static_cast<uint64_t>(effective_ttl_ms) * 1'000'000ULL;
    std::string session_id;
    if (!lease_.acquire(client_id, now_ns, ttl_ns, force_takeover, session_id)) {
      ack.ok = false;
      ack.error_code = ErrorCode::LeaseRejected;
      ack.message = "Control lease rejected (held by another client or invalid TTL/client_id).";
      return ack;
    }
    lease_.set_last_ttl_ns(ttl_ns);
    ack.ok = true;
    ack.error_code = ErrorCode::None;
    ack.session_id = session_id;
    ack.message = "Lease acquired.";
    return ack;
  }

  GatewayAck handle_heartbeat(uint64_t request_id,
                              const std::string& session_id,
                              uint64_t now_ns) {
    GatewayAck ack{};
    ack.request_id = request_id;
    ack.server_stamp_ns = now_ns;
    if (!lease_.renew(session_id, now_ns, lease_.default_ttl_ns())) {
      ack.ok = false;
      ack.error_code = ErrorCode::LeaseRejected;
      ack.message = "Invalid or expired session lease.";
      return ack;
    }
    (void)bridge_.heartbeat_queue.try_push(now_ns);
    ack.ok = true;
    ack.error_code = ErrorCode::None;
    ack.session_id = session_id;
    return ack;
  }

  GatewayAck handle_arm_command(const std::string& session_id,
                                const arm::ArmCommandPod& cmd,
                                uint64_t now_ns) {
    GatewayAck ack = make_base_ack(cmd.request_id, now_ns);
    if (!lease_.validate(session_id, now_ns)) {
      return reject_lease(ack);
    }
    if (!bridge_.arm_cmd_queue.try_push(cmd)) {
      ack.error_code = ErrorCode::BufferOverflow;
      ack.message = "Arm command queue full.";
      return ack;
    }
    return wait_for_ack(bridge_.arm_ack_queue, cmd.request_id, session_id, now_ns);
  }

  GatewayAck handle_arm_config(const std::string& session_id,
                               const ArmConfigRequestPod& req,
                               uint64_t now_ns) {
    GatewayAck ack = make_base_ack(req.request_id, now_ns);
    if (!lease_.validate(session_id, now_ns)) {
      return reject_lease(ack);
    }
    if (!bridge_.arm_config_queue.try_push(req)) {
      ack.error_code = ErrorCode::BufferOverflow;
      ack.message = "Arm config queue full.";
      return ack;
    }
    return wait_for_ack(bridge_.arm_ack_queue, req.request_id, session_id, now_ns);
  }

  GatewayAck handle_trajectory_chunk(const std::string& session_id,
                                     uint64_t request_id,
                                     uint64_t start_index,
                                     uint64_t total_points,
                                     bool is_ring_buffer,
                                     bool clear_tail,
                                     uint32_t clear_tail_keep_points,
                                     std::span<const arm::TrajectoryPointPod> points,
                                     uint64_t now_ns) {
    GatewayAck ack = make_base_ack(request_id, now_ns);
    if (!lease_.validate(session_id, now_ns)) {
      return reject_lease(ack);
    }
    if (points.empty() && !(is_ring_buffer && clear_tail)) {
      ack.error_code = ErrorCode::InvalidCmd;
      ack.message = "Empty trajectory chunk.";
      return ack;
    }

    // Handle clear-tail-only request for RingBuffer.
    if (points.empty() && is_ring_buffer && clear_tail) {
      TrajectoryChunkPod pod{};
      pod.request_id = request_id;
      pod.is_ring_buffer = true;
      pod.clear_tail = true;
      pod.clear_tail_keep_points = clear_tail_keep_points;
      if (!bridge_.arm_traj_chunk_queue.try_push(pod)) {
        ack.error_code = ErrorCode::BufferOverflow;
        ack.message = "Trajectory chunk queue full.";
        return ack;
      }
      return wait_for_ack(bridge_.arm_ack_queue, request_id, session_id, now_ns);
    }

    // Split arbitrary-sized uploads into fixed-size POD chunks so [RT] never allocates.
    std::size_t offset = 0;
    bool first_batch = true;
    while (offset < points.size()) {
      const std::size_t batch = std::min(kMaxPointsPerChunk, points.size() - offset);
      TrajectoryChunkPod pod{};
      pod.request_id = request_id;
      pod.start_index = start_index + offset;
      pod.total_points = total_points;
      pod.point_count = static_cast<uint32_t>(batch);
      pod.begin_offline_upload = (!is_ring_buffer && first_batch && start_index == 0);
      pod.is_ring_buffer = is_ring_buffer;
      pod.clear_tail = (is_ring_buffer && first_batch && clear_tail);
      pod.clear_tail_keep_points = clear_tail_keep_points;
      for (std::size_t i = 0; i < batch; ++i) {
        pod.points[i] = points[offset + i];
      }
      if (!bridge_.arm_traj_chunk_queue.try_push(pod)) {
        ack.error_code = ErrorCode::BufferOverflow;
        ack.message = "Trajectory chunk queue full.";
        return ack;
      }
      GatewayAck sub_ack = wait_for_ack(bridge_.arm_ack_queue, request_id, session_id, now_ns);
      if (!sub_ack.ok) {
        return sub_ack;
      }
      offset += batch;
      first_batch = false;
    }

    ack.ok = true;
    ack.error_code = ErrorCode::None;
    ack.session_id = session_id;
    return ack;
  }

  GatewayAck handle_gripper_command(const std::string& session_id,
                                    const gripper::GripperCommandPod& cmd,
                                    uint64_t now_ns) {
    GatewayAck ack = make_base_ack(cmd.request_id, now_ns);
    if (!lease_.validate(session_id, now_ns)) {
      return reject_lease(ack);
    }
    if (!bridge_.gripper_cmd_queue.try_push(cmd)) {
      ack.error_code = ErrorCode::BufferOverflow;
      ack.message = "Gripper command queue full.";
      return ack;
    }
    return wait_for_ack(bridge_.gripper_ack_queue, cmd.request_id, session_id, now_ns);
  }

  GatewayAck handle_gripper_config(const std::string& session_id,
                                   const GripperConfigRequestPod& req,
                                   uint64_t now_ns) {
    GatewayAck ack = make_base_ack(req.request_id, now_ns);
    if (!lease_.validate(session_id, now_ns)) {
      return reject_lease(ack);
    }
    if (!bridge_.gripper_config_queue.try_push(req)) {
      ack.error_code = ErrorCode::BufferOverflow;
      ack.message = "Gripper config queue full.";
      return ack;
    }
    return wait_for_ack(bridge_.gripper_ack_queue, req.request_id, session_id, now_ns);
  }

  ErrorCode handle_stream_target(const std::string& session_id,
                                 const arm::ArmStreamTargetPod& target,
                                 uint64_t now_ns) noexcept {
    if (!lease_.validate(session_id, now_ns)) {
      return ErrorCode::LeaseRejected;
    }
    if (!bridge_.arm_stream_queue.try_push(target)) {
      return ErrorCode::BufferOverflow;
    }
    return ErrorCode::None;
  }

  bool poll_arm_state(arm::ArmFeedbackPod& out) noexcept {
    return poll_seqlock(bridge_.arm_state, last_arm_seq_, out);
  }

  bool poll_gripper_state(gripper::GripperStatePod& out) noexcept {
    return poll_seqlock(bridge_.gripper_state, last_gripper_seq_, out);
  }

  bool poll_ft_state(sensor::FtStatePod& out) noexcept {
    return poll_seqlock(bridge_.ft_state, last_ft_seq_, out);
  }

  bool poll_ul_state(sensor::UlStatePod& out) noexcept {
    return poll_seqlock(bridge_.ul_state, last_ul_seq_, out);
  }

  bool poll_sys_state(SystemStatePod& out) noexcept {
    return poll_seqlock(bridge_.sys_state, last_sys_seq_, out);
  }

 private:
  static GatewayAck make_base_ack(uint64_t request_id, uint64_t now_ns) {
    GatewayAck ack{};
    ack.request_id = request_id;
    ack.server_stamp_ns = now_ns;
    return ack;
  }

  static GatewayAck reject_lease(GatewayAck& ack) {
    ack.ok = false;
    ack.error_code = ErrorCode::LeaseRejected;
    ack.message = "Control lease required or expired.";
    return ack;
  }

  template <typename T>
  static bool poll_seqlock(const SeqLock<T>& lock, uint64_t& last_seq, T& out) noexcept {
    T snap{};
    if (!lock.try_read(snap)) {
      return false;
    }
    if (!snap.header.valid || snap.header.seq <= last_seq) {
      return false;
    }
    last_seq = snap.header.seq;
    out = snap;
    return true;
  }

  template <std::size_t kCap>
  GatewayAck wait_for_ack(SpscQueue<AckPod, kCap>& ack_q,
                          uint64_t expected_request_id,
                          const std::string& session_id,
                          uint64_t now_ns) {
    GatewayAck out = make_base_ack(expected_request_id, now_ns);
    out.session_id = session_id;
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(ack_wait_timeout_ms_);

    AckPod pod{};
    while (true) {
      while (ack_q.try_pop(pod)) {
        if (pod.request_id == expected_request_id) {
          out.ok = pod.ok;
          out.error_code = pod.error_code;
          out.server_stamp_ns = monotonic_now_ns();
          if (!pod.ok) {
            out.message = error_code_name(pod.error_code);
          }
          return out;
        }
        // Discard stale acks from previously timed-out requests.
      }
      if (std::chrono::steady_clock::now() >= deadline) {
        out.ok = false;
        out.error_code = ErrorCode::CommTimeout;
        out.message = "Timed out waiting for RT thread Ack.";
        out.server_stamp_ns = monotonic_now_ns();
        return out;
      }
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
  }

  RtCommBridge& bridge_;
  ControlLease lease_;
  uint32_t ack_wait_timeout_ms_ = 50;
  uint32_t default_lease_ttl_ms_ = 2000;

  uint64_t last_arm_seq_ = 0;
  uint64_t last_gripper_seq_ = 0;
  uint64_t last_ft_seq_ = 0;
  uint64_t last_ul_seq_ = 0;
  uint64_t last_sys_seq_ = 0;
};

}  // namespace rcs::comm
