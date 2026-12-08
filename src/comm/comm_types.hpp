#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "core/seqlock.hpp"
#include "core/spsc_queue.hpp"
#include "core/types.hpp"
#include "modules/arm/arm_controller.hpp"
#include "modules/gripper/gripper_module.hpp"
#include "modules/sensor/sensor_hub.hpp"

namespace rcs::comm {

inline constexpr std::size_t kMaxPointsPerChunk = 64;

struct AckPod {
  uint64_t request_id = 0;
  bool ok = false;
  ErrorCode error_code = ErrorCode::None;
};

struct ArmConfigRequestPod {
  uint64_t request_id = 0;
  arm::ArmParameters params{};
};

struct TrajectoryChunkPod {
  uint64_t request_id = 0;
  uint64_t start_index = 0;
  uint64_t total_points = 0;
  uint32_t point_count = 0;
  bool begin_offline_upload = false;
  bool is_ring_buffer = false;
  bool clear_tail = false;
  uint32_t clear_tail_keep_points = 0;
  std::array<arm::TrajectoryPointPod, kMaxPointsPerChunk> points{};
};

struct GripperConfigRequestPod {
  uint64_t request_id = 0;
  gripper::GripperHwConfigPod config{};
};

// Lock-free data bridge between the 1 ms [RT] thread and the non-RT RcsServer gateway thread.
// All queues and seqlocks are statically sized with fixed-size trivially copyable POD elements.
struct RtCommBridge {
  SpscQueue<arm::ArmCommandPod, 64> arm_cmd_queue;
  SpscQueue<ArmConfigRequestPod, 8> arm_config_queue;
  SpscQueue<TrajectoryChunkPod, 16> arm_traj_chunk_queue;
  SpscQueue<AckPod, 64> arm_ack_queue;
  SpscQueue<arm::ArmStreamTargetPod, 32> arm_stream_queue;

  SpscQueue<gripper::GripperCommandPod, 32> gripper_cmd_queue;
  SpscQueue<GripperConfigRequestPod, 8> gripper_config_queue;
  SpscQueue<AckPod, 32> gripper_ack_queue;

  SpscQueue<uint64_t, 32> heartbeat_queue;

  SeqLock<arm::ArmFeedbackPod> arm_state;
  SeqLock<gripper::GripperStatePod> gripper_state;
  SeqLock<sensor::FtStatePod> ft_state;
  SeqLock<sensor::UlStatePod> ul_state;
  SeqLock<SystemStatePod> sys_state;
};

}  // namespace rcs::comm
