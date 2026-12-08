#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <new>
#include <span>
#include <vector>

#include "core/types.hpp"

namespace rcs::arm {

inline constexpr std::size_t kRingBufferCapacity = 32768;  // Power of two; 32767 usable slots
inline constexpr uint32_t kBufferEndHoldCycles = 5;

struct TrajectoryPointPod {
  std::array<double, kMaxJoints> joint_pos_si{};
  // 0 = full array (direct C++ callers); >0 = exact joint count from external protocol (must match num_joints).
  uint8_t joint_count = 0;
};

// Fixed-capacity trajectory ring buffer ported from TwinCAT CArmRingBuffer.
// Storage is pre-allocated once during init() (heap-backed to avoid multi-MB stack objects)
// with zero dynamic allocations on [RT] paths.
class ArmRingBuffer {
 public:
  static constexpr std::size_t kMask = kRingBufferCapacity - 1;
  static constexpr std::size_t kUsableCapacity = kRingBufferCapacity - 1;

  ArmRingBuffer() noexcept { (void)init(); }

  bool init() noexcept {
    try {
      if (points_.size() != kRingBufferCapacity) {
        points_.assign(kRingBufferCapacity, TrajectoryPointPod{});
      }
    } catch (const std::bad_alloc&) {
      return false;
    }
    clear();
    return true;
  }

  // [RT]
  void clear() noexcept {
    tail_.store(0U, std::memory_order_relaxed);
    head_.store(0U, std::memory_order_release);
  }

  // [RT] Append a single trajectory point; returns false if full.
  bool try_push(const TrajectoryPointPod& pt) noexcept {
    if (points_.size() != kRingBufferCapacity) {
      return false;
    }
    const uint32_t head = head_.load(std::memory_order_relaxed);
    const uint32_t next = (head + 1U) & static_cast<uint32_t>(kMask);
    if (next == tail_.load(std::memory_order_acquire)) {
      return false;
    }
    points_[head] = pt;
    head_.store(next, std::memory_order_release);
    return true;
  }

  // [RT] Append up to points.size() points; returns actual number appended.
  std::size_t append(std::span<const TrajectoryPointPod> points) noexcept {
    std::size_t appended = 0;
    for (const auto& pt : points) {
      if (!try_push(pt)) {
        break;
      }
      ++appended;
    }
    return appended;
  }

  // [RT] Pop the next point to execute; returns false if empty.
  bool try_pop(TrajectoryPointPod& out) noexcept {
    const uint32_t tail = tail_.load(std::memory_order_relaxed);
    if (tail == head_.load(std::memory_order_acquire)) {
      return false;
    }
    out = points_[tail];
    tail_.store((tail + 1U) & static_cast<uint32_t>(kMask), std::memory_order_release);
    return true;
  }

  // [RT]
  bool peek(TrajectoryPointPod& out) const noexcept {
    const uint32_t tail = tail_.load(std::memory_order_acquire);
    if (tail == head_.load(std::memory_order_acquire)) {
      return false;
    }
    out = points_[tail];
    return true;
  }

  // [RT] Retain at most keep_points unplayed nodes from tail for smooth override transitions.
  void clear_tail_and_keep(uint32_t keep_points) noexcept {
    const uint32_t tail = tail_.load(std::memory_order_acquire);
    const uint32_t head = head_.load(std::memory_order_relaxed);
    const uint32_t cur = (head - tail) & static_cast<uint32_t>(kMask);
    if (cur > keep_points) {
      head_.store((tail + keep_points) & static_cast<uint32_t>(kMask), std::memory_order_release);
    }
  }

  // [RT]
  uint32_t count() const noexcept {
    const uint32_t head = head_.load(std::memory_order_acquire);
    const uint32_t tail = tail_.load(std::memory_order_acquire);
    return (head - tail) & static_cast<uint32_t>(kMask);
  }

  // [RT]
  bool is_empty() const noexcept {
    return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire);
  }

  // [RT]
  bool is_full() const noexcept {
    const uint32_t next =
        (head_.load(std::memory_order_acquire) + 1U) & static_cast<uint32_t>(kMask);
    return next == tail_.load(std::memory_order_acquire);
  }

 private:
  alignas(64) std::atomic<uint32_t> head_{0};
  alignas(64) std::atomic<uint32_t> tail_{0};
  std::vector<TrajectoryPointPod> points_;
};

// Pre-allocated offline trajectory buffer for MotionMode::Buffer.
// Storage is allocated exclusively during init() via reserve(); zero allocations on [RT] path.
class ArmTrajectoryBuffer {
 public:
  bool init(std::size_t capacity) noexcept {
    try {
      points_.assign(capacity, TrajectoryPointPod{});
    } catch (const std::bad_alloc&) {
      points_.clear();
      total_points_ = 0;
      loaded_points_ = 0;
      return false;
    }
    total_points_ = 0;
    loaded_points_ = 0;
    return true;
  }

  // [RT]
  void clear() noexcept {
    total_points_ = 0;
    loaded_points_ = 0;
  }

  // [RT] Prepare buffer to receive total_points across one or more chunks.
  bool begin_upload(std::size_t total_points) noexcept {
    if (total_points == 0 || total_points > points_.size()) {
      return false;
    }
    total_points_ = total_points;
    loaded_points_ = 0;
    return true;
  }

  // [RT] Write a chunk at start_index into pre-allocated storage.
  bool write_chunk(std::size_t start_index, std::span<const TrajectoryPointPod> chunk) noexcept {
    if (chunk.empty() || start_index > points_.size() || chunk.size() > points_.size() - start_index) {
      return false;
    }
    for (std::size_t i = 0; i < chunk.size(); ++i) {
      points_[start_index + i] = chunk[i];
    }
    const std::size_t end_idx = start_index + chunk.size();
    if (end_idx > loaded_points_) {
      loaded_points_ = end_idx;
    }
    if (end_idx > total_points_) {
      total_points_ = end_idx;
    }
    return true;
  }

  // [RT] Load a full offline trajectory in one call.
  bool load_all(std::span<const TrajectoryPointPod> points) noexcept {
    if (!begin_upload(points.size())) {
      return false;
    }
    return write_chunk(0, points);
  }

  // [RT] Fetch frame for step_counter (holds final frame during end-hold cycles).
  bool sample(std::size_t step_counter, TrajectoryPointPod& out) const noexcept {
    if (total_points_ == 0 || loaded_points_ == 0) {
      return false;
    }
    const std::size_t active_len = (loaded_points_ < total_points_) ? loaded_points_ : total_points_;
    const std::size_t idx = (step_counter < active_len) ? step_counter : (active_len - 1);
    out = points_[idx];
    return true;
  }

  // [RT] Returns true once playback has finished total_points + end_hold_cycles.
  bool is_completed(std::size_t step_counter,
                    uint32_t end_hold_cycles = kBufferEndHoldCycles) const noexcept {
    if (total_points_ == 0) {
      return true;
    }
    return step_counter >= total_points_ + static_cast<std::size_t>(end_hold_cycles);
  }

  // [RT]
  std::size_t total_points() const noexcept { return total_points_; }
  // [RT]
  std::size_t loaded_points() const noexcept { return loaded_points_; }
  // [RT]
  std::size_t capacity() const noexcept { return points_.size(); }

 private:
  std::vector<TrajectoryPointPod> points_;
  std::size_t total_points_ = 0;
  std::size_t loaded_points_ = 0;
};

}  // namespace rcs::arm
