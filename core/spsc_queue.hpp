#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <type_traits>

namespace rcs {

// Lock-free single-producer single-consumer ring buffer for RT <-> non-RT POD exchange.
// Capacity must be a power of two; usable slots equal kCapacity - 1.
template <typename T, std::size_t kCapacity>
class SpscQueue {
  static_assert(std::is_trivially_copyable_v<T>, "SpscQueue requires trivially copyable POD types.");
  static_assert(kCapacity >= 2 && ((kCapacity & (kCapacity - 1)) == 0),
                "SpscQueue capacity must be a power of two >= 2.");

 public:
  static constexpr std::size_t kMask = kCapacity - 1;
  static constexpr std::size_t kUsableCapacity = kCapacity - 1;

  // [RT]
  bool try_push(const T& item) noexcept {
    const std::size_t head = head_.load(std::memory_order_relaxed);
    const std::size_t next = (head + 1) & kMask;
    if (next == tail_.load(std::memory_order_acquire)) {
      return false;
    }
    buffer_[head] = item;
    head_.store(next, std::memory_order_release);
    return true;
  }

  // [RT]
  bool try_pop(T& out) noexcept {
    const std::size_t tail = tail_.load(std::memory_order_relaxed);
    if (tail == head_.load(std::memory_order_acquire)) {
      return false;
    }
    out = buffer_[tail];
    tail_.store((tail + 1) & kMask, std::memory_order_release);
    return true;
  }

  // [RT] Drains all queued items and returns only the newest item to avoid stale backlog.
  bool drain_to_latest(T& out) noexcept {
    T tmp{};
    bool got_any = false;
    while (try_pop(tmp)) {
      out = tmp;
      got_any = true;
    }
    return got_any;
  }

  // [RT]
  bool empty() const noexcept {
    return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire);
  }

  // [RT]
  std::size_t size_approx() const noexcept {
    const std::size_t head = head_.load(std::memory_order_acquire);
    const std::size_t tail = tail_.load(std::memory_order_acquire);
    return (head - tail) & kMask;
  }

  void clear() noexcept {
    tail_.store(head_.load(std::memory_order_acquire), std::memory_order_release);
  }

 private:
  alignas(64) std::atomic<std::size_t> head_{0};
  alignas(64) std::atomic<std::size_t> tail_{0};
  std::array<T, kCapacity> buffer_{};
};

}  // namespace rcs
