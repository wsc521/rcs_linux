#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace rcs {

// Lock-free single-writer, multi-reader SeqLock for latest-state POD snapshots.
// Uses relaxed atomic word storage so concurrent reads/writes are data-race-free under C++20/TSan.
template <typename T>
class SeqLock {
  static_assert(std::is_trivially_copyable_v<T>, "SeqLock requires trivially copyable POD types.");
  static_assert(std::atomic<uint64_t>::is_always_lock_free,
                "SeqLock requires lock-free 64-bit atomics.");

 public:
  static constexpr std::size_t kWordCount = (sizeof(T) + sizeof(uint64_t) - 1) / sizeof(uint64_t);

  // [RT] Single writer only (typically the 1 ms RT control thread).
  void write(const T& value) noexcept {
    std::array<uint64_t, kWordCount> words{};
    std::memcpy(words.data(), &value, sizeof(T));

    const uint64_t seq = seq_.load(std::memory_order_relaxed);
    seq_.store(seq + 1, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    for (std::size_t i = 0; i < kWordCount; ++i) {
      data_[i].store(words[i], std::memory_order_relaxed);
    }
    seq_.store(seq + 2, std::memory_order_release);
  }

  // Non-blocking snapshot read with bounded retry count.
  bool try_read(T& out, uint32_t max_retries = 64) const noexcept {
    std::array<uint64_t, kWordCount> words{};
    for (uint32_t attempt = 0; attempt < max_retries; ++attempt) {
      const uint64_t seq_before = seq_.load(std::memory_order_acquire);
      if ((seq_before & 1U) != 0U) {
        cpu_relax();
        continue;
      }
      for (std::size_t i = 0; i < kWordCount; ++i) {
        words[i] = data_[i].load(std::memory_order_relaxed);
      }
      std::atomic_thread_fence(std::memory_order_acquire);
      const uint64_t seq_after = seq_.load(std::memory_order_relaxed);
      if (seq_before == seq_after) {
        std::memcpy(static_cast<void*>(&out), words.data(), sizeof(T));
        return true;
      }
      cpu_relax();
    }
    return false;
  }

  uint64_t sequence() const noexcept { return seq_.load(std::memory_order_acquire); }

 private:
  static void cpu_relax() noexcept {
#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__)
    __builtin_ia32_pause();
#elif defined(__aarch64__)
    asm volatile("yield" ::: "memory");
#endif
  }

  alignas(64) std::atomic<uint64_t> seq_{0};
  std::array<std::atomic<uint64_t>, kWordCount> data_{};
};

}  // namespace rcs
