#pragma once

#include <chrono>
#include <cstdint>
#include <thread>

#if defined(__linux__)
#include <cerrno>
#include <ctime>
#endif

namespace rcs {

inline constexpr uint64_t kNsPerSec = 1'000'000'000ULL;

// Returns monotonic clock time in nanoseconds.
inline uint64_t monotonic_now_ns() noexcept {
#if defined(__linux__)
  struct timespec ts {};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * kNsPerSec + static_cast<uint64_t>(ts.tv_nsec);
#else
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
#endif
}

// Sleeps until an absolute monotonic timestamp (ns).
// Uses clock_nanosleep(TIMER_ABSTIME) on Linux PREEMPT_RT to avoid drift; portable fallback elsewhere.
inline void sleep_until_monotonic_ns(uint64_t target_ns) noexcept {
#if defined(__linux__)
  struct timespec ts {};
  ts.tv_sec = static_cast<time_t>(target_ns / kNsPerSec);
  ts.tv_nsec = static_cast<long>(target_ns % kNsPerSec);
  while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {
  }
#else
  const auto tp = std::chrono::steady_clock::time_point(std::chrono::nanoseconds(target_ns));
  std::this_thread::sleep_until(tp);
#endif
}

}  // namespace rcs
