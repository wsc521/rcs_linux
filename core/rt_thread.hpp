#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#if defined(__linux__)
#include <algorithm>
#include <cerrno>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <unistd.h>
#endif

namespace rcs {

struct RtThreadConfig {
  int sched_priority = 80;              // SCHED_FIFO priority [1..99] on Linux PREEMPT_RT
  int cpu_affinity = -1;                // >= 0 pins RT thread to the specified logical CPU core
  bool lock_memory = true;              // Call mlockall(MCL_CURRENT | MCL_FUTURE)
  std::size_t prefault_stack_bytes = std::size_t{64} * std::size_t{1024};
};

struct RtThreadResult {
  bool memory_locked = false;
  bool scheduler_set = false;
  bool affinity_set = false;
  int last_errno = 0;
};

namespace detail {
inline void prefault_stack_impl(std::size_t bytes) noexcept {
  // Touch stack pages before entering the 1 ms RT loop to avoid minor page faults.
  constexpr std::size_t kMaxPrefaultBytes = std::size_t{256} * std::size_t{1024};
  constexpr std::size_t kPageStride = 4096;
  const std::size_t clamped = (bytes > kMaxPrefaultBytes) ? kMaxPrefaultBytes : bytes;
  std::array<volatile uint8_t, kMaxPrefaultBytes> buffer;
  for (std::size_t offset = 0; offset < clamped; offset += kPageStride) {
    buffer[offset] = 0;
  }
  if (clamped > 0) {
    buffer[clamped - 1] = 0;
    [[maybe_unused]] const uint8_t touched = buffer[0];
  }
}
}  // namespace detail

// Configure the calling thread for deterministic real-time execution on Linux PREEMPT_RT.
// Must be invoked once during startup BEFORE entering the 1 ms cyclic control loop.
inline RtThreadResult configure_rt_thread(const RtThreadConfig& cfg) noexcept {
  RtThreadResult res{};
#if defined(__linux__)
  if (cfg.lock_memory) {
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == 0) {
      res.memory_locked = true;
    } else {
      res.last_errno = errno;
    }
  }

  if (cfg.prefault_stack_bytes > 0) {
    detail::prefault_stack_impl(cfg.prefault_stack_bytes);
  }

  if (cfg.sched_priority > 0) {
    const int min_prio = sched_get_priority_min(SCHED_FIFO);
    const int max_prio = sched_get_priority_max(SCHED_FIFO);
    if (min_prio >= 0 && max_prio >= min_prio) {
      struct sched_param sp {};
      sp.sched_priority = std::clamp(cfg.sched_priority, min_prio, max_prio);
      const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
      if (rc == 0) {
        res.scheduler_set = true;
      } else {
        res.last_errno = rc;
      }
    }
  }

  if (cfg.cpu_affinity >= 0 && cfg.cpu_affinity < CPU_SETSIZE) {
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(cfg.cpu_affinity, &cpuset);
    const int rc = pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);
    if (rc == 0) {
      res.affinity_set = true;
    } else {
      res.last_errno = rc;
    }
  }
#else
  (void)cfg;
#endif
  return res;
}

}  // namespace rcs
