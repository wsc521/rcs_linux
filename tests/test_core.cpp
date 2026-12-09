#include <atomic>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <thread>
#include <vector>

#include "communication/rcs_server.hpp"
#include "core/safety_guard.hpp"
#include "core/seqlock.hpp"
#include "core/spsc_queue.hpp"
#include "core/watchdog.hpp"

namespace {

int g_failures = 0;

#define EXPECT_TRUE(cond)                                                              \
  do {                                                                                 \
    if (!(cond)) {                                                                     \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " (" #cond ")\n";       \
      ++g_failures;                                                                    \
    }                                                                                  \
  } while (0)

#define EXPECT_EQ(a, b)                                                                \
  do {                                                                                 \
    if ((a) != (b)) {                                                                  \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " (" #a " != " #b ")\n";\
      ++g_failures;                                                                    \
    }                                                                                  \
  } while (0)

#define EXPECT_NEAR(a, b, tol)                                                         \
  do {                                                                                 \
    if (std::abs((a) - (b)) > (tol)) {                                                 \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " (|" << (a) << " - "   \
                << (b) << "| > " << (tol) << ")\n";                                    \
      ++g_failures;                                                                    \
    }                                                                                  \
  } while (0)

void test_spsc_queue() {
  rcs::SpscQueue<int, 4> q;
  int out = -1;
  EXPECT_TRUE(q.empty());
  EXPECT_TRUE(!q.try_pop(out));

  EXPECT_TRUE(q.try_push(10));
  EXPECT_TRUE(q.try_push(20));
  EXPECT_TRUE(q.try_push(30));
  EXPECT_TRUE(!q.try_push(40));  // Full (capacity 4 -> 3 usable slots)
  EXPECT_EQ(q.size_approx(), 3U);

  EXPECT_TRUE(q.try_pop(out));
  EXPECT_EQ(out, 10);
  EXPECT_TRUE(q.try_push(40));  // Wrap-around push

  int latest = 0;
  EXPECT_TRUE(q.drain_to_latest(latest));
  EXPECT_EQ(latest, 40);
  EXPECT_TRUE(q.empty());
  EXPECT_TRUE(!q.drain_to_latest(latest));
}

struct SamplePod {
  uint64_t a = 0;
  uint64_t b = 0;
  uint64_t checksum = 0;
};

void test_seqlock_concurrent() {
  rcs::SeqLock<SamplePod> lock;
  lock.write(SamplePod{1, 2, 3});

  SamplePod out{};
  EXPECT_TRUE(lock.try_read(out));
  EXPECT_EQ(out.a, 1U);
  EXPECT_EQ(out.b, 2U);
  EXPECT_EQ(out.checksum, 3U);

  std::atomic<bool> done{false};
  std::thread writer([&]() {
    for (uint64_t i = 1; i <= 50000; ++i) {
      lock.write(SamplePod{i, i * 2, i * 3});
    }
    done.store(true, std::memory_order_release);
  });

  uint64_t consistent_reads = 0;
  while (!done.load(std::memory_order_acquire)) {
    SamplePod snap{};
    if (lock.try_read(snap)) {
      EXPECT_EQ(snap.b, snap.a * 2);
      EXPECT_EQ(snap.checksum, snap.a * 3);
      ++consistent_reads;
    }
  }
  writer.join();
  EXPECT_TRUE(consistent_reads > 0);
}

void test_safety_guard() {
  const std::array<rcs::JointLimitSpec, 2> limits = {{
      {0.0, 2.0, 0.5},
      {-1.0, 1.0, 1.0},
  }};

  // Valid boundary values
  const std::array<double, 2> valid_targets = {2.0, -1.0};
  EXPECT_EQ(rcs::validate_joint_targets(valid_targets, limits), rcs::ErrorCode::None);

  // NaN / Inf rejection
  const std::array<double, 2> nan_targets = {std::numeric_limits<double>::quiet_NaN(), 0.0};
  EXPECT_EQ(rcs::validate_joint_targets(nan_targets, limits), rcs::ErrorCode::NonFiniteInput);

  const std::array<double, 2> inf_targets = {0.5, std::numeric_limits<double>::infinity()};
  EXPECT_EQ(rcs::validate_joint_targets(inf_targets, limits), rcs::ErrorCode::NonFiniteInput);

  // Soft limit violation
  const std::array<double, 2> oob_targets = {2.01, 0.0};
  EXPECT_EQ(rcs::validate_joint_targets(oob_targets, limits), rcs::ErrorCode::LimitExceeded);

  // Size mismatch
  const std::array<double, 1> short_targets = {0.5};
  EXPECT_EQ(rcs::validate_joint_targets(short_targets, limits), rcs::ErrorCode::InvalidCmd);

  // Slew-rate clamping over dt = 0.001 s -> max step [0.0005, 0.001]
  const std::array<double, 2> cur = {0.0, 0.0};
  const std::array<double, 2> desired = {1.0, -1.0};
  std::array<double, 2> cmd{};
  EXPECT_EQ(rcs::clamp_joint_step(cur, desired, limits, 0.001, cmd), rcs::ErrorCode::None);
  EXPECT_NEAR(cmd[0], 0.0005, 1e-12);
  EXPECT_NEAR(cmd[1], -0.001, 1e-12);

  // Invalid dt rejected
  EXPECT_EQ(rcs::clamp_joint_step(cur, desired, limits, 0.0, cmd), rcs::ErrorCode::InvalidCmd);
  EXPECT_EQ(rcs::clamp_joint_step(cur, desired, limits, -0.001, cmd), rcs::ErrorCode::InvalidCmd);

  // Inverted or NaN limits must be rejected without UB
  const std::array<rcs::JointLimitSpec, 2> inverted_limits = {{
      {2.0, 0.0, 0.5},
      {-1.0, 1.0, 1.0},
  }};
  EXPECT_EQ(rcs::validate_joint_targets(valid_targets, inverted_limits),
            rcs::ErrorCode::InvalidCmd);
  EXPECT_EQ(rcs::clamp_joint_step(cur, desired, inverted_limits, 0.001, cmd),
            rcs::ErrorCode::InvalidCmd);

  const std::array<rcs::JointLimitSpec, 2> nan_limits = {{
      {std::numeric_limits<double>::quiet_NaN(), 2.0, 0.5},
      {-1.0, 1.0, 1.0},
  }};
  EXPECT_EQ(rcs::validate_joint_targets(valid_targets, nan_limits), rcs::ErrorCode::InvalidCmd);

  // Partial failure in clamp_joint_step must NOT mutate out_cmd_si
  std::array<double, 2> sentinel_cmd = {0.123, -0.456};
  const std::array<double, 2> partial_nan = {0.5, std::numeric_limits<double>::quiet_NaN()};
  EXPECT_EQ(rcs::clamp_joint_step(cur, partial_nan, limits, 0.001, sentinel_cmd),
            rcs::ErrorCode::NonFiniteInput);
  EXPECT_NEAR(sentinel_cmd[0], 0.123, 1e-12);
  EXPECT_NEAR(sentinel_cmd[1], -0.456, 1e-12);

  // Starting outside soft limits must slew back smoothly (<= max_step) without teleporting to boundary
  const std::array<double, 2> oob_cur = {-0.05, 1.2};
  const std::array<double, 2> in_bounds_des = {0.1, 0.0};
  EXPECT_EQ(rcs::clamp_joint_step(oob_cur, in_bounds_des, limits, 0.001, cmd), rcs::ErrorCode::None);
  EXPECT_NEAR(cmd[0], -0.05 + 0.0005, 1e-12);
  EXPECT_NEAR(cmd[1], 1.2 - 0.001, 1e-12);
  // Desired further out of bounds must hold current position (never move further outside limits)
  const std::array<double, 2> further_oob = {-0.5, 2.0};
  EXPECT_EQ(rcs::clamp_joint_step(oob_cur, further_oob, limits, 0.001, cmd), rcs::ErrorCode::None);
  EXPECT_NEAR(cmd[0], -0.05 + 0.0005, 1e-12);
  EXPECT_NEAR(cmd[1], 1.2 - 0.001, 1e-12);
}

void test_graded_watchdog() {
  rcs::WatchdogConfig cfg{};
  cfg.stream_timeout_ns = 20'000'000ULL;
  cfg.override_timeout_ns = 50'000'000ULL;
  cfg.heartbeat_timeout_ns = 500'000'000ULL;

  rcs::GradedWatchdog wd(cfg);
  const uint64_t t0 = 1'000'000'000ULL;

  // Unarmed stream/override must fail-closed during active motion
  EXPECT_EQ(wd.check(t0, rcs::ArmState::Moving, rcs::MotionMode::Streaming),
            rcs::WatchdogStatus::StreamTimeout);
  EXPECT_EQ(wd.check(t0, rcs::ArmState::Moving, rcs::MotionMode::Override),
            rcs::WatchdogStatus::OverrideTimeout);

  wd.feed_heartbeat(t0);
  wd.feed_stream(t0);

  // Within stream timeout
  EXPECT_EQ(wd.check(t0 + 19'000'000ULL, rcs::ArmState::Moving, rcs::MotionMode::Streaming),
            rcs::WatchdogStatus::Ok);
  // Exceeds 20 ms stream timeout
  EXPECT_EQ(wd.check(t0 + 21'000'000ULL, rcs::ArmState::Moving, rcs::MotionMode::Streaming),
            rcs::WatchdogStatus::StreamTimeout);
  // Override mode tolerates 40 ms, trips past 50 ms
  EXPECT_EQ(wd.check(t0 + 40'000'000ULL, rcs::ArmState::Moving, rcs::MotionMode::Override),
            rcs::WatchdogStatus::Ok);
  EXPECT_EQ(wd.check(t0 + 51'000'000ULL, rcs::ArmState::Moving, rcs::MotionMode::Override),
            rcs::WatchdogStatus::OverrideTimeout);
  // General heartbeat timeout in Idle
  EXPECT_EQ(wd.check(t0 + 501'000'000ULL, rcs::ArmState::Idle, rcs::MotionMode::Sequential),
            rcs::WatchdogStatus::HeartbeatTimeout);
  // Disabled ignores heartbeat timeout
  EXPECT_EQ(wd.check(t0 + 900'000'000ULL, rcs::ArmState::Disabled, rcs::MotionMode::Sequential),
            rcs::WatchdogStatus::Ok);
  // Non-monotonic timestamp (now < prev) must not underflow into false timeout
  EXPECT_EQ(wd.check(t0 - 10'000'000ULL, rcs::ArmState::Moving, rcs::MotionMode::Streaming),
            rcs::WatchdogStatus::Ok);
}

void test_control_lease() {
  rcs::comm::ControlLease lease;
  std::string s1;
  std::string s2;
  const uint64_t t0 = 1000;
  const uint64_t ttl = 2000;

  // Reject empty client_id and zero TTL
  EXPECT_TRUE(!lease.acquire("", t0, ttl, false, s1));
  EXPECT_TRUE(!lease.acquire("client_a", t0, 0, false, s1));

  EXPECT_TRUE(lease.acquire("client_a", t0, ttl, false, s1));
  EXPECT_TRUE(lease.validate(s1, t0 + 1000));
  EXPECT_TRUE(!lease.acquire("client_b", t0 + 1000, ttl, false, s2));  // Single-writer lock
  EXPECT_TRUE(lease.acquire("client_b", t0 + 1000, ttl, true, s2));    // Force takeover
  EXPECT_TRUE(!lease.validate(s1, t0 + 1100));
  EXPECT_TRUE(lease.validate(s2, t0 + 2500));
  EXPECT_TRUE(!lease.validate(s2, t0 + 3001));  // Expired

  // Overflow-safe TTL saturates instead of wrapping around
  std::string s3;
  const uint64_t near_max = std::numeric_limits<uint64_t>::max() - 10ULL;
  EXPECT_TRUE(lease.acquire("client_c", near_max, 1000ULL, false, s3));
  EXPECT_TRUE(lease.validate(s3, std::numeric_limits<uint64_t>::max()));

  // Release invalidates active lease and allows new client without force_takeover
  EXPECT_TRUE(!lease.release("wrong-session"));
  EXPECT_TRUE(lease.release(s3));
  EXPECT_TRUE(!lease.validate(s3, near_max));
  EXPECT_TRUE(lease.acquire("client_d", t0, ttl, false, s1));
}

}  // namespace

int main() {
  test_spsc_queue();
  test_seqlock_concurrent();
  test_safety_guard();
  test_graded_watchdog();
  test_control_lease();

  if (g_failures > 0) {
    std::cerr << "test_core FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_core PASSED.\n";
  return 0;
}
