#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <numbers>
#include <span>
#include <string>
#include <thread>
#include <vector>

#include "modules/runtime/robot_runtime.hpp"
#include "modules/runtime/site_config.hpp"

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

struct RtHookState {
  std::atomic<bool> active{false};
  std::atomic<bool> done{false};
  std::atomic<uint32_t> executed_cycles{0};
  std::array<double, rcs::kMaxJoints> start_pos{};
  bool latched = false;
  uint32_t step = 0;
};

// [RT] Zero-alloc 1 kHz callback testing direct ArmController::stream_position_rt + feedforward.
void test_rt_callback(const rcs::runtime::RtCycleContext& ctx, void* user_ctx) noexcept {
  auto* st = static_cast<RtHookState*>(user_ctx);
  if (st == nullptr || !st->active.load(std::memory_order_acquire) || !ctx.fieldbus_ok) {
    return;
  }
  const std::size_t n = ctx.arm.parameters().num_joints;
  if (!st->latched) {
    st->start_pos = ctx.arm.drive().actual_pos_si();
    st->latched = true;
    st->step = 0;
  }
  if (st->step >= 120) {
    ctx.arm.clear_feedforward_rt();
    (void)ctx.arm.stop_rt(ctx.now_ns);
    st->active.store(false, std::memory_order_release);
    st->done.store(true, std::memory_order_release);
    return;
  }

  const double u = static_cast<double>(st->step) / 120.0;
  std::array<double, rcs::kMaxJoints> target = st->start_pos;
  target[0] += 0.004 * std::sin(std::numbers::pi * u);
  std::array<double, rcs::kMaxJoints> vel_ff{};
  std::array<double, rcs::kMaxJoints> torque_ff{};
  (void)ctx.arm.set_feedforward_rt(std::span<const double>(vel_ff.data(), n),
                                   std::span<const double>(torque_ff.data(), n));
  (void)ctx.arm.stream_position_rt(std::span<const double>(target.data(), n), ctx.now_ns);
  ++st->step;
  st->executed_cycles.fetch_add(1, std::memory_order_relaxed);
}

void test_arm_api_all_motion_modes() {
  rcs::runtime::SiteRuntimeConfig cfg{};
  std::string err;
  EXPECT_TRUE(rcs::runtime::load_site_config("arm_laboratory", cfg, err, "sim_2axis",
                                             RCS_SOURCE_DIR));
  cfg.runtime.enable_server = false;

  RtHookState hook_state{};
  rcs::runtime::RobotRuntime runtime;
  EXPECT_TRUE(runtime.init(cfg, err));
  runtime.set_rt_callback(&test_rt_callback, &hook_state);
  EXPECT_TRUE(runtime.start());
  EXPECT_TRUE(runtime.wait_until_ready(3000));

  auto& arm = runtime.arm();
  EXPECT_EQ(arm.num_joints(), 2U);
  EXPECT_EQ(arm.enable(3000), rcs::ErrorCode::None);
  EXPECT_TRUE(arm.is_enabled());

  // 1. PTP S-Curve and Trapezoidal
  const std::vector<double> p_home = arm.positions_si();
  const std::vector<double> p1 = {p_home[0] + 0.01, p_home[1] + 0.03};
  EXPECT_EQ(arm.move_ptp_scurve(p1, 0.3, true, 10000), rcs::ErrorCode::None);
  EXPECT_NEAR(arm.positions_si()[0], p1[0], 1e-3);
  EXPECT_NEAR(arm.positions_si()[1], p1[1], 1e-3);

  EXPECT_EQ(arm.move_ptp_trapezoidal(p_home, 0.3, true, 10000), rcs::ErrorCode::None);
  EXPECT_NEAR(arm.positions_si()[0], p_home[0], 1e-3);
  EXPECT_NEAR(arm.positions_si()[1], p_home[1], 1e-3);

  // 2. Override & FirmwareRuckig
  const std::vector<double> p2 = {p_home[0] + 0.015, p_home[1] + 0.04};
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(arm.move_override(p2, 0.3), rcs::ErrorCode::None);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(arm.stop(), rcs::ErrorCode::None);
  EXPECT_EQ(arm.move_ruckig(p_home, 0.3, true, 10000), rcs::ErrorCode::None);
  EXPECT_NEAR(arm.positions_si()[0], p_home[0], 1e-3);

  // 3. Offline trajectory buffer (1-call upload + execute)
  std::vector<rcs::arm::TrajectoryPointPod> offline_pts(150);
  for (std::size_t k = 0; k < offline_pts.size(); ++k) {
    const double u = static_cast<double>(k) / static_cast<double>(offline_pts.size() - 1);
    const double s = 0.5 * (1.0 - std::cos(2.0 * std::numbers::pi * u));
    offline_pts[k].joint_pos_si[0] = p_home[0] + 0.008 * s;
    offline_pts[k].joint_pos_si[1] = p_home[1] + 0.02 * s;
  }
  EXPECT_EQ(arm.execute_offline_trajectory(offline_pts, true, 10000), rcs::ErrorCode::None);
  EXPECT_NEAR(arm.positions_si()[0], p_home[0], 1e-3);

  // 4. RingBuffer continuous playback
  EXPECT_EQ(arm.append_ring_buffer(std::span(offline_pts).first(80)), rcs::ErrorCode::None);
  EXPECT_EQ(arm.start_ring_buffer(), rcs::ErrorCode::None);
  EXPECT_EQ(arm.append_ring_buffer(std::span(offline_pts).subspan(80)), rcs::ErrorCode::None);
  EXPECT_TRUE(arm.wait_until_idle(10000));
  EXPECT_NEAR(arm.positions_si()[0], p_home[0], 1e-3);

  // 5. Direct 1 kHz [RT] callback streaming + feedforward
  hook_state.active.store(true, std::memory_order_release);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!hook_state.done.load(std::memory_order_acquire) &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_TRUE(hook_state.done.load(std::memory_order_acquire));
  EXPECT_EQ(hook_state.executed_cycles.load(std::memory_order_acquire), 120U);
  EXPECT_EQ(arm.error_code(), rcs::ErrorCode::None);

  // 6. Explicit GripperApi lifecycle & open/close/stop
  auto& gripper = runtime.gripper();
  EXPECT_EQ(gripper.enable(2000), rcs::ErrorCode::None);
  EXPECT_TRUE(gripper.is_enabled());
  EXPECT_EQ(gripper.open(), rcs::ErrorCode::None);
  EXPECT_EQ(gripper.stop(), rcs::ErrorCode::None);
  EXPECT_EQ(gripper.close(), rcs::ErrorCode::None);
  EXPECT_EQ(gripper.disable(2000), rcs::ErrorCode::None);
  EXPECT_TRUE(!gripper.is_enabled());

  // 7. Clean disable, apply_config while disabled, & shutdown
  EXPECT_EQ(arm.disable(2000), rcs::ErrorCode::None);
  EXPECT_TRUE(!arm.is_enabled());
  EXPECT_EQ(arm.apply_config(cfg.arm_params), rcs::ErrorCode::None);
  runtime.stop();
  EXPECT_TRUE(runtime.cycle_count() > 200U);
}

}  // namespace

int main() {
  test_arm_api_all_motion_modes();

  if (g_failures > 0) {
    std::cerr << "test_arm_api_and_runtime FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_arm_api_and_runtime PASSED.\n";
  return 0;
}
