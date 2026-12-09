#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <span>
#include <string>
#include <thread>

#include "modules/runtime/robot_runtime.hpp"
#include "modules/runtime/site_config.hpp"

namespace {

struct RtSineState {
  std::atomic<bool> active{false};
  std::atomic<bool> finished{false};
  bool latched_start = false;
  uint32_t step = 0;
  uint32_t total_steps = 1000;
  double freq_hz = 1.0;
  double amp_p1_m = 0.005;
  double amp_j1_rad = 0.02;
  std::array<double, rcs::kMaxJoints> start_pos_si{};
  std::array<double, rcs::kMaxJoints> cmd_pos_si{};
};

// [RT] Executed directly inside the 1 ms RT control loop (zero-alloc, zero-lock, noexcept).
void sine_stream_rt_callback(const rcs::runtime::RtCycleContext& ctx, void* user_ctx) noexcept {
  auto* st = static_cast<RtSineState*>(user_ctx);
  if (st == nullptr || !st->active.load(std::memory_order_acquire) || !ctx.fieldbus_ok) {
    return;
  }

  const std::size_t n = ctx.arm.parameters().num_joints;
  if (!st->latched_start) {
    st->start_pos_si = ctx.arm.drive().actual_pos_si();
    st->cmd_pos_si = st->start_pos_si;
    st->step = 0;
    st->latched_start = true;
  }

  if (st->step >= st->total_steps) {
    (void)ctx.arm.stop_rt(ctx.now_ns);
    st->active.store(false, std::memory_order_release);
    st->finished.store(true, std::memory_order_release);
    return;
  }

  const double t_s = static_cast<double>(st->step) * ctx.dt_s;
  const double phase = 2.0 * std::numbers::pi * st->freq_hz * t_s;
  const double envelope = 0.5 * (1.0 - std::cos(phase));

  st->cmd_pos_si = st->start_pos_si;
  if (n > 0) {
    st->cmd_pos_si[0] += st->amp_p1_m * envelope;
  }
  if (n > 1) {
    st->cmd_pos_si[1] += st->amp_j1_rad * envelope;
  }

  (void)ctx.arm.stream_position_rt(std::span<const double>(st->cmd_pos_si.data(), n), ctx.now_ns);
  ++st->step;
}

}  // namespace

// High-rate 1 kHz [RT] streaming example for arm_laboratory.
// Mode is selected solely by arm_laboratory/run_options.yaml (site.active_mode).
int main() {
  rcs::runtime::SiteRuntimeConfig cfg{};
  std::string err;
  if (!rcs::runtime::load_site_config("arm_laboratory", cfg, err)) {
    std::cerr << "[ERROR] " << err << '\n';
    return 1;
  }

  RtSineState rt_state{};
  rcs::runtime::RobotRuntime runtime;
  if (!runtime.init(cfg, err)) {
    std::cerr << "[ERROR] " << err << '\n';
    return 1;
  }
  runtime.set_rt_callback(&sine_stream_rt_callback, &rt_state);

  if (!runtime.start() || !runtime.wait_until_ready(5000)) {
    std::cerr << "[ERROR] Failed to start runtime.\n";
    return 1;
  }

  auto& arm = runtime.arm();
  std::cout << std::fixed << std::setprecision(5);

  if (const auto e = arm.enable(); e != rcs::ErrorCode::None) {
    std::cerr << "[ERROR] Enable failed: " << rcs::error_code_name(e) << '\n';
    runtime.stop();
    return 1;
  }

  std::cout << "[STEP 1] Running 1 kHz [RT] sinusoidal streaming for 1.0 s...\n";
  rt_state.active.store(true, std::memory_order_release);

  while (!rt_state.finished.load(std::memory_order_acquire) && runtime.is_running()) {
    const auto pos = arm.positions_si();
    std::cout << "  pos_si=[P1=" << pos[0] << " m"
              << (pos.size() > 1 ? ", J1=" + std::to_string(pos[1]) + " rad" : "") << "]\n";
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

  std::cout << "[DONE] 1 kHz RT streaming finished (state=" << rcs::arm_state_name(arm.state())
            << ", err=" << rcs::error_code_name(arm.error_code()) << ").\n";

  (void)arm.disable();
  runtime.stop();
  return 0;
}
