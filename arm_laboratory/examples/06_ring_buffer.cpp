#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <span>
#include <string>
#include <thread>
#include <vector>

#include "modules/runtime/robot_runtime.hpp"
#include "modules/runtime/site_config.hpp"

// Dynamic RingBuffer continuous chunked trajectory example for arm_laboratory.
// Mode is selected solely by arm_laboratory/run_options.yaml (site.active_mode).
int main() {
  rcs::runtime::SiteRuntimeConfig cfg{};
  std::string err;
  if (!rcs::runtime::load_site_config("arm_laboratory", cfg, err)) {
    std::cerr << "[ERROR] " << err << '\n';
    return 1;
  }

  rcs::runtime::RobotRuntime runtime;
  if (!runtime.init(cfg, err) || !runtime.start() || !runtime.wait_until_ready(5000)) {
    std::cerr << "[ERROR] Failed to start runtime: " << err << '\n';
    return 1;
  }

  auto& arm = runtime.arm();
  std::cout << std::fixed << std::setprecision(4);

  if (const auto e = arm.enable(); e != rcs::ErrorCode::None) {
    std::cerr << "[ERROR] Enable failed: " << rcs::error_code_name(e) << '\n';
    runtime.stop();
    return 1;
  }

  constexpr std::size_t kTotalPoints = 500;
  constexpr std::size_t kChunkSize = 50;
  const std::vector<double> start = arm.positions_si();
  std::vector<rcs::arm::TrajectoryPointPod> full_traj(kTotalPoints);
  for (std::size_t k = 0; k < kTotalPoints; ++k) {
    const double u = static_cast<double>(k) / static_cast<double>(kTotalPoints - 1);
    const double s = 0.5 * (1.0 - std::cos(2.0 * std::numbers::pi * u));
    for (std::size_t j = 0; j < start.size(); ++j) {
      full_traj[k].joint_pos_si[j] = start[j];
    }
    full_traj[k].joint_pos_si[0] += 0.012 * s;
    if (start.size() > 1) {
      full_traj[k].joint_pos_si[1] += 0.035 * s;
    }
  }

  const std::size_t prefill = std::min(kChunkSize * 2, full_traj.size());
  std::cout << "[STEP 1] Pre-filling " << prefill << " points into RingBuffer...\n";
  if (const auto e = arm.append_ring_buffer(std::span(full_traj).first(prefill));
      e != rcs::ErrorCode::None) {
    std::cerr << "[ERROR] Pre-fill failed: " << rcs::error_code_name(e) << '\n';
    (void)arm.disable();
    runtime.stop();
    return 1;
  }

  std::cout << "[STEP 2] Starting RingBuffer playback and streaming remaining chunks...\n";
  if (const auto e = arm.start_ring_buffer(); e != rcs::ErrorCode::None) {
    std::cerr << "[ERROR] start_ring_buffer failed: " << rcs::error_code_name(e) << '\n';
    (void)arm.disable();
    runtime.stop();
    return 1;
  }

  std::size_t sent = prefill;
  while (sent < full_traj.size()) {
    const std::size_t n = std::min(kChunkSize, full_traj.size() - sent);
    if (const auto e = arm.append_ring_buffer(std::span(full_traj).subspan(sent, n));
        e != rcs::ErrorCode::None) {
      std::cerr << "[ERROR] append_ring_buffer failed: " << rcs::error_code_name(e) << '\n';
      break;
    }
    sent += n;
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  }

  if (!arm.wait_until_idle(5000)) {
    std::cerr << "[WARN] Arm did not reach Idle within timeout (state="
              << rcs::arm_state_name(arm.state()) << ").\n";
  }

  const auto end = arm.positions_si();
  std::cout << "[DONE] RingBuffer completed at pos_si=[P1=" << end[0] << " m"
            << (end.size() > 1 ? ", J1=" + std::to_string(end[1]) + " rad" : "") << "]\n";

  (void)arm.disable();
  runtime.stop();
  return 0;
}
