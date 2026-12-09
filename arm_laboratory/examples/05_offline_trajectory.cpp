#include <cmath>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <string>
#include <vector>

#include "modules/runtime/robot_runtime.hpp"
#include "modules/runtime/site_config.hpp"

// Offline trajectory buffer example for arm_laboratory.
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

  constexpr std::size_t kNumPoints = 600;
  const std::vector<double> start = arm.positions_si();
  std::vector<rcs::arm::TrajectoryPointPod> traj(kNumPoints);
  for (std::size_t k = 0; k < kNumPoints; ++k) {
    const double u = static_cast<double>(k) / static_cast<double>(kNumPoints - 1);
    const double s = 0.5 * (1.0 - std::cos(2.0 * std::numbers::pi * u));
    for (std::size_t j = 0; j < start.size(); ++j) {
      traj[k].joint_pos_si[j] = start[j];
    }
    traj[k].joint_pos_si[0] += 0.015 * s;
    if (start.size() > 1) {
      traj[k].joint_pos_si[1] += 0.04 * s;
    }
  }

  std::cout << "[STEP 1] Uploading & executing " << traj.size()
            << " offline trajectory points...\n";
  if (const auto e = arm.execute_offline_trajectory(traj, /*wait=*/true);
      e != rcs::ErrorCode::None) {
    std::cerr << "[ERROR] Offline trajectory failed: " << rcs::error_code_name(e) << '\n';
  }
  const auto end = arm.positions_si();
  std::cout << "[DONE] Final pos_si=[P1=" << end[0] << " m"
            << (end.size() > 1 ? ", J1=" + std::to_string(end[1]) + " rad" : "") << "]\n";

  (void)arm.disable();
  runtime.stop();
  return 0;
}
