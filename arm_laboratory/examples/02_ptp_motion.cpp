#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "modules/runtime/robot_runtime.hpp"
#include "modules/runtime/site_config.hpp"

// Joint-space PTP motion (S-Curve + Trapezoidal) for arm_laboratory.
// Mode (hw_2axis / sim_2axis / hw_7axis / sim_7axis) is selected solely in
// arm_laboratory/run_options.yaml (site.active_mode) — zero C++ recompilation.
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

  const std::vector<double> home = arm.positions_si();
  std::vector<double> target = home;
  if (!target.empty()) {
    target[0] += 0.02;  // +20 mm on P1
  }
  if (target.size() > 1) {
    target[1] += 0.05;  // +0.05 rad on J1
  }

  std::cout << "[STEP 1] PTP S-Curve move to target...\n";
  if (const auto e = arm.move_ptp_scurve(target, 0.25, true); e != rcs::ErrorCode::None) {
    std::cerr << "[ERROR] S-Curve PTP failed: " << rcs::error_code_name(e) << '\n';
  }
  const auto mid = arm.positions_si();
  std::cout << "  Reached: [P1=" << mid[0] << " m"
            << (mid.size() > 1 ? ", J1=" + std::to_string(mid[1]) + " rad" : "") << "]\n";

  std::cout << "[STEP 2] PTP Trapezoidal return to start...\n";
  if (const auto e = arm.move_ptp_trapezoidal(home, 0.25, true); e != rcs::ErrorCode::None) {
    std::cerr << "[ERROR] Trapezoidal PTP failed: " << rcs::error_code_name(e) << '\n';
  }
  const auto end = arm.positions_si();
  std::cout << "  Returned: [P1=" << end[0] << " m"
            << (end.size() > 1 ? ", J1=" + std::to_string(end[1]) + " rad" : "") << "]\n";

  (void)arm.disable();
  runtime.stop();
  return 0;
}
