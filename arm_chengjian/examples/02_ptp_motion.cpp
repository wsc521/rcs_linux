#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "modules/runtime/robot_runtime.hpp"
#include "modules/runtime/site_config.hpp"

// Joint-space PTP motion (S-Curve + Trapezoidal) for arm_chengjian.
// Mode is selected solely by arm_chengjian/run_options.yaml (site.active_mode).
int main() {
  rcs::runtime::SiteRuntimeConfig cfg{};
  std::string err;
  if (!rcs::runtime::load_site_config("arm_chengjian", cfg, err)) {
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
  target[0] += 0.05;  // +50 mm on P1
  if (target.size() > 1) {
    target[1] += 0.05;  // +0.05 rad on J1
  }

  std::cout << "[STEP 1] Chengjian PTP S-Curve move...\n";
  if (const auto e = arm.move_ptp_scurve(target, 0.2, true); e != rcs::ErrorCode::None) {
    std::cerr << "[ERROR] S-Curve PTP failed: " << rcs::error_code_name(e) << '\n';
  }
  std::cout << "  Reached P1=" << arm.positions_si()[0] << " m\n";

  std::cout << "[STEP 2] Chengjian PTP Trapezoidal return...\n";
  if (const auto e = arm.move_ptp_trapezoidal(home, 0.2, true); e != rcs::ErrorCode::None) {
    std::cerr << "[ERROR] Trapezoidal PTP failed: " << rcs::error_code_name(e) << '\n';
  }
  std::cout << "  Returned P1=" << arm.positions_si()[0] << " m\n";

  (void)arm.disable();
  runtime.stop();
  return 0;
}
