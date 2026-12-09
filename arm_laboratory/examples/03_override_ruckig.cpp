#include <chrono>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "modules/runtime/robot_runtime.hpp"
#include "modules/runtime/site_config.hpp"

// Online jerk-limited Override & FirmwareRuckig example for arm_laboratory.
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

  const std::vector<double> home = arm.positions_si();
  std::vector<double> target_a = home;
  std::vector<double> target_b = home;
  target_a[0] += 0.025;
  target_b[0] += 0.010;
  if (target_a.size() > 1) {
    target_a[1] += 0.06;
    target_b[1] -= 0.03;
  }

  std::cout << "[STEP 1] Continuous Override retargeting (target_a -> target_b)...\n";
  for (int step = 0; step < 30; ++step) {
    const auto& cmd = (step < 15) ? target_a : target_b;
    if (const auto e = arm.move_override(cmd, 0.25); e != rcs::ErrorCode::None) {
      std::cerr << "[ERROR] move_override failed: " << rcs::error_code_name(e) << '\n';
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  (void)arm.stop();
  std::cout << "  Stopped Override at P1=" << arm.positions_si()[0] << " m\n";

  std::cout << "[STEP 2] FirmwareRuckig move to target_a, retarget mid-flight to home...\n";
  (void)arm.move_ruckig(target_a, 0.25, /*wait=*/false);
  std::this_thread::sleep_for(std::chrono::milliseconds(120));
  if (const auto e = arm.move_ruckig(home, 0.25, /*wait=*/true); e != rcs::ErrorCode::None) {
    std::cerr << "[ERROR] move_ruckig failed: " << rcs::error_code_name(e) << '\n';
  }
  std::cout << "  Ruckig completed at P1=" << arm.positions_si()[0] << " m\n";

  (void)arm.disable();
  runtime.stop();
  return 0;
}
