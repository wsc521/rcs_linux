#include <chrono>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

#include "modules/runtime/robot_runtime.hpp"
#include "modules/runtime/site_config.hpp"

// Safe read-only state inspection for arm_laboratory (never enables drives).
// Mode is selected solely by arm_laboratory/run_options.yaml (site.active_mode).
int main() {
  rcs::runtime::SiteRuntimeConfig cfg{};
  std::string err;
  if (!rcs::runtime::load_site_config("arm_laboratory", cfg, err)) {
    std::cerr << "[ERROR] Failed to load site config: " << err << '\n';
    return 1;
  }

  rcs::runtime::RobotRuntime runtime;
  if (!runtime.init(cfg, err) || !runtime.start()) {
    std::cerr << "[ERROR] Runtime startup failed: " << err << '\n';
    return 1;
  }
  if (!runtime.wait_until_ready(5000)) {
    std::cerr << "[WARN] Fieldbus not operational within timeout; reading current snapshot.\n";
  }

  const auto& arm = runtime.arm();
  std::cout << std::fixed << std::setprecision(4);
  for (int k = 0; k < 5; ++k) {
    const auto sys = runtime.system_state();
    const auto fb = arm.feedback();
    std::cout << "Sample " << (k + 1) << "/5"
              << " | sim=" << sys.sim_mode
              << " ethercat_op=" << sys.ethercat_operational
              << " cycle_us=" << sys.rt_cycle_time_us
              << " max_jitter_us=" << sys.rt_max_jitter_us
              << " | arm=" << rcs::arm_state_name(fb.state)
              << " err=" << rcs::error_code_name(fb.error_code)
              << " pos_si=[";
    for (std::size_t j = 0; j < fb.num_joints; ++j) {
      if (j > 0) {
        std::cout << ", ";
      }
      std::cout << fb.actual_pos_si[j];
    }
    std::cout << "]\n";
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

  runtime.stop();
  return 0;
}
