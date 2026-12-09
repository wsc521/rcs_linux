#include <iostream>
#include <string>

#include "modules/runtime/robot_runtime.hpp"
#include "modules/runtime/site_config.hpp"

#ifndef RCS_DEFAULT_SITE_DIR
#define RCS_DEFAULT_SITE_DIR "arm_laboratory"
#endif

namespace {

void print_usage(const char* prog) {
  std::cout << "Usage: " << prog
            << " [--site DIR] [--mode NAME] [--sim|--hw] [--tcp|--ipc] [--cycles N]"
               " [--rt-prio P] [--cpu C] [--telemetry-udp HOST:PORT]\n"
            << "With no arguments, loads " << RCS_DEFAULT_SITE_DIR
            << "/run_options.yaml (site.active_mode, zero C++ recompilation on config edits).\n";
}

}  // namespace

int main(int argc, char** argv) {
  rcs::runtime::SiteRuntimeConfig cfg{};
  bool show_help = false;
  std::string err;
  if (!rcs::runtime::load_site_config_from_args(argc, argv, RCS_DEFAULT_SITE_DIR, cfg, show_help,
                                                err)) {
    std::cerr << "[ERROR] " << err << '\n';
    print_usage(argv[0]);
    return 1;
  }
  if (show_help) {
    print_usage(argv[0]);
    return 0;
  }

  cfg.runtime.enable_server = true;

  rcs::runtime::RobotRuntime runtime;
  if (!runtime.init(cfg, err)) {
    std::cerr << "[ERROR] " << err << '\n';
    return 1;
  }
  return runtime.run_blocking();
}
