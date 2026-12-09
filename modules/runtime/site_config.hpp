#pragma once

#include <cstdint>
#include <string>

#include "communication/rcs_server.hpp"
#include "core/watchdog.hpp"
#include "hardware/igh_master.hpp"
#include "modules/arm/joint_config.hpp"
#include "modules/gripper/gripper_module.hpp"

namespace rcs::runtime {

struct RuntimeSettings {
  std::string site_name = "default";
  std::string active_mode = "default";
  std::string description;
  bool sim_mode = true;
  bool use_tcp = true;
  int rt_prio = -1;       // <0 = auto (80 hardware, 0 sim)
  int cpu_affinity = -1;  // -1 = unset
  uint64_t max_cycles = 0;
  bool enable_server = false;
};

struct SiteRuntimeConfig {
  RuntimeSettings runtime{};
  arm::ArmParameters arm_params = arm::make_default_tbm_arm_parameters();
  gripper::GripperHwConfigPod gripper_cfg = gripper::make_default_gripper_config();
  WatchdogConfig watchdog_cfg{};
  uint32_t lease_ttl_ms = 2000;
  comm::EndpointConfig endpoint_cfg{};
  comm::EndpointConfig tcp_profile_endpoints{};
  bool has_tcp_profile = false;
  hal::IghMasterConfig igh_cfg = hal::make_default_tbm_igh_config();
  bool has_ethercat_cfg = false;
};

// Locate project root containing <site_dir>/run_options.yaml (checks CWD, parents, RCS_SOURCE_DIR).
std::string find_project_root_for_site(const std::string& site_dir);

// Load a site's run_options.yaml (<root>/<site_dir>/run_options.yaml).
// Reads the single `site.active_mode` selector (unless mode_override is passed for tests/CLI).
// Editing YAML requires ZERO C++ recompilation.
bool load_site_config(const std::string& site_dir,
                      SiteRuntimeConfig& out,
                      std::string& err,
                      const std::string& mode_override = {},
                      const std::string& project_root = {});

// Load directly from an explicit run_options.yaml file path.
bool load_site_runtime_file(const std::string& options_yaml_path,
                            SiteRuntimeConfig& out,
                            std::string& err,
                            const std::string& mode_override = {});

// Parse optional CLI overrides (--site, --mode, --sim/--hw, --tcp/--ipc, --cycles, --rt-prio,
// --cpu, --telemetry-udp) on top of default_site_dir/run_options.yaml.
bool load_site_config_from_args(int argc,
                                char** argv,
                                const std::string& default_site_dir,
                                SiteRuntimeConfig& out,
                                bool& out_show_help,
                                std::string& err);

}  // namespace rcs::runtime
