#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "comm/rcs_server.hpp"
#include "core/watchdog.hpp"
#include "hal/igh_master.hpp"
#include "modules/arm/joint_config.hpp"

namespace rcs::app {

struct ConfigPaths {
  std::string config_path;
  std::string endpoints_config;
  std::string arm_config;
  std::string watchdog_config;
  std::string ethercat_config;
};

struct AppConfig {
  arm::ArmParameters arm_params = arm::make_default_tbm_arm_parameters();
  WatchdogConfig watchdog_cfg{};
  uint32_t lease_ttl_ms = 2000;
  comm::EndpointConfig endpoint_cfg{};
  comm::EndpointConfig tcp_profile_endpoints{};
  bool has_tcp_profile = false;
  hal::IghMasterConfig igh_cfg = hal::make_default_tbm_igh_config();
  bool has_ethercat_cfg = false;
};

bool load_arm_config_file(const std::string& path, arm::ArmParameters& out, std::string& err);

bool load_watchdog_config_file(const std::string& path,
                               WatchdogConfig& out_wd,
                               uint32_t& out_lease_ttl_ms,
                               std::string& err);

bool load_endpoints_config_file(const std::string& path,
                                comm::EndpointConfig& out,
                                comm::EndpointConfig* out_tcp_profile,
                                bool* out_has_tcp_profile,
                                std::string& err);

bool load_ethercat_config_file(const std::string& path,
                               std::size_t num_joints,
                               hal::IghMasterConfig& out,
                               std::string& err);

bool load_app_config(const ConfigPaths& paths,
                     bool require_ethercat,
                     AppConfig& out,
                     std::string& err);

bool parse_telemetry_udp_arg(const std::string& spec,
                             std::string& out_host,
                             uint16_t& out_port,
                             std::string& err);

}  // namespace rcs::app
