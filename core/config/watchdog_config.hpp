#pragma once

#include <cstdint>
#include <string>

#include "core/watchdog.hpp"

namespace YAML {
class Node;
}

namespace rcs::config {

bool parse_watchdog_yaml(const YAML::Node& root,
                         WatchdogConfig& out_wd,
                         uint32_t& out_lease_ttl_ms,
                         std::string& err);

bool load_watchdog_config(const std::string& path,
                          WatchdogConfig& out_wd,
                          uint32_t& out_lease_ttl_ms,
                          std::string& err);

}  // namespace rcs::config
