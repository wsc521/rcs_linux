#include "core/config/watchdog_config.hpp"

#include <yaml-cpp/yaml.h>

#include <limits>
#include <string>

#include "core/yaml_utils.hpp"

namespace rcs::config {

bool parse_watchdog_yaml(const YAML::Node& root,
                         WatchdogConfig& out_wd,
                         uint32_t& out_lease_ttl_ms,
                         std::string& err) {
  YAML::Node wd_node;
  if (!yaml_util::require_map(root, "watchdog", "watchdog_config", wd_node, err)) {
    return false;
  }

  constexpr int64_t kMaxTimeoutMs = 3'600'000LL;
  int64_t stream_ms = 0;
  int64_t override_ms = 0;
  int64_t heartbeat_ms = 0;
  if (!yaml_util::parse_ranged_int(wd_node, "stream_timeout_ms", "watchdog", 1, kMaxTimeoutMs,
                                   stream_ms, err) ||
      !yaml_util::parse_ranged_int(wd_node, "override_timeout_ms", "watchdog", 1, kMaxTimeoutMs,
                                   override_ms, err) ||
      !yaml_util::parse_ranged_int(wd_node, "heartbeat_timeout_ms", "watchdog", 1, kMaxTimeoutMs,
                                   heartbeat_ms, err) ||
      !yaml_util::parse_ranged_int(wd_node, "lease_ttl_ms", "watchdog", 1,
                                   static_cast<int64_t>(std::numeric_limits<uint32_t>::max()),
                                   out_lease_ttl_ms, err)) {
    return false;
  }

  out_wd.stream_timeout_ns = static_cast<uint64_t>(stream_ms) * 1'000'000ULL;
  out_wd.override_timeout_ns = static_cast<uint64_t>(override_ms) * 1'000'000ULL;
  out_wd.heartbeat_timeout_ns = static_cast<uint64_t>(heartbeat_ms) * 1'000'000ULL;
  return true;
}

bool load_watchdog_config(const std::string& path,
                          WatchdogConfig& out_wd,
                          uint32_t& out_lease_ttl_ms,
                          std::string& err) {
  err.clear();
  YAML::Node root;
  if (!yaml_util::load_yaml_file(path, root, err)) {
    return false;
  }
  return parse_watchdog_yaml(root, out_wd, out_lease_ttl_ms, err);
}

}  // namespace rcs::config
