#include "communication/config/comm_config.hpp"

#include <yaml-cpp/yaml.h>

#include <cerrno>
#include <cstdlib>
#include <limits>
#include <string>

#include "core/yaml_utils.hpp"

namespace rcs::comm {

namespace {

bool parse_profile_endpoints(const YAML::Node& profiles_node,
                             const std::string& profile_name,
                             EndpointConfig& dst,
                             std::string& err) {
  YAML::Node prof;
  if (!yaml_util::require_map(profiles_node, profile_name.c_str(), "endpoints.profiles", prof,
                              err)) {
    return false;
  }
  const std::string ctx = "endpoints.profiles." + profile_name;
  return yaml_util::parse_nonempty_string(prof, "rpc_endpoint", ctx, dst.rpc_endpoint, err) &&
         yaml_util::parse_nonempty_string(prof, "pub_endpoint", ctx, dst.pub_endpoint, err) &&
         yaml_util::parse_nonempty_string(prof, "stream_endpoint", ctx, dst.stream_endpoint, err);
}

}  // namespace

bool parse_endpoints_yaml(const YAML::Node& ep_root,
                          const YAML::Node* fallback_root,
                          EndpointConfig& out,
                          EndpointConfig* out_tcp_profile,
                          bool* out_has_tcp_profile,
                          std::string& err) {
  if (!ep_root.IsMap()) {
    err = "endpoints_config: expected a YAML mapping";
    return false;
  }

  std::string profile;
  if (!yaml_util::parse_nonempty_string(ep_root, "transport_profile", "endpoints", profile, err)) {
    return false;
  }
  if (profile != "ipc" && profile != "tcp") {
    err = "endpoints.transport_profile must be 'ipc' or 'tcp', got '" + profile + "'";
    return false;
  }

  YAML::Node profiles_node;
  if (!yaml_util::require_map(ep_root, "profiles", "endpoints", profiles_node, err)) {
    return false;
  }
  if (!parse_profile_endpoints(profiles_node, profile, out, err)) {
    return false;
  }

  if (out_tcp_profile != nullptr && out_has_tcp_profile != nullptr) {
    if (profiles_node["tcp"].IsDefined() && !profiles_node["tcp"].IsNull()) {
      if (!parse_profile_endpoints(profiles_node, "tcp", *out_tcp_profile, err)) {
        return false;
      }
      *out_has_tcp_profile = true;
    } else {
      *out_has_tcp_profile = false;
    }
  }

  YAML::Node sock_node;
  if (!yaml_util::require_map(ep_root, "socket_options", "endpoints", sock_node, err)) {
    return false;
  }
  constexpr int64_t kI32Max = static_cast<int64_t>(std::numeric_limits<int32_t>::max());
  if (!yaml_util::parse_ranged_int(sock_node, "pub_sndhwm", "endpoints.socket_options", 1, kI32Max,
                                   out.pub_sndhwm, err) ||
      !yaml_util::parse_ranged_int(sock_node, "stream_rcvhwm", "endpoints.socket_options", 1,
                                   kI32Max, out.stream_rcvhwm, err) ||
      !yaml_util::parse_ranged_int(sock_node, "rpc_rcvtimeo_ms", "endpoints.socket_options", -1,
                                   kI32Max, out.rpc_rcvtimeo_ms, err) ||
      !yaml_util::parse_ranged_int(sock_node, "linger_ms", "endpoints.socket_options", 0, kI32Max,
                                   out.linger_ms, err)) {
    return false;
  }
  if (sock_node["ack_wait_timeout_ms"].IsDefined()) {
    if (!yaml_util::parse_ranged_int(sock_node, "ack_wait_timeout_ms", "endpoints.socket_options",
                                     1,
                                     static_cast<int64_t>(std::numeric_limits<uint32_t>::max()),
                                     out.ack_wait_timeout_ms, err)) {
      return false;
    }
  }

  YAML::Node tel_node;
  if (ep_root["telemetry"] && !ep_root["telemetry"].IsNull()) {
    tel_node = ep_root["telemetry"];
  } else if (fallback_root != nullptr && fallback_root->IsMap() &&
             (*fallback_root)["telemetry"] && !(*fallback_root)["telemetry"].IsNull()) {
    tel_node = (*fallback_root)["telemetry"];
  }
  if (tel_node.IsDefined() && !tel_node.IsNull()) {
    if (!tel_node.IsMap()) {
      err = "endpoints.telemetry must be a mapping";
      return false;
    }
    if (!yaml_util::parse_bool_field(tel_node, "enabled", "endpoints.telemetry",
                                     out.telemetry.enabled, err)) {
      return false;
    }
    if (tel_node["host"].IsDefined() && !tel_node["host"].IsNull()) {
      if (!tel_node["host"].IsScalar()) {
        err = "endpoints.telemetry.host must be a string";
        return false;
      }
      out.telemetry.host = tel_node["host"].Scalar();
    }
    if (tel_node["port"].IsDefined() && !tel_node["port"].IsNull()) {
      if (!yaml_util::parse_ranged_int(tel_node, "port", "endpoints.telemetry", 1, 65535,
                                       out.telemetry.port, err)) {
        return false;
      }
    }
    if (tel_node["rate_hz"].IsDefined() && !tel_node["rate_hz"].IsNull()) {
      if (!yaml_util::parse_ranged_int(tel_node, "rate_hz", "endpoints.telemetry", 1, 1000,
                                       out.telemetry.rate_hz, err)) {
        return false;
      }
    }
    if (out.telemetry.enabled) {
      if (out.telemetry.host.empty()) {
        err = "endpoints.telemetry.host must be non-empty when telemetry.enabled is true";
        return false;
      }
      if (out.telemetry.port == 0) {
        err = "endpoints.telemetry.port must be in 1..65535 when telemetry.enabled is true";
        return false;
      }
      if (out.telemetry.rate_hz == 0 || out.telemetry.rate_hz > 1000U) {
        err = "endpoints.telemetry.rate_hz must be in 1..1000 when telemetry.enabled is true";
        return false;
      }
    }
  }

  return true;
}

bool load_endpoints_config(const std::string& path,
                           EndpointConfig& out,
                           EndpointConfig* out_tcp_profile,
                           bool* out_has_tcp_profile,
                           std::string& err) {
  err.clear();
  YAML::Node root;
  if (!yaml_util::load_yaml_file(path, root, err)) {
    return false;
  }
  const YAML::Node ep_node = root["endpoints"].IsDefined() ? root["endpoints"] : root;
  return parse_endpoints_yaml(ep_node, &root, out, out_tcp_profile, out_has_tcp_profile, err);
}

bool parse_telemetry_udp_spec(const std::string& spec,
                              std::string& out_host,
                              uint16_t& out_port,
                              std::string& err) {
  err.clear();
  const std::size_t colon = spec.rfind(':');
  if (colon == std::string::npos || colon == 0 || colon + 1 >= spec.size()) {
    err = "Invalid telemetry UDP spec '" + spec + "' (expected <host:port>)";
    return false;
  }
  const std::string host = spec.substr(0, colon);
  const std::string port_str = spec.substr(colon + 1);
  if (host.empty()) {
    err = "Empty host in telemetry UDP spec '" + spec + "'";
    return false;
  }

  errno = 0;
  char* end = nullptr;
  const long long port_val = std::strtoll(port_str.c_str(), &end, 10);
  if (errno == ERANGE || end == port_str.c_str() || *end != '\0' || port_val < 1 ||
      port_val > 65535) {
    err = "Invalid port '" + port_str + "' in telemetry UDP spec (expected 1..65535)";
    return false;
  }

  out_host = host;
  out_port = static_cast<uint16_t>(port_val);
  return true;
}

}  // namespace rcs::comm
