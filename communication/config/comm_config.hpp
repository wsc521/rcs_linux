#pragma once

#include <cstdint>
#include <string>

#include "communication/rcs_server.hpp"

namespace YAML {
class Node;
}

namespace rcs::comm {

bool parse_endpoints_yaml(const YAML::Node& ep_root,
                          const YAML::Node* fallback_root,
                          EndpointConfig& out,
                          EndpointConfig* out_tcp_profile,
                          bool* out_has_tcp_profile,
                          std::string& err);

bool load_endpoints_config(const std::string& path,
                           EndpointConfig& out,
                           EndpointConfig* out_tcp_profile,
                           bool* out_has_tcp_profile,
                           std::string& err);

bool parse_telemetry_udp_spec(const std::string& spec,
                              std::string& out_host,
                              uint16_t& out_port,
                              std::string& err);

}  // namespace rcs::comm
