#pragma once

#include <cstddef>
#include <string>

#include "hardware/igh_master.hpp"

namespace YAML {
class Node;
}

namespace rcs::hal {

bool parse_ethercat_yaml(const YAML::Node& root,
                         std::size_t num_joints,
                         IghMasterConfig& out,
                         std::string& err);

bool load_ethercat_config(const std::string& path,
                          std::size_t num_joints,
                          IghMasterConfig& out,
                          std::string& err);

}  // namespace rcs::hal
