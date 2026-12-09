#pragma once

#include <string>

#include "modules/arm/joint_config.hpp"

namespace YAML {
class Node;
}

namespace rcs::arm {

bool parse_arm_yaml(const YAML::Node& root, ArmParameters& out, std::string& err);

bool load_arm_config(const std::string& path, ArmParameters& out, std::string& err);

}  // namespace rcs::arm
