#pragma once

#include <string>

#include "modules/gripper/gripper_module.hpp"

namespace YAML {
class Node;
}

namespace rcs::gripper {

bool parse_gripper_yaml(const YAML::Node& root, GripperHwConfigPod& out, std::string& err);

bool load_gripper_config(const std::string& path, GripperHwConfigPod& out, std::string& err);

}  // namespace rcs::gripper
