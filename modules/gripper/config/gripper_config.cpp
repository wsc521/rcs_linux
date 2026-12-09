#include "modules/gripper/config/gripper_config.hpp"

#include <yaml-cpp/yaml.h>

#include <limits>
#include <string>

#include "core/yaml_utils.hpp"

namespace rcs::gripper {

bool parse_gripper_yaml(const YAML::Node& root, GripperHwConfigPod& out, std::string& err) {
  YAML::Node node;
  if (!yaml_util::require_map(root, "gripper", "gripper_config", node, err)) {
    return false;
  }

  out = make_default_gripper_config();
  constexpr int64_t kI32Min = static_cast<int64_t>(std::numeric_limits<int32_t>::min());
  constexpr int64_t kI32Max = static_cast<int64_t>(std::numeric_limits<int32_t>::max());

  if (!yaml_util::parse_ranged_int(node, "up_pulse_closed", "gripper", kI32Min, kI32Max,
                                   out.up_pulse_closed, err) ||
      !yaml_util::parse_ranged_int(node, "up_pulse_open", "gripper", kI32Min, kI32Max,
                                   out.up_pulse_open, err) ||
      !yaml_util::parse_ranged_int(node, "down_pulse_closed", "gripper", kI32Min, kI32Max,
                                   out.down_pulse_closed, err) ||
      !yaml_util::parse_ranged_int(node, "down_pulse_open", "gripper", kI32Min, kI32Max,
                                   out.down_pulse_open, err) ||
      !yaml_util::parse_ranged_int(node, "percent_min", "gripper", 0, 100, out.percent_min, err) ||
      !yaml_util::parse_ranged_int(node, "percent_max", "gripper", 0, 100, out.percent_max, err) ||
      !yaml_util::parse_ranged_int(node, "torque_open_permil", "gripper", -kMaxTorquePermil,
                                   kMaxTorquePermil, out.torque_open_permil, err) ||
      !yaml_util::parse_ranged_int(node, "torque_close_permil", "gripper", -kMaxTorquePermil,
                                   kMaxTorquePermil, out.torque_close_permil, err)) {
    return false;
  }

  if (node["enable_timeout_cycles"].IsDefined() && !node["enable_timeout_cycles"].IsNull()) {
    if (!yaml_util::parse_ranged_int(node, "enable_timeout_cycles", "gripper", 1,
                                     static_cast<int64_t>(std::numeric_limits<uint32_t>::max()),
                                     out.enable_timeout_cycles, err)) {
      return false;
    }
  }

  if (!out.is_valid()) {
    err = "gripper_config failed GripperHwConfigPod::is_valid() check";
    return false;
  }
  return true;
}

bool load_gripper_config(const std::string& path, GripperHwConfigPod& out, std::string& err) {
  err.clear();
  YAML::Node root;
  if (!yaml_util::load_yaml_file(path, root, err)) {
    return false;
  }
  return parse_gripper_yaml(root, out, err);
}

}  // namespace rcs::gripper
