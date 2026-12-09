#include "hardware/config/ethercat_config.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <limits>
#include <string>

#include "core/yaml_utils.hpp"

namespace rcs::hal {

namespace {

bool parse_slave_binding(const YAML::Node& node,
                         const std::string& ctx,
                         EthercatSlaveBinding& out,
                         std::string& err) {
  if (!node.IsMap()) {
    err = ctx + ": expected a slave binding mapping";
    return false;
  }
  return yaml_util::parse_ranged_int(node, "alias", ctx, 0,
                                     static_cast<int64_t>(std::numeric_limits<uint16_t>::max()),
                                     out.alias, err) &&
         yaml_util::parse_ranged_int(node, "position", ctx, 0,
                                     static_cast<int64_t>(std::numeric_limits<uint16_t>::max()),
                                     out.position, err) &&
         yaml_util::parse_ranged_int(node, "vendor_id", ctx, 1,
                                     static_cast<int64_t>(std::numeric_limits<uint32_t>::max()),
                                     out.vendor_id, err) &&
         yaml_util::parse_ranged_int(node, "product_code", ctx, 1,
                                     static_cast<int64_t>(std::numeric_limits<uint32_t>::max()),
                                     out.product_code, err);
}

bool parse_io_model(const std::string& model_str, IoSlaveModel& out) noexcept {
  const std::string upper = yaml_util::to_upper_ascii(model_str);
  if (upper == "NONE") {
    out = IoSlaveModel::None;
    return true;
  }
  if (upper == "EX1616DN") {
    out = IoSlaveModel::Ex1616dn;
    return true;
  }
  if (upper == "GR10_1616ETNE" || upper == "GR101616ETNE") {
    out = IoSlaveModel::Gr101616etne;
    return true;
  }
  return false;
}

}  // namespace

bool parse_ethercat_yaml(const YAML::Node& root,
                         std::size_t num_joints,
                         IghMasterConfig& out,
                         std::string& err) {
  YAML::Node master_node;
  if (!yaml_util::require_map(root, "master", "ethercat", master_node, err)) {
    return false;
  }

  out = IghMasterConfig{};

  if (!yaml_util::parse_ranged_int(master_node, "index", "ethercat.master", 0,
                                   static_cast<int64_t>(std::numeric_limits<uint32_t>::max()),
                                   out.master_index, err)) {
    return false;
  }
  double cycle_time_s = 0.0;
  if (!yaml_util::parse_finite_double(master_node, "cycle_time_s", "ethercat.master", cycle_time_s,
                                      err) ||
      cycle_time_s <= 0.0) {
    if (err.empty()) {
      err = "ethercat.master.cycle_time_s must be > 0";
    }
    return false;
  }
  const double cycle_ns_d = cycle_time_s * 1e9;
  if (!std::isfinite(cycle_ns_d) || cycle_ns_d < 1.0 ||
      cycle_ns_d > static_cast<double>(std::numeric_limits<uint32_t>::max())) {
    err = "ethercat.master.cycle_time_s out of uint32_t nanosecond range";
    return false;
  }
  const long long cycle_ns = std::llround(cycle_ns_d);
  if (cycle_ns < 1 || cycle_ns > static_cast<long long>(std::numeric_limits<uint32_t>::max())) {
    err = "ethercat.master.cycle_time_ns out of range";
    return false;
  }
  out.cycle_time_ns = static_cast<uint32_t>(cycle_ns);

  if (!yaml_util::parse_bool_field(master_node, "dc_sync_enable", "ethercat.master",
                                   out.dc_sync_enable, err) ||
      !yaml_util::parse_ranged_int(master_node, "dc_sync0_shift_ns", "ethercat.master",
                                   static_cast<int64_t>(std::numeric_limits<int32_t>::min()),
                                   static_cast<int64_t>(std::numeric_limits<int32_t>::max()),
                                   out.dc_sync0_shift_ns, err) ||
      !yaml_util::parse_ranged_int(master_node, "sm_watchdog_ms", "ethercat.master", 1,
                                   static_cast<int64_t>(std::numeric_limits<uint16_t>::max()),
                                   out.sm_watchdog_ms, err)) {
    return false;
  }

  YAML::Node slaves_node;
  if (!yaml_util::require_map(root, "slaves", "ethercat", slaves_node, err)) {
    return false;
  }

  YAML::Node arm_seq;
  if (!yaml_util::require_seq(slaves_node, "arm_joints", "ethercat.slaves", arm_seq, err)) {
    return false;
  }
  if (arm_seq.size() < num_joints || arm_seq.size() > kMaxJoints) {
    err = "ethercat.slaves.arm_joints size (" + std::to_string(arm_seq.size()) +
          ") must be in [" + std::to_string(num_joints) + ", " + std::to_string(kMaxJoints) + "]";
    return false;
  }
  for (std::size_t i = 0; i < arm_seq.size(); ++i) {
    if (!parse_slave_binding(arm_seq[i], "ethercat.slaves.arm_joints[" + std::to_string(i) + "]",
                             out.arm_slaves[i], err)) {
      return false;
    }
  }

  const YAML::Node gripper_node = slaves_node["gripper"];
  if (gripper_node.IsDefined() && !gripper_node.IsNull()) {
    if (!gripper_node.IsSequence() || gripper_node.size() != kNumGripperJaws) {
      err = "ethercat.slaves.gripper must be a sequence of length " +
            std::to_string(kNumGripperJaws);
      return false;
    }
    out.enable_gripper = true;
    for (std::size_t i = 0; i < kNumGripperJaws; ++i) {
      if (!parse_slave_binding(gripper_node[i],
                               "ethercat.slaves.gripper[" + std::to_string(i) + "]",
                               out.gripper_slaves[i], err)) {
        return false;
      }
    }
  } else {
    out.enable_gripper = false;
  }

  const YAML::Node sensors_node = slaves_node["sensors"];
  if (sensors_node.IsDefined() && !sensors_node.IsNull()) {
    if (!sensors_node.IsMap()) {
      err = "ethercat.slaves.sensors must be a mapping";
      return false;
    }
    const YAML::Node ft_node = sensors_node["ft_sensor"];
    if (ft_node.IsDefined() && !ft_node.IsNull()) {
      out.enable_ft = true;
      if (!parse_slave_binding(ft_node, "ethercat.slaves.sensors.ft_sensor", out.ft_slave, err)) {
        return false;
      }
    }
    const YAML::Node ul_node = sensors_node["ul_sensor"];
    if (ul_node.IsDefined() && !ul_node.IsNull()) {
      out.enable_ul = true;
      if (!parse_slave_binding(ul_node, "ethercat.slaves.sensors.ul_sensor", out.ul_slave, err)) {
        return false;
      }
    }
  }

  const YAML::Node io_node = slaves_node["io"];
  if (io_node.IsDefined() && !io_node.IsNull()) {
    if (!io_node.IsMap()) {
      err = "ethercat.slaves.io must be a mapping";
      return false;
    }
    const YAML::Node dio_node = io_node["digital_io"];
    if (dio_node.IsDefined() && !dio_node.IsNull()) {
      if (!dio_node.IsMap()) {
        err = "ethercat.slaves.io.digital_io must be a mapping";
        return false;
      }
      std::string model_str;
      if (!yaml_util::parse_nonempty_string(dio_node, "model", "ethercat.slaves.io.digital_io",
                                            model_str, err)) {
        return false;
      }
      if (!parse_io_model(model_str, out.io_model)) {
        err = "Unknown ethercat.slaves.io.digital_io.model '" + model_str +
              "' (expected EX1616DN, GR10_1616ETNE, or None)";
        return false;
      }
      if (out.io_model != IoSlaveModel::None) {
        if (!parse_slave_binding(dio_node, "ethercat.slaves.io.digital_io", out.io_slave, err)) {
          return false;
        }
      }
    }
  }

  if (!is_valid_igh_config(out, num_joints)) {
    err = "ethercat_config failed is_valid_igh_config() check (check vendor/product IDs and "
          "duplicate alias/position bindings)";
    return false;
  }
  return true;
}

bool load_ethercat_config(const std::string& path,
                          std::size_t num_joints,
                          IghMasterConfig& out,
                          std::string& err) {
  err.clear();
  YAML::Node root;
  if (!yaml_util::load_yaml_file(path, root, err)) {
    return false;
  }
  return parse_ethercat_yaml(root, num_joints, out, err);
}

}  // namespace rcs::hal
