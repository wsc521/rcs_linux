#include "modules/arm/config/arm_config.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <limits>
#include <string>

#include "core/yaml_utils.hpp"

namespace rcs::arm {

bool parse_arm_yaml(const YAML::Node& root, ArmParameters& out, std::string& err) {
  YAML::Node arm_node;
  if (!yaml_util::require_map(root, "arm", "arm_config", arm_node, err)) {
    return false;
  }

  out = make_default_tbm_arm_parameters();

  uint32_t num_joints = 0;
  if (!yaml_util::parse_ranged_int(arm_node, "num_joints", "arm", 1,
                                   static_cast<int64_t>(kMaxJoints), num_joints, err)) {
    return false;
  }
  out.num_joints = static_cast<std::size_t>(num_joints);

  if (!yaml_util::parse_finite_double(arm_node, "cycle_time_s", "arm", out.cycle_time_s, err) ||
      out.cycle_time_s <= 0.0) {
    if (err.empty()) {
      err = "arm.cycle_time_s must be > 0";
    }
    return false;
  }

  int64_t enable_timeout_ms = 0;
  if (!yaml_util::parse_ranged_int(arm_node, "enable_timeout_ms", "arm", 1,
                                   static_cast<int64_t>(std::numeric_limits<uint32_t>::max()),
                                   enable_timeout_ms, err)) {
    return false;
  }
  const double cycles_d =
      static_cast<double>(enable_timeout_ms) / (out.cycle_time_s * 1000.0);
  if (!std::isfinite(cycles_d) || cycles_d < 1.0 ||
      cycles_d > static_cast<double>(std::numeric_limits<uint32_t>::max())) {
    err = "arm.enable_timeout_ms / cycle_time_s out of uint32_t cycle range";
    return false;
  }
  const long long rounded_cycles = std::llround(cycles_d);
  if (rounded_cycles < 1 ||
      rounded_cycles > static_cast<long long>(std::numeric_limits<uint32_t>::max())) {
    err = "arm.enable_timeout_cycles out of range";
    return false;
  }
  out.enable_timeout_cycles = static_cast<uint32_t>(rounded_cycles);

  if (!yaml_util::parse_finite_double(arm_node, "max_following_error_pulses", "arm",
                                      out.max_following_error_pulses, err) ||
      out.max_following_error_pulses <= 0.0) {
    if (err.empty()) {
      err = "arm.max_following_error_pulses must be > 0";
    }
    return false;
  }

  double arm_encoder_ppr = 0.0;
  if (!yaml_util::parse_finite_double(arm_node, "encoder_ppr", "arm", arm_encoder_ppr, err) ||
      arm_encoder_ppr <= 0.0) {
    if (err.empty()) {
      err = "arm.encoder_ppr must be > 0";
    }
    return false;
  }

  if (arm_node["motor_min_speed_rpm"].IsDefined()) {
    if (!yaml_util::parse_finite_double(arm_node, "motor_min_speed_rpm", "arm",
                                        out.motor_min_speed_rpm, err)) {
      return false;
    }
  }
  if (arm_node["motor_max_speed_rpm"].IsDefined()) {
    if (!yaml_util::parse_finite_double(arm_node, "motor_max_speed_rpm", "arm",
                                        out.motor_max_speed_rpm, err)) {
      return false;
    }
  }
  if (arm_node["motor_lag_rate"].IsDefined()) {
    if (!yaml_util::parse_finite_double(arm_node, "motor_lag_rate", "arm", out.motor_lag_rate,
                                        err)) {
      return false;
    }
  }
  if (arm_node["indicator_blink_hz"].IsDefined()) {
    if (!yaml_util::parse_finite_double(arm_node, "indicator_blink_hz", "arm",
                                        out.indicator_blink_hz, err)) {
      return false;
    }
  }
  if (arm_node["offline_buffer_capacity"].IsDefined()) {
    uint64_t cap = 0;
    if (!yaml_util::parse_ranged_int(arm_node, "offline_buffer_capacity", "arm", 1, 10000000LL,
                                     cap, err)) {
      return false;
    }
    out.offline_buffer_capacity = static_cast<std::size_t>(cap);
  }

  YAML::Node joints_seq;
  if (!yaml_util::require_seq(arm_node, "joints", "arm", joints_seq, err)) {
    return false;
  }
  if (joints_seq.size() != out.num_joints) {
    err = "arm.joints count (" + std::to_string(joints_seq.size()) +
          ") must match arm.num_joints (" + std::to_string(out.num_joints) + ")";
    return false;
  }

  for (std::size_t i = 0; i < out.num_joints; ++i) {
    const YAML::Node jn = joints_seq[i];
    const std::string jctx = "arm.joints[" + std::to_string(i) + "]";
    if (!jn.IsMap()) {
      err = jctx + ": expected a mapping";
      return false;
    }

    std::string name;
    if (!yaml_util::parse_nonempty_string(jn, "name", jctx, name, err)) {
      return false;
    }
    std::string type_str;
    if (!yaml_util::parse_nonempty_string(jn, "type", jctx, type_str, err)) {
      return false;
    }
    JointParam jp = out.joints[i];
    if (type_str == "prismatic") {
      jp.type = JointType::Prismatic;
    } else if (type_str == "revolute") {
      jp.type = JointType::Revolute;
    } else {
      err = jctx + ".type must be 'prismatic' or 'revolute', got '" + type_str + "'";
      return false;
    }

    if (!yaml_util::parse_finite_double(jn, "gear_ratio", jctx, jp.gear_ratio, err) ||
        jp.gear_ratio <= 0.0) {
      if (err.empty()) {
        err = jctx + ".gear_ratio must be > 0";
      }
      return false;
    }
    if (!yaml_util::parse_finite_double(jn, "screw_lead_m", jctx, jp.screw_lead_m, err)) {
      return false;
    }
    if (jp.type == JointType::Prismatic && jp.screw_lead_m <= 0.0) {
      err = jctx + ".screw_lead_m must be > 0 for prismatic joints";
      return false;
    }
    if (jp.type == JointType::Revolute && jp.screw_lead_m < 0.0) {
      err = jctx + ".screw_lead_m must be >= 0 for revolute joints";
      return false;
    }
    if (!yaml_util::parse_finite_double(jn, "zero_offset_pulses", jctx, jp.zero_offset_pulses,
                                        err)) {
      return false;
    }
    if (!yaml_util::parse_finite_double(jn, "limit_min_si", jctx, jp.limit_min_si, err) ||
        !yaml_util::parse_finite_double(jn, "limit_max_si", jctx, jp.limit_max_si, err)) {
      return false;
    }
    if (jp.limit_min_si > jp.limit_max_si) {
      err = jctx + ": limit_min_si must be <= limit_max_si";
      return false;
    }
    if (!yaml_util::parse_finite_double(jn, "motor_max_rpm", jctx, jp.motor_max_rpm, err) ||
        jp.motor_max_rpm < 0.0) {
      if (err.empty()) {
        err = jctx + ".motor_max_rpm must be >= 0";
      }
      return false;
    }
    if (!yaml_util::parse_finite_double(jn, "motor_max_acc_rpm_s", jctx, jp.motor_max_acc_rpm_s,
                                        err) ||
        jp.motor_max_acc_rpm_s < 0.0) {
      if (err.empty()) {
        err = jctx + ".motor_max_acc_rpm_s must be >= 0";
      }
      return false;
    }
    if (!yaml_util::parse_finite_double(jn, "motor_max_dec_rpm_s", jctx, jp.motor_max_dec_rpm_s,
                                        err) ||
        jp.motor_max_dec_rpm_s < 0.0) {
      if (err.empty()) {
        err = jctx + ".motor_max_dec_rpm_s must be >= 0";
      }
      return false;
    }
    if (!yaml_util::parse_ranged_int(jn, "direction", jctx, -1, 1, jp.direction, err) ||
        (jp.direction != 1 && jp.direction != -1)) {
      if (err.empty()) {
        err = jctx + ".direction must be -1 or 1";
      }
      return false;
    }
    if (!yaml_util::parse_finite_double(jn, "max_output_effort_si", jctx, jp.max_output_effort_si,
                                        err) ||
        jp.max_output_effort_si < 0.0) {
      if (err.empty()) {
        err = jctx + ".max_output_effort_si must be >= 0";
      }
      return false;
    }
    if (!yaml_util::parse_finite_double(jn, "electronic_gear_ratio", jctx,
                                        jp.electronic_gear_ratio, err) ||
        jp.electronic_gear_ratio <= 0.0) {
      if (err.empty()) {
        err = jctx + ".electronic_gear_ratio must be > 0";
      }
      return false;
    }

    if (jn["encoder_ppr"].IsDefined()) {
      if (!yaml_util::parse_finite_double(jn, "encoder_ppr", jctx, jp.encoder_ppr, err) ||
          jp.encoder_ppr <= 0.0) {
        if (err.empty()) {
          err = jctx + ".encoder_ppr must be > 0";
        }
        return false;
      }
    } else {
      jp.encoder_ppr = arm_encoder_ppr;
    }

    out.joints[i] = jp;
  }

  if (!is_valid_arm_parameters(out)) {
    err = "arm_config failed is_valid_arm_parameters() check";
    return false;
  }
  return true;
}

bool load_arm_config(const std::string& path, ArmParameters& out, std::string& err) {
  err.clear();
  YAML::Node root;
  if (!yaml_util::load_yaml_file(path, root, err)) {
    return false;
  }
  return parse_arm_yaml(root, out, err);
}

}  // namespace rcs::arm
