#include "app/config_loader.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <string>

namespace rcs::app {

namespace {

namespace fs = std::filesystem;

std::string to_upper_ascii(std::string s) {
  for (char& ch : s) {
    ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
  }
  return s;
}

bool require_map(const YAML::Node& parent,
                 const char* key,
                 const std::string& ctx,
                 YAML::Node& out,
                 std::string& err) {
  if (!parent.IsMap()) {
    err = ctx + ": expected a YAML mapping";
    return false;
  }
  const YAML::Node candidate = parent[key];
  if (!candidate.IsDefined() || candidate.IsNull() || !candidate.IsMap()) {
    err = ctx + ": missing or invalid mapping '" + key + "'";
    return false;
  }
  out.reset(candidate);
  return true;
}

bool require_seq(const YAML::Node& parent,
                 const char* key,
                 const std::string& ctx,
                 YAML::Node& out,
                 std::string& err) {
  if (!parent.IsMap()) {
    err = ctx + ": expected a YAML mapping";
    return false;
  }
  const YAML::Node candidate = parent[key];
  if (!candidate.IsDefined() || candidate.IsNull() || !candidate.IsSequence()) {
    err = ctx + ": missing or invalid sequence '" + key + "'";
    return false;
  }
  out.reset(candidate);
  return true;
}

bool parse_i64_scalar(const YAML::Node& node,
                      const std::string& field,
                      int64_t& out,
                      std::string& err) {
  if (!node.IsDefined() || node.IsNull() || !node.IsScalar()) {
    err = "Missing or non-scalar integer field '" + field + "'";
    return false;
  }
  const std::string s = node.Scalar();
  if (s.empty()) {
    err = "Empty integer field '" + field + "'";
    return false;
  }
  errno = 0;
  char* end = nullptr;
  const long long val = std::strtoll(s.c_str(), &end, 0);
  if (errno == ERANGE || end == s.c_str() || *end != '\0') {
    err = "Invalid integer value '" + s + "' for field '" + field + "'";
    return false;
  }
  out = static_cast<int64_t>(val);
  return true;
}

template <typename TargetInt>
bool parse_ranged_int(const YAML::Node& parent,
                      const char* key,
                      const std::string& ctx,
                      int64_t min_val,
                      int64_t max_val,
                      TargetInt& out,
                      std::string& err) {
  const YAML::Node node = parent[key];
  int64_t val = 0;
  if (!parse_i64_scalar(node, ctx + "." + key, val, err)) {
    return false;
  }
  if (val < min_val || val > max_val) {
    err = "Out-of-range integer for '" + ctx + "." + key + "': " + std::to_string(val) +
          " (expected [" + std::to_string(min_val) + ", " + std::to_string(max_val) + "])";
    return false;
  }
  out = static_cast<TargetInt>(val);
  return true;
}

bool parse_finite_double(const YAML::Node& parent,
                         const char* key,
                         const std::string& ctx,
                         double& out,
                         std::string& err) {
  const std::string field = ctx + "." + key;
  const YAML::Node node = parent[key];
  if (!node.IsDefined() || node.IsNull() || !node.IsScalar()) {
    err = "Missing or non-scalar floating-point field '" + field + "'";
    return false;
  }
  const std::string s = node.Scalar();
  if (s.empty()) {
    err = "Empty floating-point field '" + field + "'";
    return false;
  }
  errno = 0;
  char* end = nullptr;
  const double val = std::strtod(s.c_str(), &end);
  if (errno == ERANGE || end == s.c_str() || *end != '\0' || !std::isfinite(val)) {
    err = "Invalid or non-finite floating-point value '" + s + "' for field '" + field + "'";
    return false;
  }
  out = val;
  return true;
}

bool parse_bool_field(const YAML::Node& parent,
                      const char* key,
                      const std::string& ctx,
                      bool& out,
                      std::string& err) {
  const std::string field = ctx + "." + key;
  const YAML::Node node = parent[key];
  if (!node.IsDefined() || node.IsNull() || !node.IsScalar()) {
    err = "Missing or non-scalar boolean field '" + field + "'";
    return false;
  }
  try {
    out = node.as<bool>();
  } catch (const YAML::Exception&) {
    err = "Invalid boolean value '" + node.Scalar() + "' for field '" + field + "'";
    return false;
  }
  return true;
}

bool parse_nonempty_string(const YAML::Node& parent,
                           const char* key,
                           const std::string& ctx,
                           std::string& out,
                           std::string& err) {
  const std::string field = ctx + "." + key;
  const YAML::Node node = parent[key];
  if (!node.IsDefined() || node.IsNull() || !node.IsScalar()) {
    err = "Missing or non-scalar string field '" + field + "'";
    return false;
  }
  out = node.Scalar();
  if (out.empty()) {
    err = "Empty string not allowed for field '" + field + "'";
    return false;
  }
  return true;
}

bool parse_arm_node(const YAML::Node& root, arm::ArmParameters& out, std::string& err) {
  YAML::Node arm_node;
  if (!require_map(root, "arm", "arm_config", arm_node, err)) {
    return false;
  }

  out = arm::make_default_tbm_arm_parameters();

  uint32_t num_joints = 0;
  if (!parse_ranged_int(arm_node, "num_joints", "arm", 1, static_cast<int64_t>(kMaxJoints),
                        num_joints, err)) {
    return false;
  }
  out.num_joints = static_cast<std::size_t>(num_joints);

  if (!parse_finite_double(arm_node, "cycle_time_s", "arm", out.cycle_time_s, err) ||
      out.cycle_time_s <= 0.0) {
    if (err.empty()) {
      err = "arm.cycle_time_s must be > 0";
    }
    return false;
  }

  int64_t enable_timeout_ms = 0;
  if (!parse_ranged_int(arm_node, "enable_timeout_ms", "arm", 1,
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

  if (!parse_finite_double(arm_node, "max_following_error_pulses", "arm",
                           out.max_following_error_pulses, err) ||
      out.max_following_error_pulses <= 0.0) {
    if (err.empty()) {
      err = "arm.max_following_error_pulses must be > 0";
    }
    return false;
  }

  double arm_encoder_ppr = 0.0;
  if (!parse_finite_double(arm_node, "encoder_ppr", "arm", arm_encoder_ppr, err) ||
      arm_encoder_ppr <= 0.0) {
    if (err.empty()) {
      err = "arm.encoder_ppr must be > 0";
    }
    return false;
  }

  // Optional arm-level tuning parameters retain defaults if omitted.
  if (arm_node["motor_min_speed_rpm"].IsDefined()) {
    if (!parse_finite_double(arm_node, "motor_min_speed_rpm", "arm",
                             out.motor_min_speed_rpm, err)) {
      return false;
    }
  }
  if (arm_node["motor_max_speed_rpm"].IsDefined()) {
    if (!parse_finite_double(arm_node, "motor_max_speed_rpm", "arm",
                             out.motor_max_speed_rpm, err)) {
      return false;
    }
  }
  if (arm_node["motor_lag_rate"].IsDefined()) {
    if (!parse_finite_double(arm_node, "motor_lag_rate", "arm", out.motor_lag_rate, err)) {
      return false;
    }
  }
  if (arm_node["indicator_blink_hz"].IsDefined()) {
    if (!parse_finite_double(arm_node, "indicator_blink_hz", "arm",
                             out.indicator_blink_hz, err)) {
      return false;
    }
  }
  if (arm_node["offline_buffer_capacity"].IsDefined()) {
    uint64_t cap = 0;
    if (!parse_ranged_int(arm_node, "offline_buffer_capacity", "arm", 1, 10000000LL, cap, err)) {
      return false;
    }
    out.offline_buffer_capacity = static_cast<std::size_t>(cap);
  }

  YAML::Node joints_seq;
  if (!require_seq(arm_node, "joints", "arm", joints_seq, err)) {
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
    if (!parse_nonempty_string(jn, "name", jctx, name, err)) {
      return false;
    }
    std::string type_str;
    if (!parse_nonempty_string(jn, "type", jctx, type_str, err)) {
      return false;
    }
    arm::JointParam jp = out.joints[i];
    if (type_str == "prismatic") {
      jp.type = arm::JointType::Prismatic;
    } else if (type_str == "revolute") {
      jp.type = arm::JointType::Revolute;
    } else {
      err = jctx + ".type must be 'prismatic' or 'revolute', got '" + type_str + "'";
      return false;
    }

    if (!parse_finite_double(jn, "gear_ratio", jctx, jp.gear_ratio, err) ||
        jp.gear_ratio <= 0.0) {
      if (err.empty()) {
        err = jctx + ".gear_ratio must be > 0";
      }
      return false;
    }
    if (!parse_finite_double(jn, "screw_lead_m", jctx, jp.screw_lead_m, err)) {
      return false;
    }
    if (jp.type == arm::JointType::Prismatic && jp.screw_lead_m <= 0.0) {
      err = jctx + ".screw_lead_m must be > 0 for prismatic joints";
      return false;
    }
    if (jp.type == arm::JointType::Revolute && jp.screw_lead_m < 0.0) {
      err = jctx + ".screw_lead_m must be >= 0 for revolute joints";
      return false;
    }
    if (!parse_finite_double(jn, "zero_offset_pulses", jctx, jp.zero_offset_pulses, err)) {
      return false;
    }
    if (!parse_finite_double(jn, "limit_min_si", jctx, jp.limit_min_si, err) ||
        !parse_finite_double(jn, "limit_max_si", jctx, jp.limit_max_si, err)) {
      return false;
    }
    if (jp.limit_min_si > jp.limit_max_si) {
      err = jctx + ": limit_min_si must be <= limit_max_si";
      return false;
    }
    if (!parse_finite_double(jn, "motor_max_rpm", jctx, jp.motor_max_rpm, err) ||
        jp.motor_max_rpm < 0.0) {
      if (err.empty()) {
        err = jctx + ".motor_max_rpm must be >= 0";
      }
      return false;
    }
    if (!parse_finite_double(jn, "motor_max_acc_rpm_s", jctx, jp.motor_max_acc_rpm_s, err) ||
        jp.motor_max_acc_rpm_s < 0.0) {
      if (err.empty()) {
        err = jctx + ".motor_max_acc_rpm_s must be >= 0";
      }
      return false;
    }
    if (!parse_finite_double(jn, "motor_max_dec_rpm_s", jctx, jp.motor_max_dec_rpm_s, err) ||
        jp.motor_max_dec_rpm_s < 0.0) {
      if (err.empty()) {
        err = jctx + ".motor_max_dec_rpm_s must be >= 0";
      }
      return false;
    }
    if (!parse_ranged_int(jn, "direction", jctx, -1, 1, jp.direction, err) ||
        (jp.direction != 1 && jp.direction != -1)) {
      if (err.empty()) {
        err = jctx + ".direction must be -1 or 1";
      }
      return false;
    }
    if (!parse_finite_double(jn, "max_output_effort_si", jctx, jp.max_output_effort_si, err) ||
        jp.max_output_effort_si < 0.0) {
      if (err.empty()) {
        err = jctx + ".max_output_effort_si must be >= 0";
      }
      return false;
    }
    if (!parse_finite_double(jn, "electronic_gear_ratio", jctx, jp.electronic_gear_ratio, err) ||
        jp.electronic_gear_ratio <= 0.0) {
      if (err.empty()) {
        err = jctx + ".electronic_gear_ratio must be > 0";
      }
      return false;
    }

    if (jn["encoder_ppr"].IsDefined()) {
      if (!parse_finite_double(jn, "encoder_ppr", jctx, jp.encoder_ppr, err) ||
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

  if (!arm::is_valid_arm_parameters(out)) {
    err = "arm_config failed is_valid_arm_parameters() check";
    return false;
  }
  return true;
}

bool parse_watchdog_node(const YAML::Node& root,
                         WatchdogConfig& out_wd,
                         uint32_t& out_lease_ttl_ms,
                         std::string& err) {
  YAML::Node wd_node;
  if (!require_map(root, "watchdog", "watchdog_config", wd_node, err)) {
    return false;
  }

  constexpr int64_t kMaxTimeoutMs = 3'600'000LL;  // 1 hour max sanity bound
  int64_t stream_ms = 0;
  int64_t override_ms = 0;
  int64_t heartbeat_ms = 0;
  if (!parse_ranged_int(wd_node, "stream_timeout_ms", "watchdog", 1, kMaxTimeoutMs, stream_ms,
                        err) ||
      !parse_ranged_int(wd_node, "override_timeout_ms", "watchdog", 1, kMaxTimeoutMs, override_ms,
                        err) ||
      !parse_ranged_int(wd_node, "heartbeat_timeout_ms", "watchdog", 1, kMaxTimeoutMs,
                        heartbeat_ms, err) ||
      !parse_ranged_int(wd_node, "lease_ttl_ms", "watchdog", 1,
                        static_cast<int64_t>(std::numeric_limits<uint32_t>::max()),
                        out_lease_ttl_ms, err)) {
    return false;
  }

  out_wd.stream_timeout_ns = static_cast<uint64_t>(stream_ms) * 1'000'000ULL;
  out_wd.override_timeout_ns = static_cast<uint64_t>(override_ms) * 1'000'000ULL;
  out_wd.heartbeat_timeout_ns = static_cast<uint64_t>(heartbeat_ms) * 1'000'000ULL;
  return true;
}

bool parse_profile_endpoints(const YAML::Node& profiles_node,
                             const std::string& profile_name,
                             comm::EndpointConfig& dst,
                             std::string& err) {
  YAML::Node prof;
  if (!require_map(profiles_node, profile_name.c_str(), "endpoints.profiles", prof, err)) {
    return false;
  }
  const std::string ctx = "endpoints.profiles." + profile_name;
  return parse_nonempty_string(prof, "rpc_endpoint", ctx, dst.rpc_endpoint, err) &&
         parse_nonempty_string(prof, "pub_endpoint", ctx, dst.pub_endpoint, err) &&
         parse_nonempty_string(prof, "stream_endpoint", ctx, dst.stream_endpoint, err);
}

bool parse_endpoints_node(const YAML::Node& ep_root,
                          const YAML::Node* fallback_root,
                          comm::EndpointConfig& out,
                          comm::EndpointConfig* out_tcp_profile,
                          bool* out_has_tcp_profile,
                          std::string& err) {
  if (!ep_root.IsMap()) {
    err = "endpoints_config: expected a YAML mapping";
    return false;
  }

  std::string profile;
  if (!parse_nonempty_string(ep_root, "transport_profile", "endpoints", profile, err)) {
    return false;
  }
  if (profile != "ipc" && profile != "tcp") {
    err = "endpoints.transport_profile must be 'ipc' or 'tcp', got '" + profile + "'";
    return false;
  }

  YAML::Node profiles_node;
  if (!require_map(ep_root, "profiles", "endpoints", profiles_node, err)) {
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
  if (!require_map(ep_root, "socket_options", "endpoints", sock_node, err)) {
    return false;
  }
  constexpr int64_t kI32Max = static_cast<int64_t>(std::numeric_limits<int32_t>::max());
  if (!parse_ranged_int(sock_node, "pub_sndhwm", "endpoints.socket_options", 1, kI32Max,
                        out.pub_sndhwm, err) ||
      !parse_ranged_int(sock_node, "stream_rcvhwm", "endpoints.socket_options", 1, kI32Max,
                        out.stream_rcvhwm, err) ||
      !parse_ranged_int(sock_node, "rpc_rcvtimeo_ms", "endpoints.socket_options", -1, kI32Max,
                        out.rpc_rcvtimeo_ms, err) ||
      !parse_ranged_int(sock_node, "linger_ms", "endpoints.socket_options", 0, kI32Max,
                        out.linger_ms, err)) {
    return false;
  }
  if (sock_node["ack_wait_timeout_ms"].IsDefined()) {
    if (!parse_ranged_int(sock_node, "ack_wait_timeout_ms", "endpoints.socket_options", 1,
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
    if (!parse_bool_field(tel_node, "enabled", "endpoints.telemetry", out.telemetry.enabled, err)) {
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
      if (!parse_ranged_int(tel_node, "port", "endpoints.telemetry", 1, 65535,
                            out.telemetry.port, err)) {
        return false;
      }
    }
    if (tel_node["rate_hz"].IsDefined() && !tel_node["rate_hz"].IsNull()) {
      if (!parse_ranged_int(tel_node, "rate_hz", "endpoints.telemetry", 1, 1000,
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

bool parse_slave_binding(const YAML::Node& node,
                         const std::string& ctx,
                         hal::EthercatSlaveBinding& out,
                         std::string& err) {
  if (!node.IsMap()) {
    err = ctx + ": expected a slave binding mapping";
    return false;
  }
  return parse_ranged_int(node, "alias", ctx, 0,
                          static_cast<int64_t>(std::numeric_limits<uint16_t>::max()), out.alias,
                          err) &&
         parse_ranged_int(node, "position", ctx, 0,
                          static_cast<int64_t>(std::numeric_limits<uint16_t>::max()), out.position,
                          err) &&
         parse_ranged_int(node, "vendor_id", ctx, 1,
                          static_cast<int64_t>(std::numeric_limits<uint32_t>::max()),
                          out.vendor_id, err) &&
         parse_ranged_int(node, "product_code", ctx, 1,
                          static_cast<int64_t>(std::numeric_limits<uint32_t>::max()),
                          out.product_code, err);
}

bool parse_io_model(const std::string& model_str, hal::IoSlaveModel& out) noexcept {
  const std::string upper = to_upper_ascii(model_str);
  if (upper == "NONE") {
    out = hal::IoSlaveModel::None;
    return true;
  }
  if (upper == "EX1616DN") {
    out = hal::IoSlaveModel::Ex1616dn;
    return true;
  }
  if (upper == "GR10_1616ETNE" || upper == "GR101616ETNE") {
    out = hal::IoSlaveModel::Gr101616etne;
    return true;
  }
  return false;
}

bool parse_ethercat_node(const YAML::Node& root,
                         std::size_t num_joints,
                         hal::IghMasterConfig& out,
                         std::string& err) {
  YAML::Node master_node;
  if (!require_map(root, "master", "ethercat", master_node, err)) {
    return false;
  }

  out = hal::IghMasterConfig{};

  if (!parse_ranged_int(master_node, "index", "ethercat.master", 0,
                        static_cast<int64_t>(std::numeric_limits<uint32_t>::max()),
                        out.master_index, err)) {
    return false;
  }
  double cycle_time_s = 0.0;
  if (!parse_finite_double(master_node, "cycle_time_s", "ethercat.master", cycle_time_s, err) ||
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

  if (!parse_bool_field(master_node, "dc_sync_enable", "ethercat.master", out.dc_sync_enable,
                        err) ||
      !parse_ranged_int(master_node, "dc_sync0_shift_ns", "ethercat.master",
                        static_cast<int64_t>(std::numeric_limits<int32_t>::min()),
                        static_cast<int64_t>(std::numeric_limits<int32_t>::max()),
                        out.dc_sync0_shift_ns, err) ||
      !parse_ranged_int(master_node, "sm_watchdog_ms", "ethercat.master", 1,
                        static_cast<int64_t>(std::numeric_limits<uint16_t>::max()),
                        out.sm_watchdog_ms, err)) {
    return false;
  }

  YAML::Node slaves_node;
  if (!require_map(root, "slaves", "ethercat", slaves_node, err)) {
    return false;
  }

  YAML::Node arm_seq;
  if (!require_seq(slaves_node, "arm_joints", "ethercat.slaves", arm_seq, err)) {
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
      if (!parse_nonempty_string(dio_node, "model", "ethercat.slaves.io.digital_io", model_str,
                                 err)) {
        return false;
      }
      if (!parse_io_model(model_str, out.io_model)) {
        err = "Unknown ethercat.slaves.io.digital_io.model '" + model_str +
              "' (expected EX1616DN, GR10_1616ETNE, or None)";
        return false;
      }
      if (out.io_model != hal::IoSlaveModel::None) {
        if (!parse_slave_binding(dio_node, "ethercat.slaves.io.digital_io", out.io_slave, err)) {
          return false;
        }
      }
    }
  }

  if (!hal::is_valid_igh_config(out, num_joints)) {
    err = "ethercat_config failed is_valid_igh_config() check (check vendor/product IDs and "
          "duplicate alias/position bindings)";
    return false;
  }
  return true;
}

bool load_yaml_file(const std::string& path, YAML::Node& root, std::string& err) {
  if (!fs::exists(path)) {
    err = "Config file not found: " + path;
    return false;
  }
  if (fs::is_directory(path)) {
    err = "Expected YAML file but found directory: " + path;
    return false;
  }
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception& ex) {
    err = "Failed to parse YAML file '" + path + "': " + ex.what();
    return false;
  }
  if (!root.IsDefined() || root.IsNull() || !root.IsMap()) {
    err = "YAML root in '" + path + "' must be a mapping";
    return false;
  }
  return true;
}

}  // namespace

bool load_arm_config_file(const std::string& path, arm::ArmParameters& out, std::string& err) {
  err.clear();
  YAML::Node root;
  if (!load_yaml_file(path, root, err)) {
    return false;
  }
  return parse_arm_node(root, out, err);
}

bool load_watchdog_config_file(const std::string& path,
                               WatchdogConfig& out_wd,
                               uint32_t& out_lease_ttl_ms,
                               std::string& err) {
  err.clear();
  YAML::Node root;
  if (!load_yaml_file(path, root, err)) {
    return false;
  }
  return parse_watchdog_node(root, out_wd, out_lease_ttl_ms, err);
}

bool load_endpoints_config_file(const std::string& path,
                                comm::EndpointConfig& out,
                                comm::EndpointConfig* out_tcp_profile,
                                bool* out_has_tcp_profile,
                                std::string& err) {
  err.clear();
  YAML::Node root;
  if (!load_yaml_file(path, root, err)) {
    return false;
  }
  const YAML::Node ep_node = root["endpoints"].IsDefined() ? root["endpoints"] : root;
  return parse_endpoints_node(ep_node, &root, out, out_tcp_profile, out_has_tcp_profile, err);
}

bool load_ethercat_config_file(const std::string& path,
                               std::size_t num_joints,
                               hal::IghMasterConfig& out,
                               std::string& err) {
  err.clear();
  YAML::Node root;
  if (!load_yaml_file(path, root, err)) {
    return false;
  }
  return parse_ethercat_node(root, num_joints, out, err);
}

bool load_app_config(const ConfigPaths& paths,
                     bool require_ethercat,
                     AppConfig& out,
                     std::string& err) {
  err.clear();
  out = AppConfig{};

  std::string arm_file = paths.arm_config;
  std::string watchdog_file = paths.watchdog_config;
  std::string endpoints_file = paths.endpoints_config;
  std::string ethercat_file = paths.ethercat_config;
  bool combined_file_mode = false;
  YAML::Node combined_root;

  if (!paths.config_path.empty()) {
    std::error_code ec;
    if (!fs::exists(paths.config_path, ec)) {
      err = "Config path does not exist: " + paths.config_path;
      return false;
    }
    if (fs::is_directory(paths.config_path, ec)) {
      const fs::path base(paths.config_path);
      if (arm_file.empty()) {
        arm_file = (base / "arm.yaml").string();
      }
      if (watchdog_file.empty()) {
        watchdog_file = (base / "watchdog.yaml").string();
      }
      if (endpoints_file.empty()) {
        endpoints_file = (base / "endpoints.yaml").string();
      }
      if (ethercat_file.empty()) {
        const fs::path ec_candidate = base / "ethercat.yaml";
        if (fs::exists(ec_candidate, ec) || require_ethercat) {
          ethercat_file = ec_candidate.string();
        }
      }
    } else {
      combined_file_mode = true;
      if (!load_yaml_file(paths.config_path, combined_root, err)) {
        return false;
      }
    }
  }

  // 1. Arm parameters (loaded before EtherCAT because EtherCAT validates against num_joints).
  if (!arm_file.empty()) {
    if (!load_arm_config_file(arm_file, out.arm_params, err)) {
      return false;
    }
  } else if (combined_file_mode) {
    if (!parse_arm_node(combined_root, out.arm_params, err)) {
      return false;
    }
  }

  // 2. Watchdog parameters.
  if (!watchdog_file.empty()) {
    if (!load_watchdog_config_file(watchdog_file, out.watchdog_cfg, out.lease_ttl_ms, err)) {
      return false;
    }
  } else if (combined_file_mode) {
    if (!parse_watchdog_node(combined_root, out.watchdog_cfg, out.lease_ttl_ms, err)) {
      return false;
    }
  }

  // 3. Endpoints & optional telemetry parameters.
  if (!endpoints_file.empty()) {
    if (!load_endpoints_config_file(endpoints_file, out.endpoint_cfg, &out.tcp_profile_endpoints,
                                    &out.has_tcp_profile, err)) {
      return false;
    }
  } else if (combined_file_mode) {
    const YAML::Node ep_node =
        combined_root["endpoints"].IsDefined() ? combined_root["endpoints"] : combined_root;
    if (!parse_endpoints_node(ep_node, &combined_root, out.endpoint_cfg,
                              &out.tcp_profile_endpoints, &out.has_tcp_profile, err)) {
      return false;
    }
  }

  out.endpoint_cfg.default_lease_ttl_ms = out.lease_ttl_ms;

  // 4. EtherCAT master & slave bindings.
  if (!ethercat_file.empty()) {
    if (!load_ethercat_config_file(ethercat_file, out.arm_params.num_joints, out.igh_cfg, err)) {
      return false;
    }
    out.has_ethercat_cfg = true;
  } else if (combined_file_mode &&
             (combined_root["master"].IsDefined() || combined_root["slaves"].IsDefined() ||
              require_ethercat)) {
    if (!parse_ethercat_node(combined_root, out.arm_params.num_joints, out.igh_cfg, err)) {
      return false;
    }
    out.has_ethercat_cfg = true;
  } else if (!hal::is_valid_igh_config(out.igh_cfg, out.arm_params.num_joints)) {
    err = "Default IghMasterConfig is invalid for num_joints=" +
          std::to_string(out.arm_params.num_joints);
    return false;
  }

  if (out.has_ethercat_cfg) {
    const double arm_cycle_ns = out.arm_params.cycle_time_s * 1e9;
    const double ec_cycle_ns = static_cast<double>(out.igh_cfg.cycle_time_ns);
    if (std::abs(arm_cycle_ns - ec_cycle_ns) > 1000.0) {
      err = "Cycle time mismatch: arm.cycle_time_s (" + std::to_string(out.arm_params.cycle_time_s) +
            " s) does not match ethercat.master.cycle_time_s (" +
            std::to_string(ec_cycle_ns * 1e-9) + " s)";
      return false;
    }
  }

  return true;
}

bool parse_telemetry_udp_arg(const std::string& spec,
                             std::string& out_host,
                             uint16_t& out_port,
                             std::string& err) {
  err.clear();
  const std::size_t colon = spec.rfind(':');
  if (colon == std::string::npos || colon == 0 || colon + 1 >= spec.size()) {
    err = "Invalid --telemetry-udp format '" + spec + "' (expected <host:port>)";
    return false;
  }
  const std::string host = spec.substr(0, colon);
  const std::string port_str = spec.substr(colon + 1);
  if (host.empty()) {
    err = "Empty host in --telemetry-udp '" + spec + "'";
    return false;
  }

  errno = 0;
  char* end = nullptr;
  const long long port_val = std::strtoll(port_str.c_str(), &end, 10);
  if (errno == ERANGE || end == port_str.c_str() || *end != '\0' || port_val < 1 ||
      port_val > 65535) {
    err = "Invalid port '" + port_str + "' in --telemetry-udp (expected 1..65535)";
    return false;
  }

  out_host = host;
  out_port = static_cast<uint16_t>(port_val);
  return true;
}

}  // namespace rcs::app
