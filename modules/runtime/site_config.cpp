#include "modules/runtime/site_config.hpp"

#include <yaml-cpp/yaml.h>

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <string>
#include <string_view>

#include "communication/config/comm_config.hpp"
#include "core/config/watchdog_config.hpp"
#include "core/yaml_utils.hpp"
#include "hardware/config/ethercat_config.hpp"
#include "modules/arm/config/arm_config.hpp"
#include "modules/gripper/config/gripper_config.hpp"

namespace rcs::runtime {

namespace {

namespace fs = std::filesystem;

bool has_site_options(const fs::path& root_dir, const std::string& site_dir) {
  std::error_code ec;
  return fs::exists(root_dir / site_dir / "run_options.yaml", ec);
}

std::string resolve_config_path(const std::string& raw, const fs::path& config_dir) {
  const fs::path p(raw);
  if (p.is_absolute()) {
    return p.string();
  }
  return (config_dir / p).lexically_normal().string();
}

void apply_tcp_endpoint_selection(SiteRuntimeConfig& cfg) {
  if (!cfg.runtime.use_tcp) {
    return;
  }
  if (cfg.has_tcp_profile) {
    cfg.endpoint_cfg.rpc_endpoint = cfg.tcp_profile_endpoints.rpc_endpoint;
    cfg.endpoint_cfg.pub_endpoint = cfg.tcp_profile_endpoints.pub_endpoint;
    cfg.endpoint_cfg.stream_endpoint = cfg.tcp_profile_endpoints.stream_endpoint;
  } else {
    cfg.endpoint_cfg.rpc_endpoint = "tcp://*:5555";
    cfg.endpoint_cfg.pub_endpoint = "tcp://*:5556";
    cfg.endpoint_cfg.stream_endpoint = "tcp://*:5557";
  }
}

bool parse_u64_arg(const char* text, uint64_t& out) noexcept {
  if (text == nullptr || text[0] == '\0' || text[0] == '-') {
    return false;
  }
  errno = 0;
  char* end = nullptr;
  const unsigned long long val = std::strtoull(text, &end, 10);
  if (errno != 0 || end == text || *end != '\0') {
    return false;
  }
  out = static_cast<uint64_t>(val);
  return true;
}

bool parse_i32_arg(const char* text, int& out) noexcept {
  if (text == nullptr || text[0] == '\0') {
    return false;
  }
  errno = 0;
  char* end = nullptr;
  const long val = std::strtol(text, &end, 10);
  if (errno != 0 || end == text || *end != '\0' || val < -1000 || val > 1000) {
    return false;
  }
  out = static_cast<int>(val);
  return true;
}

}  // namespace

std::string find_project_root_for_site(const std::string& site_dir) {
  std::error_code ec;
  fs::path cur = fs::current_path(ec);
  for (int depth = 0; depth < 6 && !cur.empty(); ++depth) {
    if (has_site_options(cur, site_dir)) {
      return cur.string();
    }
    const fs::path parent = cur.parent_path();
    if (parent == cur) {
      break;
    }
    cur = parent;
  }

#if defined(RCS_SOURCE_DIR)
  const fs::path src_dir(RCS_SOURCE_DIR);
  if (has_site_options(src_dir, site_dir)) {
    return src_dir.string();
  }
#endif

  return fs::current_path(ec).string();
}

bool load_site_runtime_file(const std::string& options_yaml_path,
                            SiteRuntimeConfig& out,
                            std::string& err,
                            const std::string& mode_override) {
  err.clear();
  out = SiteRuntimeConfig{};

  YAML::Node root;
  if (!yaml_util::load_yaml_file(options_yaml_path, root, err)) {
    return false;
  }

  const fs::path config_dir = fs::path(options_yaml_path).parent_path();

  YAML::Node site_node;
  if (!yaml_util::require_map(root, "site", "runtime", site_node, err)) {
    return false;
  }
  if (!yaml_util::parse_nonempty_string(site_node, "name", "site", out.runtime.site_name, err)) {
    return false;
  }

  std::string selected_mode = mode_override;
  if (selected_mode.empty()) {
    if (!yaml_util::parse_nonempty_string(site_node, "active_mode", "site", selected_mode, err)) {
      return false;
    }
  }
  out.runtime.active_mode = selected_mode;

  YAML::Node modes_node;
  if (!yaml_util::require_map(root, "modes", "runtime", modes_node, err)) {
    return false;
  }
  YAML::Node mode;
  if (!yaml_util::require_map(modes_node, selected_mode.c_str(), "modes", mode, err)) {
    return false;
  }
  const std::string mctx = "modes." + selected_mode;

  if (mode["description"].IsDefined() && mode["description"].IsScalar()) {
    out.runtime.description = mode["description"].Scalar();
  }
  if (mode["sim_mode"].IsDefined() &&
      !yaml_util::parse_bool_field(mode, "sim_mode", mctx, out.runtime.sim_mode, err)) {
    return false;
  }
  if (mode["use_tcp"].IsDefined() &&
      !yaml_util::parse_bool_field(mode, "use_tcp", mctx, out.runtime.use_tcp, err)) {
    return false;
  }
  if (mode["rt_prio"].IsDefined() &&
      !yaml_util::parse_ranged_int(mode, "rt_prio", mctx, -1, 99, out.runtime.rt_prio, err)) {
    return false;
  }
  if (mode["cpu_affinity"].IsDefined() &&
      !yaml_util::parse_ranged_int(mode, "cpu_affinity", mctx, -1, 1024, out.runtime.cpu_affinity,
                                   err)) {
    return false;
  }
  if (mode["max_cycles"].IsDefined() &&
      !yaml_util::parse_ranged_int(mode, "max_cycles", mctx, 0,
                                   std::numeric_limits<int64_t>::max(), out.runtime.max_cycles,
                                   err)) {
    return false;
  }
  out.runtime.enable_server = false;

  YAML::Node cfg_node;
  if (!yaml_util::require_map(mode, "configs", mctx, cfg_node, err)) {
    return false;
  }

  std::string arm_rel;
  if (!yaml_util::parse_nonempty_string(cfg_node, "arm", mctx + ".configs", arm_rel, err)) {
    return false;
  }
  if (!arm::load_arm_config(resolve_config_path(arm_rel, config_dir), out.arm_params, err)) {
    return false;
  }

  if (cfg_node["gripper"].IsDefined() && !cfg_node["gripper"].IsNull()) {
    std::string grip_rel;
    if (!yaml_util::parse_nonempty_string(cfg_node, "gripper", mctx + ".configs", grip_rel, err)) {
      return false;
    }
    if (!gripper::load_gripper_config(resolve_config_path(grip_rel, config_dir), out.gripper_cfg,
                                      err)) {
      return false;
    }
  }

  if (cfg_node["watchdog"].IsDefined() && !cfg_node["watchdog"].IsNull()) {
    std::string wd_rel;
    if (!yaml_util::parse_nonempty_string(cfg_node, "watchdog", mctx + ".configs", wd_rel, err)) {
      return false;
    }
    if (!config::load_watchdog_config(resolve_config_path(wd_rel, config_dir), out.watchdog_cfg,
                                      out.lease_ttl_ms, err)) {
      return false;
    }
  }

  if (cfg_node["endpoints"].IsDefined() && !cfg_node["endpoints"].IsNull()) {
    std::string ep_rel;
    if (!yaml_util::parse_nonempty_string(cfg_node, "endpoints", mctx + ".configs", ep_rel, err)) {
      return false;
    }
    if (!comm::load_endpoints_config(resolve_config_path(ep_rel, config_dir), out.endpoint_cfg,
                                     &out.tcp_profile_endpoints, &out.has_tcp_profile, err)) {
      return false;
    }
  }
  out.endpoint_cfg.default_lease_ttl_ms = out.lease_ttl_ms;
  apply_tcp_endpoint_selection(out);

  // Optional site-level telemetry_udp override in run_options.yaml.
  if (root["telemetry_udp"].IsDefined() && !root["telemetry_udp"].IsNull()) {
    YAML::Node tnode;
    if (!yaml_util::require_map(root, "telemetry_udp", "runtime", tnode, err)) {
      return false;
    }
    if (!yaml_util::parse_bool_field(tnode, "enabled", "telemetry_udp",
                                     out.endpoint_cfg.telemetry.enabled, err)) {
      return false;
    }
    if (tnode["host"].IsDefined() && tnode["host"].IsScalar()) {
      out.endpoint_cfg.telemetry.host = tnode["host"].Scalar();
    }
    if (tnode["port"].IsDefined() &&
        !yaml_util::parse_ranged_int(tnode, "port", "telemetry_udp", 1, 65535,
                                     out.endpoint_cfg.telemetry.port, err)) {
      return false;
    }
    if (tnode["rate_hz"].IsDefined() &&
        !yaml_util::parse_ranged_int(tnode, "rate_hz", "telemetry_udp", 1, 1000,
                                     out.endpoint_cfg.telemetry.rate_hz, err)) {
      return false;
    }
  }

  if (cfg_node["ethercat"].IsDefined() && !cfg_node["ethercat"].IsNull()) {
    std::string ec_rel;
    if (!yaml_util::parse_nonempty_string(cfg_node, "ethercat", mctx + ".configs", ec_rel, err)) {
      return false;
    }
    if (!hal::load_ethercat_config(resolve_config_path(ec_rel, config_dir),
                                   out.arm_params.num_joints, out.igh_cfg, err)) {
      return false;
    }
    out.has_ethercat_cfg = true;

    const double arm_cycle_ns = out.arm_params.cycle_time_s * 1e9;
    const double ec_cycle_ns = static_cast<double>(out.igh_cfg.cycle_time_ns);
    if (std::abs(arm_cycle_ns - ec_cycle_ns) > 1000.0) {
      err = "Cycle time mismatch between arm.cycle_time_s and ethercat.master.cycle_time_s";
      return false;
    }
  } else if (!out.runtime.sim_mode) {
    err = mctx + ".configs.ethercat is required when sim_mode is false";
    return false;
  }

  return true;
}

bool load_site_config(const std::string& site_dir,
                      SiteRuntimeConfig& out,
                      std::string& err,
                      const std::string& mode_override,
                      const std::string& project_root) {
  if (site_dir.empty()) {
    err = "Site directory name must not be empty";
    return false;
  }
  const fs::path root_dir = project_root.empty() ? fs::path(find_project_root_for_site(site_dir))
                                                 : fs::path(project_root);
  const fs::path options_path = root_dir / site_dir / "run_options.yaml";
  return load_site_runtime_file(options_path.string(), out, err, mode_override);
}

bool load_site_config_from_args(int argc,
                                char** argv,
                                const std::string& default_site_dir,
                                SiteRuntimeConfig& out,
                                bool& out_show_help,
                                std::string& err) {
  err.clear();
  out_show_help = false;

  std::string site_dir = default_site_dir;
  std::string mode_override;
  bool override_sim = false;
  bool sim_val = false;
  bool override_tcp = false;
  bool tcp_val = false;
  bool override_cycles = false;
  uint64_t cycles_val = 0;
  bool override_rt_prio = false;
  int rt_prio_val = -1;
  bool override_cpu = false;
  int cpu_val = -1;
  bool override_telemetry = false;
  std::string tel_host;
  uint16_t tel_port = 0;

  for (int i = 1; i < argc; ++i) {
    const std::string_view arg(argv[i]);
    if (arg == "--help" || arg == "-h") {
      out_show_help = true;
      return true;
    } else if (arg == "--site") {
      if (i + 1 >= argc) {
        err = "Missing site directory for --site";
        return false;
      }
      site_dir = argv[++i];
    } else if (arg == "--mode" || arg == "--preset") {
      if (i + 1 >= argc) {
        err = "Missing mode name for --mode";
        return false;
      }
      mode_override = argv[++i];
    } else if (arg == "--sim") {
      override_sim = true;
      sim_val = true;
    } else if (arg == "--hw") {
      override_sim = true;
      sim_val = false;
    } else if (arg == "--tcp") {
      override_tcp = true;
      tcp_val = true;
    } else if (arg == "--ipc") {
      override_tcp = true;
      tcp_val = false;
    } else if (arg == "--cycles") {
      if (i + 1 >= argc || !parse_u64_arg(argv[i + 1], cycles_val)) {
        err = "Invalid value for --cycles";
        return false;
      }
      override_cycles = true;
      ++i;
    } else if (arg == "--rt-prio") {
      if (i + 1 >= argc || !parse_i32_arg(argv[i + 1], rt_prio_val) || rt_prio_val < 0 ||
          rt_prio_val > 99) {
        err = "Invalid value for --rt-prio (expected 0..99)";
        return false;
      }
      override_rt_prio = true;
      ++i;
    } else if (arg == "--cpu") {
      if (i + 1 >= argc || !parse_i32_arg(argv[i + 1], cpu_val) || cpu_val < -1) {
        err = "Invalid value for --cpu";
        return false;
      }
      override_cpu = true;
      ++i;
    } else if (arg == "--telemetry-udp") {
      if (i + 1 >= argc) {
        err = "Missing HOST:PORT for --telemetry-udp";
        return false;
      }
      if (!comm::parse_telemetry_udp_spec(argv[++i], tel_host, tel_port, err)) {
        return false;
      }
      override_telemetry = true;
    } else {
      err = "Unknown argument: " + std::string(arg);
      return false;
    }
  }

  if (!load_site_config(site_dir, out, err, mode_override)) {
    return false;
  }

  if (override_sim) {
    out.runtime.sim_mode = sim_val;
  }
  if (override_tcp) {
    out.runtime.use_tcp = tcp_val;
    if (tcp_val) {
      apply_tcp_endpoint_selection(out);
    }
  }
  if (override_cycles) {
    out.runtime.max_cycles = cycles_val;
  }
  if (override_rt_prio) {
    out.runtime.rt_prio = rt_prio_val;
  }
  if (override_cpu) {
    out.runtime.cpu_affinity = cpu_val;
  }
  if (override_telemetry) {
    out.endpoint_cfg.telemetry.enabled = true;
    out.endpoint_cfg.telemetry.host = tel_host;
    out.endpoint_cfg.telemetry.port = tel_port;
  }
  return true;
}

}  // namespace rcs::runtime
