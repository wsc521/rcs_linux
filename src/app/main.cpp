#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <span>
#include <string_view>

#include "app/config_loader.hpp"
#include "comm/comm_types.hpp"
#include "comm/rcs_server.hpp"
#include "core/rt_clock.hpp"
#include "core/rt_thread.hpp"
#include "core/types.hpp"
#include "hal/ethercat_master.hpp"
#include "hal/igh_master.hpp"
#include "hal/sim_master.hpp"
#include "modules/arm/arm_controller.hpp"
#include "modules/arm/joint_config.hpp"
#include "modules/gripper/gripper_controller.hpp"
#include "modules/sensor/sensor_hub.hpp"

namespace {

std::atomic<bool> g_stop_requested{false};

void handle_signal(int /*sig*/) noexcept { g_stop_requested.store(true, std::memory_order_relaxed); }

bool parse_u64(const char* text, uint64_t& out) noexcept {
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

bool parse_i32(const char* text, int& out) noexcept {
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

void print_usage(const char* prog) {
  std::cout
      << "Usage: " << prog
      << " [--sim] [--cycles N] [--tcp] [--rt-prio P] [--cpu C]\n"
      << "                  [--config PATH] [--endpoints-config FILE] [--arm-config FILE]\n"
      << "                  [--watchdog-config FILE] [--ethercat-config FILE]\n"
      << "                  [--telemetry-udp HOST:PORT]\n"
      << "  --sim                    Run with virtual SimMaster backend (default on non-Linux)\n"
      << "  --cycles N               Run N deterministic 1 ms cycles and exit (0 = until SIGINT)\n"
      << "  --tcp                    Use TCP endpoints (tcp://*:5555..5557 or profiles.tcp)\n"
      << "  --rt-prio P              Linux SCHED_FIFO priority (default: 80 hw, 0 in --sim)\n"
      << "  --cpu C                  Pin RT control thread to logical CPU core C (-1 = off)\n"
      << "  --config PATH            Load config directory or combined YAML config file\n"
      << "  --endpoints-config FILE  Override endpoints YAML file\n"
      << "  --arm-config FILE        Override arm YAML file\n"
      << "  --watchdog-config FILE   Override watchdog YAML file\n"
      << "  --ethercat-config FILE   Override ethercat YAML file\n"
      << "  --telemetry-udp H:P      Enable non-RT PlotJuggler UDP JSON stream to HOST:PORT\n";
}

// [RT] Process one trajectory chunk POD from the lock-free gateway queue.
rcs::ErrorCode apply_traj_chunk_rt(rcs::arm::ArmController& arm,
                                   const rcs::comm::TrajectoryChunkPod& chunk,
                                   uint64_t now_ns) noexcept {
  const std::size_t count = std::min<std::size_t>(chunk.point_count, rcs::comm::kMaxPointsPerChunk);
  const std::span<const rcs::arm::TrajectoryPointPod> pts(chunk.points.data(), count);

  if (chunk.is_ring_buffer) {
    if (chunk.clear_tail) {
      arm.clear_ring_buffer_tail(chunk.clear_tail_keep_points);
    }
    if (pts.empty()) {
      return rcs::ErrorCode::None;
    }
    return arm.append_ring_buffer(pts, now_ns);
  }

  if (chunk.begin_offline_upload) {
    const rcs::ErrorCode begin_err = arm.begin_buffer_upload(static_cast<std::size_t>(chunk.total_points));
    if (begin_err != rcs::ErrorCode::None) {
      return begin_err;
    }
  }
  return arm.append_buffer_chunk(static_cast<std::size_t>(chunk.start_index), pts);
}

}  // namespace

int main(int argc, char** argv) {
  bool use_sim = false;
  bool use_tcp = false;
  uint64_t max_cycles = 0;
  int rt_prio = -1;
  int cpu_affinity = -1;
  rcs::app::ConfigPaths cfg_paths{};
  bool has_telemetry_override = false;
  std::string tel_host;
  uint16_t tel_port = 0;

  for (int i = 1; i < argc; ++i) {
    const std::string_view arg(argv[i]);
    if (arg == "--sim") {
      use_sim = true;
    } else if (arg == "--tcp") {
      use_tcp = true;
    } else if (arg == "--cycles") {
      if (i + 1 >= argc || !parse_u64(argv[i + 1], max_cycles)) {
        std::cerr << "[ERROR] Invalid value for --cycles.\n";
        print_usage(argv[0]);
        return 1;
      }
      ++i;
    } else if (arg == "--rt-prio") {
      if (i + 1 >= argc || !parse_i32(argv[i + 1], rt_prio) || rt_prio < 0 || rt_prio > 99) {
        std::cerr << "[ERROR] Invalid value for --rt-prio (expected 0..99).\n";
        print_usage(argv[0]);
        return 1;
      }
      ++i;
    } else if (arg == "--cpu") {
      if (i + 1 >= argc || !parse_i32(argv[i + 1], cpu_affinity) || cpu_affinity < -1) {
        std::cerr << "[ERROR] Invalid value for --cpu.\n";
        print_usage(argv[0]);
        return 1;
      }
      ++i;
    } else if (arg == "--config") {
      if (i + 1 >= argc) {
        std::cerr << "[ERROR] Missing path for --config.\n";
        print_usage(argv[0]);
        return 1;
      }
      cfg_paths.config_path = argv[++i];
    } else if (arg == "--endpoints-config") {
      if (i + 1 >= argc) {
        std::cerr << "[ERROR] Missing path for --endpoints-config.\n";
        print_usage(argv[0]);
        return 1;
      }
      cfg_paths.endpoints_config = argv[++i];
    } else if (arg == "--arm-config") {
      if (i + 1 >= argc) {
        std::cerr << "[ERROR] Missing path for --arm-config.\n";
        print_usage(argv[0]);
        return 1;
      }
      cfg_paths.arm_config = argv[++i];
    } else if (arg == "--watchdog-config") {
      if (i + 1 >= argc) {
        std::cerr << "[ERROR] Missing path for --watchdog-config.\n";
        print_usage(argv[0]);
        return 1;
      }
      cfg_paths.watchdog_config = argv[++i];
    } else if (arg == "--ethercat-config") {
      if (i + 1 >= argc) {
        std::cerr << "[ERROR] Missing path for --ethercat-config.\n";
        print_usage(argv[0]);
        return 1;
      }
      cfg_paths.ethercat_config = argv[++i];
    } else if (arg == "--telemetry-udp") {
      if (i + 1 >= argc) {
        std::cerr << "[ERROR] Missing HOST:PORT for --telemetry-udp.\n";
        print_usage(argv[0]);
        return 1;
      }
      std::string tel_err;
      if (!rcs::app::parse_telemetry_udp_arg(argv[++i], tel_host, tel_port, tel_err)) {
        std::cerr << "[ERROR] " << tel_err << "\n";
        return 1;
      }
      has_telemetry_override = true;
    } else if (arg == "--help" || arg == "-h") {
      print_usage(argv[0]);
      return 0;
    } else {
      std::cerr << "[ERROR] Unknown argument: " << arg << "\n";
      print_usage(argv[0]);
      return 1;
    }
  }

#if !defined(RCS_ENABLE_IGH)
  if (!use_sim) {
    std::cerr << "[INFO] IgH EtherCAT backend not enabled in this build; switching to --sim.\n";
    use_sim = true;
  }
#endif

  rcs::app::AppConfig app_cfg{};
  std::string cfg_err;
  if (!rcs::app::load_app_config(cfg_paths, !use_sim, app_cfg, cfg_err)) {
    std::cerr << "[ERROR] Configuration validation failed: " << cfg_err << "\n";
    return 1;
  }

  if (use_tcp) {
    if (app_cfg.has_tcp_profile) {
      app_cfg.endpoint_cfg.rpc_endpoint = app_cfg.tcp_profile_endpoints.rpc_endpoint;
      app_cfg.endpoint_cfg.pub_endpoint = app_cfg.tcp_profile_endpoints.pub_endpoint;
      app_cfg.endpoint_cfg.stream_endpoint = app_cfg.tcp_profile_endpoints.stream_endpoint;
    } else {
      app_cfg.endpoint_cfg.rpc_endpoint = "tcp://*:5555";
      app_cfg.endpoint_cfg.pub_endpoint = "tcp://*:5556";
      app_cfg.endpoint_cfg.stream_endpoint = "tcp://*:5557";
    }
  }
  if (has_telemetry_override) {
    app_cfg.endpoint_cfg.telemetry.enabled = true;
    app_cfg.endpoint_cfg.telemetry.host = tel_host;
    app_cfg.endpoint_cfg.telemetry.port = tel_port;
  }

  std::signal(SIGINT, handle_signal);
  std::signal(SIGTERM, handle_signal);

  const rcs::arm::ArmParameters& arm_params = app_cfg.arm_params;
  const rcs::gripper::GripperHwConfigPod gripper_cfg = rcs::gripper::make_default_gripper_config();

  std::unique_ptr<rcs::hal::EthercatMaster> master;
  rcs::hal::SimMaster* sim_ptr = nullptr;
  if (use_sim) {
    auto sim = std::make_unique<rcs::hal::SimMaster>();
    if (!sim->init(arm_params.num_joints)) {
      std::cerr << "[ERROR] Failed to initialize SimMaster.\n";
      return 1;
    }
    for (std::size_t j = 0; j < arm_params.num_joints; ++j) {
      sim->set_initial_position_pulses(j, arm_params.joints[j].si_to_pulses(0.0));
    }
    sim->set_gripper_position_pulses(0, gripper_cfg.up_pulse_closed);
    sim->set_gripper_position_pulses(1, gripper_cfg.down_pulse_closed);
    sim_ptr = sim.get();
    master = std::move(sim);
  } else {
    auto igh = std::make_unique<rcs::hal::IghMaster>(app_cfg.igh_cfg);
    if (!igh->init(arm_params.num_joints)) {
      std::cerr << "[ERROR] Failed to initialize IghMaster.\n";
      return 1;
    }
    master = std::move(igh);
  }

  rcs::arm::ArmController arm;
  if (!arm.init(arm_params, app_cfg.watchdog_cfg)) {
    std::cerr << "[ERROR] Failed to initialize ArmController.\n";
    return 1;
  }

  rcs::gripper::GripperController gripper;
  if (!gripper.init(gripper_cfg)) {
    std::cerr << "[ERROR] Failed to initialize GripperController.\n";
    return 1;
  }

  rcs::sensor::SensorHub sensors;
  auto bridge = std::make_unique<rcs::comm::RtCommBridge>();

  // Start non-RT ZeroMQ/Protobuf thread BEFORE elevating this thread to SCHED_FIFO / pinning CPU,
  // so the gateway thread stays SCHED_OTHER and does not contend on the isolated RT core.
  rcs::comm::RcsServer server(app_cfg.endpoint_cfg, *bridge, arm_params);
  if (server.start()) {
    std::cout << "[INFO] RcsServer ZeroMQ gateway started (rpc="
              << app_cfg.endpoint_cfg.rpc_endpoint
              << ", pub=" << app_cfg.endpoint_cfg.pub_endpoint
              << ", stream=" << app_cfg.endpoint_cfg.stream_endpoint
              << ", lease_ttl_ms=" << app_cfg.endpoint_cfg.default_lease_ttl_ms << ").\n";
    if (app_cfg.endpoint_cfg.telemetry.enabled) {
      std::cout << "[INFO] PlotJuggler UDP telemetry enabled -> "
                << app_cfg.endpoint_cfg.telemetry.host << ":"
                << app_cfg.endpoint_cfg.telemetry.port << " ("
                << app_cfg.endpoint_cfg.telemetry.rate_hz << " Hz).\n";
    }
  } else {
#if defined(RCS_ENABLE_COMM)
    std::cerr << "[ERROR] Failed to start RcsServer ZeroMQ gateway.\n";
    master->shutdown();
    return 1;
#endif
  }

  // Configure Linux PREEMPT_RT thread attributes after all startup allocations and non-RT threads.
  rcs::RtThreadConfig rt_cfg{};
  rt_cfg.sched_priority = (rt_prio >= 0) ? rt_prio : (use_sim ? 0 : 80);
  rt_cfg.cpu_affinity = cpu_affinity;
  rt_cfg.lock_memory = !use_sim;
  const rcs::RtThreadResult rt_res = rcs::configure_rt_thread(rt_cfg);
  if (!use_sim) {
    std::cout << "[INFO] RT thread setup: mlockall=" << (rt_res.memory_locked ? "ok" : "skipped")
              << ", sched_fifo=" << (rt_res.scheduler_set ? "ok" : "skipped")
              << ", affinity=" << (rt_res.affinity_set ? "ok" : "unset") << ".\n";
  }

  std::cout << "[INFO] rcs_node started (backend=" << (use_sim ? "sim" : "igh")
            << ", arm_joints=" << arm_params.num_joints
            << ", gripper_jaws=" << master->num_gripper_drives() << ").\n";

  const bool has_gripper = (master->num_gripper_drives() > 0);
  const rcs::ClockDomain clock_domain =
      use_sim ? rcs::ClockDomain::Sim : rcs::ClockDomain::Monotonic;
  std::array<rcs::hal::DriveInput, rcs::kMaxJoints> arm_inputs{};
  std::array<rcs::hal::DriveOutput, rcs::kMaxJoints> arm_outputs{};
  std::array<rcs::hal::DriveInput, rcs::kNumGripperJaws> gripper_inputs{};
  std::array<rcs::hal::DriveOutput, rcs::kNumGripperJaws> gripper_outputs{};

  const uint64_t cycle_period_ns =
      (!use_sim && app_cfg.has_ethercat_cfg)
          ? static_cast<uint64_t>(app_cfg.igh_cfg.cycle_time_ns)
          : static_cast<uint64_t>(std::max<long long>(1, std::llround(arm_params.cycle_time_s * 1e9)));
  constexpr uint32_t kMinShutdownDisableCycles = 5;
  constexpr uint32_t kMaxShutdownCycles = 100;
  bool shutting_down = false;
  uint32_t shutdown_cycles = 0;

  uint64_t cycle = 0;
  uint64_t next_wakeup_ns = rcs::monotonic_now_ns();
  double max_jitter_us = 0.0;
  uint64_t sys_seq = 0;

  while (true) {
    const uint64_t cycle_start_ns = rcs::monotonic_now_ns();
    if (cycle > 0 && cycle_start_ns > next_wakeup_ns) {
      const double jitter_us = static_cast<double>(cycle_start_ns - next_wakeup_ns) / 1000.0;
      if (jitter_us > max_jitter_us) {
        max_jitter_us = jitter_us;
      }
    }

    if (!shutting_down && g_stop_requested.load(std::memory_order_relaxed)) {
      if (max_cycles > 0) {
        break;
      }
      shutting_down = true;
      shutdown_cycles = 0;
      rcs::arm::ArmCommandPod disable_arm{};
      disable_arm.action = rcs::arm::ArmAction::Disable;
      (void)arm.apply_command(disable_arm, cycle_start_ns);
      if (has_gripper) {
        rcs::gripper::GripperCommandPod disable_grip{};
        disable_grip.action = rcs::gripper::GripperAction::Disable;
        (void)gripper.apply_command(disable_grip);
      }
    }

    // 1. Drain incoming commands, configs, trajectory chunks, heartbeats, and stream targets
    //    (ignored once graceful shutdown has started).
    if (!shutting_down) {
      uint64_t hb_ns = 0;
      if (bridge->heartbeat_queue.drain_to_latest(hb_ns)) {
        arm.feed_heartbeat(cycle_start_ns);
      }

      rcs::comm::ArmConfigRequestPod arm_cfg_req{};
      while (bridge->arm_config_queue.try_pop(arm_cfg_req)) {
        rcs::ErrorCode err = rcs::ErrorCode::InvalidCmd;
        if (sim_ptr != nullptr || arm_cfg_req.params.num_joints <= master->num_drives()) {
          err = arm.apply_config(arm_cfg_req.params);
        }
        if (err == rcs::ErrorCode::None && sim_ptr != nullptr) {
          sim_ptr->set_num_drives(arm.parameters().num_joints);
          for (std::size_t j = 0; j < arm.parameters().num_joints; ++j) {
            sim_ptr->set_initial_position_pulses(j, arm.parameters().joints[j].si_to_pulses(0.0));
          }
        }
        (void)bridge->arm_ack_queue.try_push(
            rcs::comm::AckPod{arm_cfg_req.request_id, err == rcs::ErrorCode::None, err});
      }

      rcs::comm::TrajectoryChunkPod chunk_req{};
      while (bridge->arm_traj_chunk_queue.try_pop(chunk_req)) {
        const rcs::ErrorCode err = apply_traj_chunk_rt(arm, chunk_req, cycle_start_ns);
        (void)bridge->arm_ack_queue.try_push(
            rcs::comm::AckPod{chunk_req.request_id, err == rcs::ErrorCode::None, err});
      }

      // Drain stream targets before RPC commands so explicit Stop/Pause/Disable/Move RPCs
      // in the same cycle always take precedence over concurrent Channel 3 stream points.
      rcs::arm::ArmStreamTargetPod stream_target{};
      if (bridge->arm_stream_queue.drain_to_latest(stream_target)) {
        (void)arm.apply_stream_target(stream_target, cycle_start_ns);
      }

      rcs::arm::ArmCommandPod arm_cmd{};
      while (bridge->arm_cmd_queue.try_pop(arm_cmd)) {
        const rcs::ErrorCode err = arm.apply_command(arm_cmd, cycle_start_ns);
        (void)bridge->arm_ack_queue.try_push(
            rcs::comm::AckPod{arm_cmd.request_id, err == rcs::ErrorCode::None, err});
      }

      rcs::comm::GripperConfigRequestPod grip_cfg_req{};
      while (bridge->gripper_config_queue.try_pop(grip_cfg_req)) {
        const rcs::ErrorCode err =
            has_gripper ? gripper.apply_config(grip_cfg_req.config) : rcs::ErrorCode::InvalidCmd;
        if (err == rcs::ErrorCode::None && sim_ptr != nullptr) {
          sim_ptr->set_gripper_position_pulses(0, grip_cfg_req.config.up_pulse_closed);
          sim_ptr->set_gripper_position_pulses(1, grip_cfg_req.config.down_pulse_closed);
        }
        (void)bridge->gripper_ack_queue.try_push(
            rcs::comm::AckPod{grip_cfg_req.request_id, err == rcs::ErrorCode::None, err});
      }

      rcs::gripper::GripperCommandPod grip_cmd{};
      while (bridge->gripper_cmd_queue.try_pop(grip_cmd)) {
        const rcs::ErrorCode err =
            has_gripper ? gripper.apply_command(grip_cmd) : rcs::ErrorCode::InvalidCmd;
        (void)bridge->gripper_ack_queue.try_push(
            rcs::comm::AckPod{grip_cmd.request_id, err == rcs::ErrorCode::None, err});
      }
    }

    // 2. Fieldbus receive -> RT control updates -> fieldbus send.
    // Always call cycle_send() even while !fieldbus_ok (with fail-safe outputs) so IgH EtherCAT
    // keeps exchanging cyclic frames and DC sync to transition slaves INIT -> PREOP -> SAFEOP -> OP.
    const bool fieldbus_ok = master->cycle_receive();
    const std::size_t active_joints = arm.parameters().num_joints;
    const std::size_t bus_drives = master->num_drives();
    if (fieldbus_ok) {
      for (std::size_t j = 0; j < active_joints; ++j) {
        arm_inputs[j] = master->drive_input(j);
      }
      arm.cycle_update(cycle_start_ns, clock_domain, arm_inputs, arm_outputs);
      if (has_gripper) {
        for (std::size_t g = 0; g < rcs::kNumGripperJaws; ++g) {
          gripper_inputs[g] = master->gripper_input(g);
        }
        gripper.cycle_update(cycle_start_ns, clock_domain, gripper_inputs, gripper_outputs);
      }
      sensors.update(cycle_start_ns, clock_domain, master->ft_raw(), master->ul_raw());
    } else {
      // Fail-safe: preserve last-known actual_pos_pulses while marking drives offline so
      // QuickStop/Disable PDOs hold current encoder position instead of jumping to 0.
      for (std::size_t j = 0; j < active_joints; ++j) {
        arm_inputs[j] = master->drive_input(j);
        arm_inputs[j].online = false;
      }
      arm.cycle_update(cycle_start_ns, clock_domain, arm_inputs, arm_outputs);
      if (has_gripper) {
        for (std::size_t g = 0; g < rcs::kNumGripperJaws; ++g) {
          gripper_inputs[g] = master->gripper_input(g);
          gripper_inputs[g].online = false;
        }
        gripper.cycle_update(cycle_start_ns, clock_domain, gripper_inputs, gripper_outputs);
      }
      sensors.update(cycle_start_ns, clock_domain, rcs::hal::FtRawPdo{}, rcs::hal::UlRawPdo{});
    }

    for (std::size_t j = 0; j < active_joints; ++j) {
      master->drive_output(j) = arm_outputs[j];
    }
    // Keep any extra physical drives beyond active_joints safely disabled at their actual position.
    for (std::size_t j = active_joints; j < bus_drives; ++j) {
      rcs::hal::DriveOutput safe_out{};
      safe_out.control_word = static_cast<uint16_t>(rcs::hal::Ds402Command::DisableVoltage);
      safe_out.target_pos_pulses = master->drive_input(j).actual_pos_pulses;
      master->drive_output(j) = safe_out;
    }
    if (has_gripper) {
      for (std::size_t g = 0; g < rcs::kNumGripperJaws; ++g) {
        master->gripper_output(g) = gripper_outputs[g];
      }
    }
    master->io_output_bits() = shutting_down ? uint16_t{0} : arm.io_16_output();
    master->cycle_send();

    // 3. Publish immutable POD snapshots via lock-free SeqLocks.
    const uint64_t cycle_end_ns = rcs::monotonic_now_ns();
    rcs::SystemStatePod sys{};
    sys.header.seq = ++sys_seq;
    sys.header.stamp_ns = cycle_start_ns;
    sys.header.clock_domain = clock_domain;
    sys.header.valid = true;
    sys.sim_mode = use_sim;
    sys.ethercat_operational = fieldbus_ok;
    const rcs::ErrorCode gripper_err = has_gripper ? gripper.error_code() : rcs::ErrorCode::None;
    sys.error_code = (arm.error_code() != rcs::ErrorCode::None) ? arm.error_code() : gripper_err;
    sys.rt_cycle_time_us =
        (cycle_end_ns >= cycle_start_ns) ? static_cast<double>(cycle_end_ns - cycle_start_ns) / 1000.0
                                         : 0.0;
    sys.rt_max_jitter_us = max_jitter_us;
    sys.fieldbus = master->fieldbus_status();

    bridge->arm_state.write(arm.feedback());
    if (has_gripper) {
      bridge->gripper_state.write(gripper.feedback());
    }
    bridge->ft_state.write(sensors.ft_state());
    bridge->ul_state.write(sensors.ul_state());
    bridge->sys_state.write(sys);

    ++cycle;
    if (max_cycles > 0 && cycle >= max_cycles) {
      break;
    }
    if (shutting_down) {
      ++shutdown_cycles;
      const bool drives_safe = !arm.drive().any_op_enabled() &&
                               (!has_gripper || !gripper.drive().any_op_enabled());
      if ((shutdown_cycles >= kMinShutdownDisableCycles && (drives_safe || !fieldbus_ok)) ||
          shutdown_cycles >= kMaxShutdownCycles) {
        break;
      }
    }

    next_wakeup_ns += cycle_period_ns;
    if (next_wakeup_ns < cycle_start_ns) {
      // Avoid zero-interval catch-up burst after a scheduling overrun.
      next_wakeup_ns = cycle_start_ns + cycle_period_ns;
    }
    rcs::sleep_until_monotonic_ns(next_wakeup_ns);
  }

  server.stop();
  master->shutdown();
  std::cout << "[INFO] rcs_node stopped after " << cycle
            << " cycles (arm_state=" << rcs::arm_state_name(arm.state())
            << ", arm_err=" << rcs::error_code_name(arm.error_code())
            << ", gripper_state=" << rcs::gripper::gripper_state_name(gripper.state())
            << ", gripper_err=" << rcs::error_code_name(gripper.error_code()) << ").\n";
  return 0;
}
