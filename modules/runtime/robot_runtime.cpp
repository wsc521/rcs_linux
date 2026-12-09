#include "modules/runtime/robot_runtime.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <span>
#include <thread>

#include "core/rt_clock.hpp"
#include "core/rt_thread.hpp"
#include "hardware/igh_master.hpp"

namespace rcs::runtime {

namespace {

std::atomic<RobotRuntime*> g_signal_runtime{nullptr};

void handle_shutdown_signal(int /*sig*/) noexcept {
  RobotRuntime* rt = g_signal_runtime.load(std::memory_order_relaxed);
  if (rt != nullptr) {
    rt->request_stop();
  }
}

// [RT] Process one trajectory chunk POD from the lock-free gateway queue.
ErrorCode apply_traj_chunk_rt(arm::ArmController& arm,
                              const comm::TrajectoryChunkPod& chunk,
                              uint64_t now_ns) noexcept {
  const std::size_t count = std::min<std::size_t>(chunk.point_count, comm::kMaxPointsPerChunk);
  const std::span<const arm::TrajectoryPointPod> pts(chunk.points.data(), count);

  if (chunk.is_ring_buffer) {
    if (chunk.clear_tail) {
      arm.clear_ring_buffer_tail(chunk.clear_tail_keep_points);
    }
    if (pts.empty()) {
      return ErrorCode::None;
    }
    return arm.append_ring_buffer(pts, now_ns);
  }

  if (chunk.begin_offline_upload) {
    const ErrorCode begin_err = arm.begin_buffer_upload(static_cast<std::size_t>(chunk.total_points));
    if (begin_err != ErrorCode::None) {
      return begin_err;
    }
  }
  return arm.append_buffer_chunk(static_cast<std::size_t>(chunk.start_index), pts);
}

}  // namespace

RobotRuntime::~RobotRuntime() { stop(); }

void RobotRuntime::install_signal_handlers(RobotRuntime* instance) noexcept {
  g_signal_runtime.store(instance, std::memory_order_relaxed);
  std::signal(SIGINT, handle_shutdown_signal);
  std::signal(SIGTERM, handle_shutdown_signal);
}

void RobotRuntime::set_rt_callback(RtCycleCallback callback, void* user_ctx) noexcept {
  rt_callback_ = callback;
  rt_user_ctx_ = user_ctx;
}

bool RobotRuntime::init(const SiteRuntimeConfig& config, std::string& err) {
  err.clear();
  if (initialized_) {
    err = "RobotRuntime is already initialized";
    return false;
  }

  config_ = config;
  use_sim_ = config_.runtime.sim_mode;

#if !defined(RCS_ENABLE_IGH)
  if (!use_sim_) {
    err = "Mode '" + config_.runtime.active_mode +
          "' requires real IgH EtherCAT (sim_mode=false), but this binary was built with "
          "RCS_ENABLE_IGH=OFF. Select the 'linux-rt-release' CMake profile in CLion's top "
          "toolbar, or switch site.active_mode to a sim_* mode in run_options.yaml.";
    return false;
  }
#endif

  const arm::ArmParameters& arm_params = config_.arm_params;
  const gripper::GripperHwConfigPod& gripper_cfg = config_.gripper_cfg;

  sim_ptr_ = nullptr;
  if (use_sim_) {
    auto sim = std::make_unique<hal::SimMaster>();
    if (!sim->init(arm_params.num_joints)) {
      err = "Failed to initialize SimMaster";
      return false;
    }
    for (std::size_t j = 0; j < arm_params.num_joints; ++j) {
      sim->set_initial_position_pulses(j, arm_params.joints[j].si_to_pulses(0.0));
    }
    sim->set_gripper_position_pulses(0, gripper_cfg.up_pulse_closed);
    sim->set_gripper_position_pulses(1, gripper_cfg.down_pulse_closed);
    sim_ptr_ = sim.get();
    master_ = std::move(sim);
  } else {
    auto igh = std::make_unique<hal::IghMaster>(config_.igh_cfg);
    if (!igh->init(arm_params.num_joints)) {
      err = "Failed to initialize IghMaster";
      return false;
    }
    master_ = std::move(igh);
  }

  if (!arm_.init(arm_params, config_.watchdog_cfg)) {
    master_->shutdown();
    err = "Failed to initialize ArmController";
    return false;
  }
  if (!gripper_.init(gripper_cfg)) {
    master_->shutdown();
    err = "Failed to initialize GripperController";
    return false;
  }

  has_gripper_ = (master_->num_gripper_drives() > 0);
  bridge_ = std::make_unique<comm::RtCommBridge>();
  arm_api_ = std::make_unique<arm::ArmApi>(*bridge_, arm_params.num_joints);
  gripper_api_ = std::make_unique<gripper::GripperApi>(*bridge_);

  // Start non-RT ZeroMQ/Protobuf thread BEFORE elevating the RT thread to SCHED_FIFO,
  // so gateway I/O stays SCHED_OTHER and does not contend on isolated RT cores.
  if (config_.runtime.enable_server) {
    server_ = std::make_unique<comm::RcsServer>(config_.endpoint_cfg, *bridge_, arm_params);
    if (server_->start()) {
      std::cout << "[INFO] RcsServer ZeroMQ gateway started (rpc="
                << config_.endpoint_cfg.rpc_endpoint
                << ", pub=" << config_.endpoint_cfg.pub_endpoint
                << ", stream=" << config_.endpoint_cfg.stream_endpoint
                << ", lease_ttl_ms=" << config_.endpoint_cfg.default_lease_ttl_ms << ").\n";
      if (config_.endpoint_cfg.telemetry.enabled) {
        std::cout << "[INFO] PlotJuggler UDP telemetry enabled -> "
                  << config_.endpoint_cfg.telemetry.host << ":"
                  << config_.endpoint_cfg.telemetry.port << " ("
                  << config_.endpoint_cfg.telemetry.rate_hz << " Hz).\n";
      }
    } else {
#if defined(RCS_ENABLE_COMM)
      master_->shutdown();
      err = "Failed to start RcsServer ZeroMQ gateway";
      return false;
#endif
    }
  }

  stop_requested_.store(false, std::memory_order_relaxed);
  cycle_count_.store(0, std::memory_order_relaxed);
  initialized_ = true;
  return true;
}

int RobotRuntime::run_blocking() {
  if (!initialized_) {
    return 1;
  }
  install_signal_handlers(this);
  running_.store(true, std::memory_order_release);
  rt_loop();
  running_.store(false, std::memory_order_release);

  if (server_) {
    server_->stop();
  }
  if (master_) {
    master_->shutdown();
  }
  if (g_signal_runtime.load(std::memory_order_relaxed) == this) {
    g_signal_runtime.store(nullptr, std::memory_order_relaxed);
  }
  return 0;
}

bool RobotRuntime::start() {
  if (!initialized_ || running_.load(std::memory_order_acquire)) {
    return false;
  }
  install_signal_handlers(this);
  stop_requested_.store(false, std::memory_order_relaxed);
  running_.store(true, std::memory_order_release);
  rt_thread_ = std::thread([this]() {
    rt_loop();
    running_.store(false, std::memory_order_release);
  });
  return true;
}

void RobotRuntime::stop() noexcept {
  stop_requested_.store(true, std::memory_order_relaxed);
  if (rt_thread_.joinable()) {
    rt_thread_.join();
  }
  running_.store(false, std::memory_order_release);
  if (server_) {
    server_->stop();
    server_.reset();
  }
  if (master_) {
    master_->shutdown();
    master_.reset();
  }
  if (g_signal_runtime.load(std::memory_order_relaxed) == this) {
    g_signal_runtime.store(nullptr, std::memory_order_relaxed);
  }
  initialized_ = false;
}

bool RobotRuntime::wait_until_ready(uint32_t timeout_ms) const {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    if (!running_.load(std::memory_order_acquire) && cycle_count_.load(std::memory_order_acquire) > 0) {
      return false;
    }
    SystemStatePod sys{};
    if (bridge_ && bridge_->sys_state.try_read(sys) && sys.header.valid) {
      if (use_sim_ || sys.ethercat_operational) {
        return true;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return false;
}

SystemStatePod RobotRuntime::system_state() const noexcept {
  SystemStatePod s{};
  if (bridge_) {
    (void)bridge_->sys_state.try_read(s);
  }
  return s;
}

sensor::FtStatePod RobotRuntime::ft_state() const noexcept {
  sensor::FtStatePod s{};
  if (bridge_) {
    (void)bridge_->ft_state.try_read(s);
  }
  return s;
}

sensor::UlStatePod RobotRuntime::ul_state() const noexcept {
  sensor::UlStatePod s{};
  if (bridge_) {
    (void)bridge_->ul_state.try_read(s);
  }
  return s;
}

gripper::GripperStatePod RobotRuntime::gripper_state() const noexcept {
  gripper::GripperStatePod s{};
  if (bridge_) {
    (void)bridge_->gripper_state.try_read(s);
  }
  return s;
}

void RobotRuntime::rt_loop() {
  RtThreadConfig rt_cfg{};
  rt_cfg.sched_priority =
      (config_.runtime.rt_prio >= 0) ? config_.runtime.rt_prio : (use_sim_ ? 0 : 80);
  rt_cfg.cpu_affinity = config_.runtime.cpu_affinity;
  rt_cfg.lock_memory = !use_sim_;
  const RtThreadResult rt_res = configure_rt_thread(rt_cfg);
  if (!use_sim_) {
    std::cout << "[INFO] RT thread setup: mlockall=" << (rt_res.memory_locked ? "ok" : "skipped")
              << ", sched_fifo=" << (rt_res.scheduler_set ? "ok" : "skipped")
              << ", affinity=" << (rt_res.affinity_set ? "ok" : "unset") << ".\n";
  }

  std::cout << "[INFO] RobotRuntime started (site=" << config_.runtime.site_name
            << ", mode=" << config_.runtime.active_mode
            << ", backend=" << (use_sim_ ? "sim" : "igh")
            << ", arm_joints=" << config_.arm_params.num_joints
            << ", gripper_jaws=" << master_->num_gripper_drives()
            << ", server=" << (config_.runtime.enable_server ? "on" : "off") << ").\n";

  const ClockDomain clock_domain = use_sim_ ? ClockDomain::Sim : ClockDomain::Monotonic;
  const bool local_keepalive = !config_.runtime.enable_server;
  std::array<hal::DriveInput, kMaxJoints> arm_inputs{};
  std::array<hal::DriveOutput, kMaxJoints> arm_outputs{};
  std::array<hal::DriveInput, kNumGripperJaws> gripper_inputs{};
  std::array<hal::DriveOutput, kNumGripperJaws> gripper_outputs{};

  const uint64_t cycle_period_ns =
      (!use_sim_ && config_.has_ethercat_cfg)
          ? static_cast<uint64_t>(config_.igh_cfg.cycle_time_ns)
          : static_cast<uint64_t>(
                std::max<long long>(1, std::llround(config_.arm_params.cycle_time_s * 1e9)));
  const double dt_s = static_cast<double>(cycle_period_ns) * 1e-9;

  constexpr uint32_t kMinShutdownDisableCycles = 5;
  constexpr uint32_t kMaxShutdownCycles = 100;
  bool shutting_down = false;
  uint32_t shutdown_cycles = 0;

  uint64_t cycle = 0;
  uint64_t next_wakeup_ns = monotonic_now_ns();
  double max_jitter_us = 0.0;
  uint64_t sys_seq = 0;
  const uint64_t max_cycles = config_.runtime.max_cycles;

  while (true) {
    const uint64_t cycle_start_ns = monotonic_now_ns();
    if (cycle > 0 && cycle_start_ns > next_wakeup_ns) {
      const double jitter_us = static_cast<double>(cycle_start_ns - next_wakeup_ns) / 1000.0;
      if (jitter_us > max_jitter_us) {
        max_jitter_us = jitter_us;
      }
    }

    if (!shutting_down && stop_requested_.load(std::memory_order_relaxed)) {
      if (max_cycles > 0) {
        break;
      }
      shutting_down = true;
      shutdown_cycles = 0;
      (void)arm_.disable_rt(cycle_start_ns);
      if (has_gripper_) {
        gripper::GripperCommandPod disable_grip{};
        disable_grip.action = gripper::GripperAction::Disable;
        (void)gripper_.apply_command(disable_grip);
      }
    }

    // 1. Drain incoming lock-free commands, configs, trajectory chunks, heartbeats, and streams.
    if (!shutting_down) {
      if (local_keepalive) {
        arm_.feed_heartbeat(cycle_start_ns);
      } else {
        uint64_t hb_ns = 0;
        if (bridge_->heartbeat_queue.drain_to_latest(hb_ns)) {
          arm_.feed_heartbeat(cycle_start_ns);
        }
      }

      comm::ArmConfigRequestPod arm_cfg_req{};
      while (bridge_->arm_config_queue.try_pop(arm_cfg_req)) {
        ErrorCode err = ErrorCode::InvalidCmd;
        if (sim_ptr_ != nullptr || arm_cfg_req.params.num_joints <= master_->num_drives()) {
          err = arm_.apply_config(arm_cfg_req.params);
        }
        if (err == ErrorCode::None && sim_ptr_ != nullptr) {
          sim_ptr_->set_num_drives(arm_.parameters().num_joints);
          for (std::size_t j = 0; j < arm_.parameters().num_joints; ++j) {
            sim_ptr_->set_initial_position_pulses(j, arm_.parameters().joints[j].si_to_pulses(0.0));
          }
        }
        (void)bridge_->arm_ack_queue.try_push(
            comm::AckPod{arm_cfg_req.request_id, err == ErrorCode::None, err});
      }

      comm::TrajectoryChunkPod chunk_req{};
      while (bridge_->arm_traj_chunk_queue.try_pop(chunk_req)) {
        const ErrorCode err = apply_traj_chunk_rt(arm_, chunk_req, cycle_start_ns);
        (void)bridge_->arm_ack_queue.try_push(
            comm::AckPod{chunk_req.request_id, err == ErrorCode::None, err});
      }

      // Drain stream targets before explicit RPC commands so Stop/Pause/Disable take precedence.
      arm::ArmStreamTargetPod stream_target{};
      if (bridge_->arm_stream_queue.drain_to_latest(stream_target)) {
        (void)arm_.apply_stream_target(stream_target, cycle_start_ns);
      }

      arm::ArmCommandPod arm_cmd{};
      while (bridge_->arm_cmd_queue.try_pop(arm_cmd)) {
        const ErrorCode err = arm_.apply_command(arm_cmd, cycle_start_ns);
        (void)bridge_->arm_ack_queue.try_push(
            comm::AckPod{arm_cmd.request_id, err == ErrorCode::None, err});
      }

      comm::GripperConfigRequestPod grip_cfg_req{};
      while (bridge_->gripper_config_queue.try_pop(grip_cfg_req)) {
        const ErrorCode err =
            has_gripper_ ? gripper_.apply_config(grip_cfg_req.config) : ErrorCode::InvalidCmd;
        if (err == ErrorCode::None && sim_ptr_ != nullptr) {
          sim_ptr_->set_gripper_position_pulses(0, grip_cfg_req.config.up_pulse_closed);
          sim_ptr_->set_gripper_position_pulses(1, grip_cfg_req.config.down_pulse_closed);
        }
        (void)bridge_->gripper_ack_queue.try_push(
            comm::AckPod{grip_cfg_req.request_id, err == ErrorCode::None, err});
      }

      gripper::GripperCommandPod grip_cmd{};
      while (bridge_->gripper_cmd_queue.try_pop(grip_cmd)) {
        const ErrorCode err =
            has_gripper_ ? gripper_.apply_command(grip_cmd) : ErrorCode::InvalidCmd;
        (void)bridge_->gripper_ack_queue.try_push(
            comm::AckPod{grip_cmd.request_id, err == ErrorCode::None, err});
      }
    }

    // 2. Fieldbus receive -> optional 1 kHz [RT] user callback -> RT control updates -> send.
    const bool fieldbus_ok = master_->cycle_receive();
    const std::size_t active_joints = arm_.parameters().num_joints;
    const std::size_t bus_drives = master_->num_drives();

    if (fieldbus_ok) {
      sensors_.update(cycle_start_ns, clock_domain, master_->ft_raw(), master_->ul_raw());
    } else {
      sensors_.update(cycle_start_ns, clock_domain, hal::FtRawPdo{}, hal::UlRawPdo{});
    }

    if (!shutting_down && rt_callback_ != nullptr) {
      const RtCycleContext ctx{cycle, cycle_start_ns, dt_s, fieldbus_ok, arm_, gripper_, sensors_};
      rt_callback_(ctx, rt_user_ctx_);
    }

    for (std::size_t j = 0; j < active_joints; ++j) {
      arm_inputs[j] = master_->drive_input(j);
      if (!fieldbus_ok) {
        arm_inputs[j].online = false;
      }
    }
    arm_.cycle_update(cycle_start_ns, clock_domain, arm_inputs, arm_outputs);

    if (has_gripper_) {
      for (std::size_t g = 0; g < kNumGripperJaws; ++g) {
        gripper_inputs[g] = master_->gripper_input(g);
        if (!fieldbus_ok) {
          gripper_inputs[g].online = false;
        }
      }
      gripper_.cycle_update(cycle_start_ns, clock_domain, gripper_inputs, gripper_outputs);
    }

    for (std::size_t j = 0; j < active_joints; ++j) {
      master_->drive_output(j) = arm_outputs[j];
    }
    // Keep any extra physical drives beyond active_joints safely disabled at actual encoder pos.
    for (std::size_t j = active_joints; j < bus_drives; ++j) {
      hal::DriveOutput safe_out{};
      safe_out.control_word = static_cast<uint16_t>(hal::Ds402Command::DisableVoltage);
      safe_out.target_pos_pulses = master_->drive_input(j).actual_pos_pulses;
      master_->drive_output(j) = safe_out;
    }
    if (has_gripper_) {
      for (std::size_t g = 0; g < kNumGripperJaws; ++g) {
        master_->gripper_output(g) = gripper_outputs[g];
      }
    }
    master_->io_output_bits() = shutting_down ? uint16_t{0} : arm_.io_16_output();
    master_->cycle_send();

    // 3. Publish immutable POD snapshots via lock-free SeqLocks.
    const uint64_t cycle_end_ns = monotonic_now_ns();
    SystemStatePod sys{};
    sys.header.seq = ++sys_seq;
    sys.header.stamp_ns = cycle_start_ns;
    sys.header.clock_domain = clock_domain;
    sys.header.valid = true;
    sys.sim_mode = use_sim_;
    sys.ethercat_operational = fieldbus_ok;
    const ErrorCode gripper_err = has_gripper_ ? gripper_.error_code() : ErrorCode::None;
    sys.error_code = (arm_.error_code() != ErrorCode::None) ? arm_.error_code() : gripper_err;
    sys.rt_cycle_time_us = (cycle_end_ns >= cycle_start_ns)
                               ? static_cast<double>(cycle_end_ns - cycle_start_ns) / 1000.0
                               : 0.0;
    sys.rt_max_jitter_us = max_jitter_us;
    sys.fieldbus = master_->fieldbus_status();

    bridge_->arm_state.write(arm_.feedback());
    if (has_gripper_) {
      bridge_->gripper_state.write(gripper_.feedback());
    }
    bridge_->ft_state.write(sensors_.ft_state());
    bridge_->ul_state.write(sensors_.ul_state());
    bridge_->sys_state.write(sys);

    ++cycle;
    cycle_count_.store(cycle, std::memory_order_release);

    if (max_cycles > 0 && cycle >= max_cycles) {
      break;
    }
    if (shutting_down) {
      ++shutdown_cycles;
      const bool drives_safe = !arm_.drive().any_op_enabled() &&
                               (!has_gripper_ || !gripper_.drive().any_op_enabled());
      if ((shutdown_cycles >= kMinShutdownDisableCycles && (drives_safe || !fieldbus_ok)) ||
          shutdown_cycles >= kMaxShutdownCycles) {
        break;
      }
    }

    next_wakeup_ns += cycle_period_ns;
    if (next_wakeup_ns < cycle_start_ns) {
      next_wakeup_ns = cycle_start_ns + cycle_period_ns;
    }
    sleep_until_monotonic_ns(next_wakeup_ns);
  }

  std::cout << "[INFO] RobotRuntime stopped after " << cycle
            << " cycles (arm_state=" << arm_state_name(arm_.state())
            << ", arm_err=" << error_code_name(arm_.error_code())
            << ", gripper_state=" << gripper::gripper_state_name(gripper_.state())
            << ", gripper_err=" << error_code_name(gripper_.error_code()) << ").\n";
}

}  // namespace rcs::runtime
