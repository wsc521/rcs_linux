#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>

#include "communication/comm_types.hpp"
#include "communication/rcs_server.hpp"
#include "core/types.hpp"
#include "hardware/ethercat_master.hpp"
#include "hardware/sim_master.hpp"
#include "modules/arm/arm_api.hpp"
#include "modules/arm/arm_controller.hpp"
#include "modules/gripper/gripper_api.hpp"
#include "modules/gripper/gripper_controller.hpp"
#include "modules/runtime/site_config.hpp"
#include "modules/sensor/sensor_hub.hpp"

namespace rcs::runtime {

// Context passed directly into an optional 1 kHz [RT] user callback.
// Callbacks MUST respect the RT safety contract: zero-alloc, zero-lock, zero-syscall, noexcept.
struct RtCycleContext {
  uint64_t cycle = 0;
  uint64_t now_ns = 0;
  double dt_s = 0.001;
  bool fieldbus_ok = false;
  arm::ArmController& arm;
  gripper::GripperController& gripper;
  const sensor::SensorHub& sensors;
};

using RtCycleCallback = void (*)(const RtCycleContext& ctx, void* user_ctx) noexcept;

// Shared 1 ms real-time robot runtime engine used by BOTH rcs_server (for upper-layer ZMQ
// clients) and standalone lower-layer C++ programs / examples.
class RobotRuntime {
 public:
  RobotRuntime() = default;
  ~RobotRuntime();

  RobotRuntime(const RobotRuntime&) = delete;
  RobotRuntime& operator=(const RobotRuntime&) = delete;

  // Initialize hardware/sim master, controllers, and optional ZMQ gateway from SiteRuntimeConfig.
  bool init(const SiteRuntimeConfig& config, std::string& err);

  // Register an optional zero-alloc 1 kHz [RT] callback executed every cycle after fieldbus
  // receive and before ArmController::cycle_update(). Must be called before start()/run_blocking().
  void set_rt_callback(RtCycleCallback callback, void* user_ctx = nullptr) noexcept;

  // Run the 1 ms RT loop synchronously on the calling thread until SIGINT/SIGTERM or max_cycles.
  // Ideal for rcs_server/main.cpp.
  int run_blocking();

  // Launch the 1 ms RT loop in a dedicated background RT thread for local C++ programs / examples.
  bool start();

  // Request graceful disable + brake-lock shutdown and join the background RT thread.
  void stop() noexcept;

  // Request stop from a signal handler or another thread (async-signal-safe).
  void request_stop() noexcept { stop_requested_.store(true, std::memory_order_relaxed); }

  // Wait until the RT loop has published at least one valid snapshot (and fieldbus is OP in hw mode).
  bool wait_until_ready(uint32_t timeout_ms = 5000) const;

  // Direct non-RT local C++ Arm and Gripper APIs (for local control when enable_server == false).
  arm::ArmApi& arm() { return *arm_api_; }
  const arm::ArmApi& arm() const { return *arm_api_; }
  gripper::GripperApi& gripper() { return *gripper_api_; }
  const gripper::GripperApi& gripper() const { return *gripper_api_; }

  // Lock-free state snapshot readers (safe from any thread at any time).
  SystemStatePod system_state() const noexcept;
  sensor::FtStatePod ft_state() const noexcept;
  sensor::UlStatePod ul_state() const noexcept;
  gripper::GripperStatePod gripper_state() const noexcept;

  const SiteRuntimeConfig& config() const noexcept { return config_; }
  uint64_t cycle_count() const noexcept { return cycle_count_.load(std::memory_order_acquire); }
  bool is_running() const noexcept { return running_.load(std::memory_order_acquire); }

  // Install SIGINT/SIGTERM handlers that cleanly stop the active RobotRuntime instance.
  static void install_signal_handlers(RobotRuntime* instance) noexcept;

 private:
  void rt_loop();

  SiteRuntimeConfig config_{};
  bool initialized_ = false;
  bool use_sim_ = true;
  bool has_gripper_ = false;

  std::unique_ptr<hal::EthercatMaster> master_;
  hal::SimMaster* sim_ptr_ = nullptr;
  arm::ArmController arm_;
  gripper::GripperController gripper_;
  sensor::SensorHub sensors_;
  std::unique_ptr<comm::RtCommBridge> bridge_;
  std::unique_ptr<comm::RcsServer> server_;
  std::unique_ptr<arm::ArmApi> arm_api_;
  std::unique_ptr<gripper::GripperApi> gripper_api_;

  RtCycleCallback rt_callback_ = nullptr;
  void* rt_user_ctx_ = nullptr;

  std::thread rt_thread_;
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> running_{false};
  std::atomic<uint64_t> cycle_count_{0};
};

}  // namespace rcs::runtime
