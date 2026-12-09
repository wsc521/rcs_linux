#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <span>
#include <thread>
#include <type_traits>
#include <vector>

#include "communication/comm_types.hpp"
#include "communication/gateway_core.hpp"
#include "communication/rcs_server.hpp"
#include "core/rt_clock.hpp"
#include "core/rt_thread.hpp"
#include "core/types.hpp"
#include "hardware/ethercat_profiles.hpp"
#include "hardware/igh_master.hpp"
#include "hardware/sim_master.hpp"
#include "modules/arm/arm_controller.hpp"
#include "modules/gripper/gripper_controller.hpp"
#include "modules/sensor/sensor_hub.hpp"

#if defined(RCS_ENABLE_COMM)
#include <string>
#include <unistd.h>
#include <zmq.h>

#include "arm.pb.h"
#include "common.pb.h"
#include "peripherals.pb.h"
#include "rpc.pb.h"
#endif

namespace {

int g_failures = 0;

#define EXPECT_TRUE(cond)                                                              \
  do {                                                                                 \
    if (!(cond)) {                                                                     \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " (" #cond ")\n";       \
      ++g_failures;                                                                    \
    }                                                                                  \
  } while (0)

#define EXPECT_EQ(a, b)                                                                \
  do {                                                                                 \
    if ((a) != (b)) {                                                                  \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " (" #a " != " #b ")\n";\
      ++g_failures;                                                                    \
    }                                                                                  \
  } while (0)

#define EXPECT_NEAR(a, b, tol)                                                         \
  do {                                                                                 \
    if (std::abs((a) - (b)) > (tol)) {                                                 \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " (|" << (a) << " - "   \
                << (b) << "| > " << (tol) << ")\n";                                    \
      ++g_failures;                                                                    \
    }                                                                                  \
  } while (0)

void test_pod_contracts() {
  static_assert(std::is_trivially_copyable_v<rcs::FieldbusStatusPod>);
  static_assert(std::is_trivially_copyable_v<rcs::SystemStatePod>);
  static_assert(std::is_trivially_copyable_v<rcs::hal::DriveInput>);
  static_assert(std::is_trivially_copyable_v<rcs::hal::DriveOutput>);
  static_assert(std::is_trivially_copyable_v<rcs::hal::IoRawPdo>);
  static_assert(std::is_trivially_copyable_v<rcs::arm::TrajectoryPointPod>);
  static_assert(std::is_trivially_copyable_v<rcs::arm::IndicatorOutputPod>);
  static_assert(std::is_trivially_copyable_v<rcs::gripper::GripperHwConfigPod>);
  static_assert(std::is_trivially_copyable_v<rcs::gripper::GripperCommandPod>);
  static_assert(std::is_trivially_copyable_v<rcs::gripper::GripperStatePod>);
  static_assert(std::is_trivially_copyable_v<rcs::comm::AckPod>);
  static_assert(std::is_trivially_copyable_v<rcs::comm::ArmConfigRequestPod>);
  static_assert(std::is_trivially_copyable_v<rcs::comm::TrajectoryChunkPod>);
  static_assert(std::is_trivially_copyable_v<rcs::comm::GripperConfigRequestPod>);
  EXPECT_TRUE(true);
}

void test_ethercat_profiles_and_igh_config() {
  namespace p = rcs::hal::profiles;
  // Verify PDO total bit sizes match RCS_LOW.tsproj slave ESI layouts
  EXPECT_EQ(p::pdo_total_bits(p::kPanasonicRxPdoEntries), 152U);  // 19 bytes
  EXPECT_EQ(p::pdo_total_bits(p::kPanasonicTxPdoEntries), 200U);  // 25 bytes
  EXPECT_EQ(p::pdo_total_bits(p::kZeroErrRxPdoEntries), 80U);     // 10 bytes
  EXPECT_EQ(p::pdo_total_bits(p::kZeroErrTxPdoEntries), 112U);    // 14 bytes
  EXPECT_EQ(p::pdo_total_bits(p::kKunWeiFtTxPdoEntries), 192U);   // 24 bytes (6 x DINT)
  EXPECT_EQ(p::pdo_total_bits(p::kEv0808TxPdoEntries), 128U);     // 16 bytes (8 x INT)
  EXPECT_EQ(p::pdo_total_bits(p::kEx1616TxPdoEntries), 16U);      // 2 bytes
  EXPECT_EQ(p::pdo_total_bits(p::kGr10TxPdoEntries), 16U);        // 2 bytes

  auto cfg = rcs::hal::make_default_tbm_igh_config();
  EXPECT_TRUE(rcs::hal::is_valid_igh_config(cfg, rcs::kDefaultNumJoints));
  EXPECT_EQ(cfg.arm_slaves[0].vendor_id, p::kVendorPanasonic);
  EXPECT_EQ(cfg.arm_slaves[0].product_code, p::kProductPanasonicMcdln35be);
  EXPECT_EQ(cfg.arm_slaves[1].product_code, p::kProductPanasonicMddln55be);
  EXPECT_EQ(cfg.arm_slaves[5].product_code, p::kProductPanasonicMbdln25be);
  EXPECT_EQ(cfg.gripper_slaves[0].vendor_id, p::kVendorZeroErr);
  EXPECT_EQ(cfg.gripper_slaves[0].product_code, p::kProductZeroErrDriver);
  EXPECT_EQ(cfg.ft_slave.vendor_id, p::kVendorKunWeiTech);
  EXPECT_EQ(cfg.ul_slave.vendor_id, p::kVendorEvIo);

  // Invalid configs rejected
  auto bad = cfg;
  bad.arm_slaves[2].vendor_id = 0;
  EXPECT_TRUE(!rcs::hal::is_valid_igh_config(bad, rcs::kDefaultNumJoints));
  bad = cfg;
  bad.cycle_time_ns = 0;
  EXPECT_TRUE(!rcs::hal::is_valid_igh_config(bad, rcs::kDefaultNumJoints));
  // Duplicate (alias, position) binding must be rejected
  bad = cfg;
  bad.gripper_slaves[0].alias = cfg.arm_slaves[0].alias;
  bad.gripper_slaves[0].position = cfg.arm_slaves[0].position;
  EXPECT_TRUE(!rcs::hal::is_valid_igh_config(bad, rcs::kDefaultNumJoints));
  EXPECT_TRUE(!rcs::hal::is_valid_igh_config(cfg, 0));
  EXPECT_TRUE(!rcs::hal::is_valid_igh_config(cfg, rcs::kMaxJoints + 1));

  rcs::hal::IghMaster igh(cfg);
  EXPECT_EQ(igh.num_gripper_drives(), rcs::kNumGripperJaws);
  EXPECT_TRUE(!igh.is_operational());
}

void test_rt_thread_setup_portable() {
  rcs::RtThreadConfig cfg{};
  cfg.sched_priority = 0;
  cfg.cpu_affinity = -1;
  cfg.lock_memory = false;
  cfg.prefault_stack_bytes = 8192;
  const auto res = rcs::configure_rt_thread(cfg);
#if !defined(__linux__)
  EXPECT_TRUE(!res.memory_locked);
  EXPECT_TRUE(!res.scheduler_set);
  EXPECT_TRUE(!res.affinity_set);
#else
  (void)res;
#endif
}

void test_gateway_core_end_to_end_with_rt_thread() {
  auto bridge = std::make_unique<rcs::comm::RtCommBridge>();
  rcs::comm::GatewayCore gw(*bridge, 200);

  const auto arm_params = rcs::arm::make_default_tbm_arm_parameters();
  const auto grip_cfg = rcs::gripper::make_default_gripper_config();

  rcs::hal::SimMaster sim;
  EXPECT_TRUE(sim.init(arm_params.num_joints));
  for (std::size_t j = 0; j < arm_params.num_joints; ++j) {
    sim.set_initial_position_pulses(j, arm_params.joints[j].si_to_pulses(0.0));
  }
  sim.set_gripper_position_pulses(0, grip_cfg.up_pulse_closed);
  sim.set_gripper_position_pulses(1, grip_cfg.down_pulse_closed);
  sim.set_gripper_cst_gain(8);

  rcs::arm::ArmController arm;
  EXPECT_TRUE(arm.init(arm_params));
  rcs::gripper::GripperController gripper;
  EXPECT_TRUE(gripper.init(grip_cfg));
  rcs::sensor::SensorHub sensors;

  std::atomic<bool> stop_rt{false};
  std::thread rt_thread([&]() {
    std::array<rcs::hal::DriveInput, rcs::kMaxJoints> arm_in{};
    std::array<rcs::hal::DriveOutput, rcs::kMaxJoints> arm_out{};
    std::array<rcs::hal::DriveInput, rcs::kNumGripperJaws> grip_in{};
    std::array<rcs::hal::DriveOutput, rcs::kNumGripperJaws> grip_out{};
    uint64_t sys_seq = 0;

    while (!stop_rt.load(std::memory_order_acquire)) {
      const uint64_t now = rcs::monotonic_now_ns();
      uint64_t hb = 0;
      if (bridge->heartbeat_queue.drain_to_latest(hb)) {
        arm.feed_heartbeat(now);
      }

      rcs::comm::ArmConfigRequestPod acfg{};
      while (bridge->arm_config_queue.try_pop(acfg)) {
        const auto err = arm.apply_config(acfg.params);
        (void)bridge->arm_ack_queue.try_push(
            rcs::comm::AckPod{acfg.request_id, err == rcs::ErrorCode::None, err});
      }

      rcs::comm::TrajectoryChunkPod chunk{};
      while (bridge->arm_traj_chunk_queue.try_pop(chunk)) {
        const std::span<const rcs::arm::TrajectoryPointPod> pts(chunk.points.data(),
                                                                chunk.point_count);
        rcs::ErrorCode err = rcs::ErrorCode::None;
        if (chunk.is_ring_buffer) {
          if (chunk.clear_tail) {
            arm.clear_ring_buffer_tail(chunk.clear_tail_keep_points);
          }
          if (!pts.empty()) {
            err = arm.append_ring_buffer(pts, now);
          }
        } else {
          if (chunk.begin_offline_upload) {
            err = arm.begin_buffer_upload(static_cast<std::size_t>(chunk.total_points));
          }
          if (err == rcs::ErrorCode::None) {
            err = arm.append_buffer_chunk(static_cast<std::size_t>(chunk.start_index), pts);
          }
        }
        (void)bridge->arm_ack_queue.try_push(
            rcs::comm::AckPod{chunk.request_id, err == rcs::ErrorCode::None, err});
      }

      rcs::arm::ArmStreamTargetPod st{};
      if (bridge->arm_stream_queue.drain_to_latest(st)) {
        (void)arm.apply_stream_target(st, now);
      }

      rcs::arm::ArmCommandPod cmd{};
      while (bridge->arm_cmd_queue.try_pop(cmd)) {
        const auto err = arm.apply_command(cmd, now);
        (void)bridge->arm_ack_queue.try_push(
            rcs::comm::AckPod{cmd.request_id, err == rcs::ErrorCode::None, err});
      }

      rcs::comm::GripperConfigRequestPod gcfg{};
      while (bridge->gripper_config_queue.try_pop(gcfg)) {
        const auto err = gripper.apply_config(gcfg.config);
        (void)bridge->gripper_ack_queue.try_push(
            rcs::comm::AckPod{gcfg.request_id, err == rcs::ErrorCode::None, err});
      }

      rcs::gripper::GripperCommandPod gcmd{};
      while (bridge->gripper_cmd_queue.try_pop(gcmd)) {
        const auto err = gripper.apply_command(gcmd);
        (void)bridge->gripper_ack_queue.try_push(
            rcs::comm::AckPod{gcmd.request_id, err == rcs::ErrorCode::None, err});
      }

      (void)sim.cycle_receive();
      for (std::size_t j = 0; j < arm_params.num_joints; ++j) {
        arm_in[j] = sim.drive_input(j);
      }
      for (std::size_t g = 0; g < rcs::kNumGripperJaws; ++g) {
        grip_in[g] = sim.gripper_input(g);
      }
      arm.cycle_update(now, rcs::ClockDomain::Sim, arm_in, arm_out);
      gripper.cycle_update(now, rcs::ClockDomain::Sim, grip_in, grip_out);
      sensors.update(now, rcs::ClockDomain::Sim, sim.ft_raw(), sim.ul_raw());
      for (std::size_t j = 0; j < arm_params.num_joints; ++j) {
        sim.drive_output(j) = arm_out[j];
      }
      for (std::size_t g = 0; g < rcs::kNumGripperJaws; ++g) {
        sim.gripper_output(g) = grip_out[g];
      }
      sim.io_output_bits() = arm.io_16_output();
      sim.cycle_send();

      rcs::SystemStatePod sys{};
      sys.header.seq = ++sys_seq;
      sys.header.stamp_ns = now;
      sys.header.clock_domain = rcs::ClockDomain::Sim;
      sys.header.valid = true;
      sys.sim_mode = true;
      sys.ethercat_operational = true;

      bridge->arm_state.write(arm.feedback());
      bridge->gripper_state.write(gripper.feedback());
      bridge->ft_state.write(sensors.ft_state());
      bridge->ul_state.write(sensors.ul_state());
      bridge->sys_state.write(sys);

      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  });

  uint64_t req_id = 1;
  // 1. Command without lease must fail with LeaseRejected
  rcs::arm::ArmCommandPod en_arm{};
  en_arm.request_id = req_id++;
  en_arm.action = rcs::arm::ArmAction::Enable;
  auto ack = gw.handle_arm_command("no-lease", en_arm, rcs::monotonic_now_ns());
  EXPECT_TRUE(!ack.ok);
  EXPECT_EQ(ack.error_code, rcs::ErrorCode::LeaseRejected);

  // 2. Acquire lease and send heartbeat
  const uint64_t lease_t0 = rcs::monotonic_now_ns();
  auto lease_ack = gw.handle_lease_request(req_id++, "orchestrator", 5000, false, lease_t0);
  EXPECT_TRUE(lease_ack.ok);
  const std::string sid = lease_ack.session_id;
  EXPECT_EQ(gw.lease().active_session_id_at(lease_t0 + 1'000'000ULL), sid);
  EXPECT_TRUE(gw.lease().active_session_id_at(lease_t0 + 6'000'000'000ULL).empty());

  auto hb_ack = gw.handle_heartbeat(req_id++, sid, rcs::monotonic_now_ns());
  EXPECT_TRUE(hb_ack.ok);

  // 3. Upload multi-batch (>64 points) offline trajectory chunk via GatewayCore
  std::vector<rcs::arm::TrajectoryPointPod> big_traj(100);
  for (std::size_t i = 0; i < 100; ++i) {
    big_traj[i].joint_pos_si[0] = 0.005 * static_cast<double>(i + 1) / 100.0;
  }
  auto chunk_ack = gw.handle_trajectory_chunk(sid, req_id++, 0, 100, false, false, 0, big_traj,
                                              rcs::monotonic_now_ns());
  EXPECT_TRUE(chunk_ack.ok);

  // 4. Enable arm & gripper through GatewayCore RPC
  en_arm.request_id = req_id++;
  ack = gw.handle_arm_command(sid, en_arm, rcs::monotonic_now_ns());
  EXPECT_TRUE(ack.ok);

  rcs::gripper::GripperCommandPod en_grip{};
  en_grip.request_id = req_id++;
  en_grip.action = rcs::gripper::GripperAction::Enable;
  ack = gw.handle_gripper_command(sid, en_grip, rcs::monotonic_now_ns());
  EXPECT_TRUE(ack.ok);

  std::this_thread::sleep_for(std::chrono::milliseconds(30));

  // Verify SeqLock snapshots reflect Idle enabled states
  rcs::arm::ArmFeedbackPod arm_snap{};
  rcs::gripper::GripperStatePod grip_snap{};
  rcs::sensor::FtStatePod ft_snap{};
  rcs::sensor::UlStatePod ul_snap{};
  rcs::SystemStatePod sys_snap{};
  EXPECT_TRUE(gw.poll_arm_state(arm_snap));
  EXPECT_EQ(arm_snap.state, rcs::ArmState::Idle);
  EXPECT_TRUE(gw.poll_gripper_state(grip_snap));
  EXPECT_EQ(grip_snap.state, rcs::gripper::GripperState::Idle);
  EXPECT_TRUE(gw.poll_ft_state(ft_snap));
  EXPECT_TRUE(gw.poll_ul_state(ul_snap));
  EXPECT_TRUE(gw.poll_sys_state(sys_snap));

  // 5. Execute offline Buffer move via GatewayCore
  rcs::arm::ArmCommandPod buf_cmd{};
  buf_cmd.request_id = req_id++;
  buf_cmd.action = rcs::arm::ArmAction::Move;
  buf_cmd.mode = rcs::MotionMode::Buffer;
  ack = gw.handle_arm_command(sid, buf_cmd, rcs::monotonic_now_ns());
  EXPECT_TRUE(ack.ok);

  // Open gripper via GatewayCore
  rcs::gripper::GripperCommandPod open_grip{};
  open_grip.request_id = req_id++;
  open_grip.action = rcs::gripper::GripperAction::Open;
  ack = gw.handle_gripper_command(sid, open_grip, rcs::monotonic_now_ns());
  EXPECT_TRUE(ack.ok);

  // Keep heartbeat alive while Buffer move & Gripper open finish
  for (int i = 0; i < 6; ++i) {
    (void)gw.handle_heartbeat(req_id++, sid, rcs::monotonic_now_ns());
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
  }

  EXPECT_TRUE(gw.poll_arm_state(arm_snap));
  EXPECT_EQ(arm_snap.state, rcs::ArmState::Idle);
  EXPECT_NEAR(arm_snap.actual_pos_si[0], 0.005, 2e-4);

  EXPECT_TRUE(gw.poll_gripper_state(grip_snap));
  EXPECT_EQ(grip_snap.state, rcs::gripper::GripperState::Idle);
  EXPECT_TRUE(grip_snap.fully_open);

  // 6. Stop RT thread and verify GatewayCore returns CommTimeout cleanly instead of hanging
  stop_rt.store(true, std::memory_order_release);
  rt_thread.join();

  rcs::comm::GatewayCore short_gw(*bridge, 10);
  auto l2 = short_gw.handle_lease_request(req_id++, "timeout_tester", 5000, true,
                                          rcs::monotonic_now_ns());
  EXPECT_TRUE(l2.ok);
  en_arm.request_id = req_id++;
  auto timeout_ack = short_gw.handle_arm_command(l2.session_id, en_arm, rcs::monotonic_now_ns());
  EXPECT_TRUE(!timeout_ack.ok);
  EXPECT_EQ(timeout_ack.error_code, rcs::ErrorCode::CommTimeout);

  // Verify RcsServer non-COMM build cleanly returns false on start()
#if !defined(RCS_ENABLE_COMM)
  rcs::comm::RcsServer srv(rcs::comm::EndpointConfig{}, *bridge);
  EXPECT_TRUE(!srv.start());
  EXPECT_TRUE(!srv.is_running());
#endif
}

#if defined(RCS_ENABLE_COMM)
void test_rcs_server_zmq_protobuf_roundtrip() {
  auto bridge = std::make_unique<rcs::comm::RtCommBridge>();
  const auto pid_str = std::to_string(static_cast<long>(getpid()));

  rcs::comm::EndpointConfig ep{};
  ep.rpc_endpoint = "ipc:///tmp/rcs_test_rpc_" + pid_str + ".sock";
  ep.pub_endpoint = "ipc:///tmp/rcs_test_pub_" + pid_str + ".sock";
  ep.stream_endpoint = "ipc:///tmp/rcs_test_stream_" + pid_str + ".sock";

  rcs::arm::ArmParameters base_arm = rcs::arm::make_default_tbm_arm_parameters();
  base_arm.max_following_error_pulses = 123456.0;
  base_arm.enable_timeout_cycles = 3456;
  rcs::comm::RcsServer srv(ep, *bridge, base_arm);
  EXPECT_TRUE(srv.start());
  EXPECT_TRUE(srv.is_running());

  std::atomic<bool> stop_rt{false};
  std::atomic<bool> saw_stream_target{false};
  std::atomic<bool> saw_preserved_arm_cfg{false};
  std::thread rt_thread([&]() {
    uint64_t seq = 1;
    while (!stop_rt.load(std::memory_order_acquire)) {
      const uint64_t now_ns = rcs::monotonic_now_ns();
      rcs::comm::ArmConfigRequestPod arm_cfg{};
      while (bridge->arm_config_queue.try_pop(arm_cfg)) {
        if (arm_cfg.params.num_joints == 2U &&
            std::abs(arm_cfg.params.max_following_error_pulses - 123456.0) < 1e-6 &&
            arm_cfg.params.enable_timeout_cycles == 3456U) {
          saw_preserved_arm_cfg.store(true, std::memory_order_release);
        }
        rcs::comm::AckPod ack{};
        ack.request_id = arm_cfg.request_id;
        ack.ok = true;
        ack.error_code = rcs::ErrorCode::None;
        (void)bridge->arm_ack_queue.try_push(ack);
      }
      rcs::arm::ArmCommandPod arm_cmd{};
      while (bridge->arm_cmd_queue.try_pop(arm_cmd)) {
        rcs::comm::AckPod ack{};
        ack.request_id = arm_cmd.request_id;
        ack.ok = true;
        ack.error_code = rcs::ErrorCode::None;
        (void)bridge->arm_ack_queue.try_push(ack);
      }

      rcs::comm::GripperConfigRequestPod grip_cfg{};
      while (bridge->gripper_config_queue.try_pop(grip_cfg)) {
        rcs::comm::AckPod ack{};
        ack.request_id = grip_cfg.request_id;
        ack.ok = grip_cfg.config.is_valid();
        ack.error_code = ack.ok ? rcs::ErrorCode::None : rcs::ErrorCode::InvalidCmd;
        (void)bridge->gripper_ack_queue.try_push(ack);
      }

      rcs::arm::ArmStreamTargetPod st{};
      while (bridge->arm_stream_queue.try_pop(st)) {
        if (st.target_count == 7U && std::abs(st.target_pos_si[0] - 0.123) < 1e-9) {
          saw_stream_target.store(true, std::memory_order_release);
        }
      }

      rcs::arm::ArmFeedbackPod arm_fb{};
      arm_fb.header.seq = seq;
      arm_fb.header.stamp_ns = now_ns;
      arm_fb.header.clock_domain = rcs::ClockDomain::Sim;
      arm_fb.header.valid = true;
      arm_fb.num_joints = 7;
      arm_fb.state = rcs::ArmState::Idle;
      arm_fb.enabled = true;
      arm_fb.actual_pos_si[0] = 0.042;
      bridge->arm_state.write(arm_fb);

      rcs::SystemStatePod sys{};
      sys.header.seq = seq++;
      sys.header.stamp_ns = now_ns;
      sys.header.clock_domain = rcs::ClockDomain::Sim;
      sys.header.valid = true;
      sys.sim_mode = true;
      sys.ethercat_operational = true;
      bridge->sys_state.write(sys);

      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  });

  void* ctx = zmq_ctx_new();
  EXPECT_TRUE(ctx != nullptr);
  void* dealer = zmq_socket(ctx, ZMQ_DEALER);
  void* sub = zmq_socket(ctx, ZMQ_SUB);
  void* push = zmq_socket(ctx, ZMQ_PUSH);
  EXPECT_TRUE(dealer != nullptr && sub != nullptr && push != nullptr);

  const int rcv_to_ms = 1000;
  const int linger_ms = 0;
  zmq_setsockopt(dealer, ZMQ_RCVTIMEO, &rcv_to_ms, sizeof(rcv_to_ms));
  zmq_setsockopt(dealer, ZMQ_LINGER, &linger_ms, sizeof(linger_ms));
  zmq_setsockopt(sub, ZMQ_RCVTIMEO, &rcv_to_ms, sizeof(rcv_to_ms));
  zmq_setsockopt(sub, ZMQ_LINGER, &linger_ms, sizeof(linger_ms));
  zmq_setsockopt(push, ZMQ_LINGER, &linger_ms, sizeof(linger_ms));
  zmq_setsockopt(sub, ZMQ_SUBSCRIBE, "state/arm", 9);

  EXPECT_EQ(zmq_connect(dealer, ep.rpc_endpoint.c_str()), 0);
  EXPECT_EQ(zmq_connect(sub, ep.pub_endpoint.c_str()), 0);
  EXPECT_EQ(zmq_connect(push, ep.stream_endpoint.c_str()), 0);

  auto send_rpc = [&](const rcs::v1::RpcRequest& req, rcs::v1::Ack& out_ack) -> bool {
    std::string wire;
    if (!req.SerializeToString(&wire)) {
      return false;
    }
    if (zmq_send(dealer, wire.data(), wire.size(), 0) < 0) {
      return false;
    }
    zmq_msg_t reply;
    zmq_msg_init(&reply);
    const int n = zmq_msg_recv(&reply, dealer, 0);
    if (n < 0) {
      zmq_msg_close(&reply);
      return false;
    }
    const bool ok = out_ack.ParseFromArray(zmq_msg_data(&reply), n);
    zmq_msg_close(&reply);
    return ok;
  };

  // 1. Acquire lease over ZMQ DEALER <-> ROUTER
  rcs::v1::RpcRequest lease_req;
  lease_req.mutable_lease_request()->set_request_id(101);
  lease_req.mutable_lease_request()->set_client_id("zmq_test_client");
  lease_req.mutable_lease_request()->set_ttl_ms(5000);
  rcs::v1::Ack ack;
  EXPECT_TRUE(send_rpc(lease_req, ack));
  EXPECT_TRUE(ack.ok());
  EXPECT_EQ(ack.request_id(), 101ULL);
  const std::string sid = ack.session_id();
  EXPECT_TRUE(!sid.empty());

  // 2. Send ArmCommand Enable over ZMQ RPC
  rcs::v1::RpcRequest arm_req;
  arm_req.mutable_arm_command()->set_request_id(102);
  arm_req.mutable_arm_command()->set_session_id(sid);
  arm_req.mutable_arm_command()->set_action(rcs::v1::ARM_COMMAND_ACTION_ENABLE);
  arm_req.mutable_arm_command()->set_motion_mode(rcs::v1::MOTION_MODE_SEQUENTIAL);
  ack.Clear();
  EXPECT_TRUE(send_rpc(arm_req, ack));
  EXPECT_TRUE(ack.ok());
  EXPECT_EQ(ack.request_id(), 102ULL);

  // 3. Push ArmStreamTarget over ZMQ PUSH -> PULL
  rcs::v1::ArmStreamTarget stream_pb;
  stream_pb.set_session_id(sid);
  stream_pb.mutable_header()->set_seq(7);
  stream_pb.mutable_header()->set_stamp_ns(rcs::monotonic_now_ns());
  for (int i = 0; i < 7; ++i) {
    stream_pb.add_target_pos_si(i == 0 ? 0.123 : 0.0);
  }
  std::string stream_wire;
  EXPECT_TRUE(stream_pb.SerializeToString(&stream_wire));
  EXPECT_TRUE(zmq_send(push, stream_wire.data(), stream_wire.size(), 0) >= 0);

  for (int attempt = 0; attempt < 50 && !saw_stream_target.load(std::memory_order_acquire);
       ++attempt) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_TRUE(saw_stream_target.load(std::memory_order_acquire));

  // 4. Receive multipart ["state/arm", ArmStateMsg] over ZMQ PUB -> SUB
  bool got_arm_pub = false;
  for (int attempt = 0; attempt < 20 && !got_arm_pub; ++attempt) {
    zmq_msg_t topic_msg;
    zmq_msg_init(&topic_msg);
    const int tn = zmq_msg_recv(&topic_msg, sub, 0);
    if (tn < 0) {
      zmq_msg_close(&topic_msg);
      continue;
    }
    const std::string topic(static_cast<const char*>(zmq_msg_data(&topic_msg)),
                            static_cast<std::size_t>(tn));
    const int more = zmq_msg_more(&topic_msg);
    zmq_msg_close(&topic_msg);
    if (more == 0) {
      continue;
    }
    zmq_msg_t body_msg;
    zmq_msg_init(&body_msg);
    const int bn = zmq_msg_recv(&body_msg, sub, 0);
    if (bn >= 0 && topic == "state/arm") {
      rcs::v1::ArmStateMsg arm_pb;
      if (arm_pb.ParseFromArray(zmq_msg_data(&body_msg), bn) && arm_pb.actual_pos_si_size() == 7) {
        EXPECT_EQ(arm_pb.state(), rcs::v1::ARM_STATE_IDLE);
        EXPECT_NEAR(arm_pb.actual_pos_si(0), 0.042, 1e-9);
        got_arm_pub = true;
      }
    }
    zmq_msg_close(&body_msg);
  }
  EXPECT_TRUE(got_arm_pub);

  // 5. Verify GripperConfig RPC signed torque polarity validation (same-sign rejected, opposite-sign allowed)
  rcs::v1::RpcRequest bad_gcfg_req;
  bad_gcfg_req.mutable_gripper_config()->set_request_id(103);
  bad_gcfg_req.mutable_gripper_config()->set_session_id(sid);
  bad_gcfg_req.mutable_gripper_config()->set_up_pulse_closed(0);
  bad_gcfg_req.mutable_gripper_config()->set_up_pulse_open(-1000);
  bad_gcfg_req.mutable_gripper_config()->set_down_pulse_closed(0);
  bad_gcfg_req.mutable_gripper_config()->set_down_pulse_open(-1000);
  bad_gcfg_req.mutable_gripper_config()->set_percent_min(5);
  bad_gcfg_req.mutable_gripper_config()->set_percent_max(90);
  bad_gcfg_req.mutable_gripper_config()->set_torque_open_permil(1000);
  bad_gcfg_req.mutable_gripper_config()->set_torque_close_permil(1000);
  ack.Clear();
  EXPECT_TRUE(send_rpc(bad_gcfg_req, ack));
  EXPECT_TRUE(!ack.ok());
  EXPECT_EQ(ack.error_code(), rcs::v1::ERROR_CODE_INVALID_CMD);

  rcs::v1::RpcRequest rev_gcfg_req;
  rev_gcfg_req.mutable_gripper_config()->set_request_id(104);
  rev_gcfg_req.mutable_gripper_config()->set_session_id(sid);
  rev_gcfg_req.mutable_gripper_config()->set_up_pulse_closed(0);
  rev_gcfg_req.mutable_gripper_config()->set_up_pulse_open(-1000);
  rev_gcfg_req.mutable_gripper_config()->set_down_pulse_closed(0);
  rev_gcfg_req.mutable_gripper_config()->set_down_pulse_open(-1000);
  rev_gcfg_req.mutable_gripper_config()->set_percent_min(5);
  rev_gcfg_req.mutable_gripper_config()->set_percent_max(90);
  rev_gcfg_req.mutable_gripper_config()->set_torque_open_permil(-1000);
  rev_gcfg_req.mutable_gripper_config()->set_torque_close_permil(1000);
  ack.Clear();
  EXPECT_TRUE(send_rpc(rev_gcfg_req, ack));
  EXPECT_TRUE(ack.ok());
  EXPECT_EQ(ack.request_id(), 104ULL);

  // Verify dynamic 2-axis ArmConfig preserves base YAML safety limits (max_following_error, timeout)
  rcs::v1::RpcRequest acfg_req;
  auto* ac = acfg_req.mutable_arm_config();
  ac->set_request_id(105);
  ac->set_session_id(sid);
  ac->set_num_joints(2);
  ac->set_cycle_time_s(0.001);
  auto* j0 = ac->add_joints();
  j0->set_name("P1");
  j0->set_joint_type(rcs::v1::JOINT_TYPE_PRISMATIC);
  j0->set_gear_ratio(5.0);
  j0->set_screw_lead_m(0.01);
  j0->set_zero_offset_pulses(354372.0);
  j0->set_limit_min_si(0.0);
  j0->set_limit_max_si(2.0);
  j0->set_max_vel_si_s(0.1);
  j0->set_max_acc_si_s2(0.2);
  j0->set_max_dec_si_s2(0.2);
  j0->set_direction(-1);
  j0->set_max_output_effort_si(6000.0);
  j0->set_encoder_ppr(8388608.0);
  j0->set_electronic_gear_ratio(10.0);
  auto* j1 = ac->add_joints();
  j1->set_name("J1");
  j1->set_joint_type(rcs::v1::JOINT_TYPE_REVOLUTE);
  j1->set_gear_ratio(3561.0);
  j1->set_screw_lead_m(0.0);
  j1->set_zero_offset_pulses(-17952435.0);
  j1->set_limit_min_si(-0.35);
  j1->set_limit_max_si(0.35);
  j1->set_max_vel_si_s(0.08);
  j1->set_max_acc_si_s2(0.16);
  j1->set_max_dec_si_s2(0.16);
  j1->set_direction(-1);
  j1->set_max_output_effort_si(6000.0);
  j1->set_encoder_ppr(8388608.0);
  j1->set_electronic_gear_ratio(10.0);
  ack.Clear();
  EXPECT_TRUE(send_rpc(acfg_req, ack));
  EXPECT_TRUE(ack.ok());
  EXPECT_EQ(ack.request_id(), 105ULL);
  EXPECT_TRUE(saw_preserved_arm_cfg.load(std::memory_order_acquire));

  zmq_close(push);
  zmq_close(sub);
  zmq_close(dealer);
  zmq_ctx_term(ctx);

  stop_rt.store(true, std::memory_order_release);
  rt_thread.join();
  srv.stop();
  EXPECT_TRUE(!srv.is_running());
}
#endif

}  // namespace

int main() {
  test_pod_contracts();
  test_ethercat_profiles_and_igh_config();
  test_rt_thread_setup_portable();
  test_gateway_core_end_to_end_with_rt_thread();
#if defined(RCS_ENABLE_COMM)
  test_rcs_server_zmq_protobuf_roundtrip();
#endif

  if (g_failures > 0) {
    std::cerr << "test_comm_and_hal FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_comm_and_hal PASSED.\n";
  return 0;
}
