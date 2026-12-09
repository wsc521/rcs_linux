#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <numbers>
#include <type_traits>

#include "communication/comm_types.hpp"
#include "core/types.hpp"
#include "hardware/ds402.hpp"
#include "hardware/igh_master.hpp"
#include "hardware/sim_master.hpp"
#include "modules/arm/arm_controller.hpp"
#include "modules/arm/joint_config.hpp"
#include "modules/cutter_magazine/cutter_magazine_module.hpp"
#include "modules/door/door_module.hpp"
#include "modules/gripper/gripper_module.hpp"
#include "modules/io/io_module.hpp"
#include "modules/sensor/sensor_hub.hpp"
#include "modules/slideway/slideway_module.hpp"
#include "modules/turntable/turntable_module.hpp"
#include "modules/wrench/wrench_module.hpp"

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

struct SimHarness {
  rcs::arm::ArmController arm;
  uint64_t now_ns = 1'000'000'000ULL;
  rcs::hal::SimMaster master;
  rcs::arm::ArmParameters params = rcs::arm::make_default_tbm_arm_parameters();

  bool init(rcs::WatchdogConfig wd = {}) {
    if (!master.init(params.num_joints)) {
      return false;
    }
    for (std::size_t i = 0; i < params.num_joints; ++i) {
      master.set_initial_position_pulses(i, params.joints[i].si_to_pulses(0.0));
    }
    return arm.init(params, wd);
  }

  void step_cycles(uint32_t count) {
    std::array<rcs::hal::DriveInput, rcs::kMaxJoints> in{};
    std::array<rcs::hal::DriveOutput, rcs::kMaxJoints> out{};
    for (uint32_t c = 0; c < count; ++c) {
      now_ns += 1'000'000ULL;
      (void)master.cycle_receive();
      for (std::size_t i = 0; i < params.num_joints; ++i) {
        in[i] = master.drive_input(i);
      }
      arm.cycle_update(now_ns, rcs::ClockDomain::Sim, in, out);
      for (std::size_t i = 0; i < params.num_joints; ++i) {
        master.drive_output(i) = out[i];
      }
      master.cycle_send();
    }
  }
};

void test_joint_si_pulse_conversion() {
  const auto params = rcs::arm::make_default_tbm_arm_parameters();

  // P1 prismatic: 0.5 m round-trip
  const int32_t p1_pulses = params.joints[0].si_to_pulses(0.5);
  EXPECT_NEAR(params.joints[0].pulses_to_si(p1_pulses), 0.5, 1e-6);

  // J1 revolute: +0.25 rad round-trip with negative direction
  const int32_t j1_pulses = params.joints[1].si_to_pulses(0.25);
  EXPECT_NEAR(params.joints[1].pulses_to_si(j1_pulses), 0.25, 1e-6);

  // NaN input safely maps to zero offset instead of UB
  const int32_t nan_pulses =
      params.joints[1].si_to_pulses(std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(nan_pulses, static_cast<int32_t>(params.joints[1].zero_offset_pulses));

  // Huge finite input clamps cleanly to INT32 bounds without llround overflow UB
  EXPECT_EQ(params.joints[0].si_to_pulses(-1e20), std::numeric_limits<int32_t>::max());
  EXPECT_EQ(params.joints[0].si_to_pulses(1e20), std::numeric_limits<int32_t>::min());

  // Non-finite zero_offset safely falls back to 0
  auto bad_jp = params.joints[1];
  bad_jp.zero_offset_pulses = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(bad_jp.si_to_pulses(0.1), 0);
  EXPECT_TRUE(!bad_jp.is_valid());
}

void test_arm_enable_move_pause_stop() {
  SimHarness h;
  EXPECT_TRUE(h.init());
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Disabled);

  // Reject move while disabled
  rcs::arm::ArmCommandPod move_cmd{};
  move_cmd.action = rcs::arm::ArmAction::Move;
  move_cmd.target_pos_si[0] = 0.05;  // 5 cm on P1
  move_cmd.vel_scale_ratio = 0.5;
  EXPECT_EQ(h.arm.apply_command(move_cmd, h.now_ns), rcs::ErrorCode::NotEnabled);

  // Enable and wait for CiA 402 transition
  rcs::arm::ArmCommandPod en_cmd{};
  en_cmd.action = rcs::arm::ArmAction::Enable;
  EXPECT_EQ(h.arm.apply_command(en_cmd, h.now_ns), rcs::ErrorCode::None);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::EnableWait);

  h.step_cycles(5);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Idle);
  EXPECT_TRUE(h.arm.feedback().enabled);

  // Reject NaN and soft-limit violations
  rcs::arm::ArmCommandPod bad_nan = move_cmd;
  bad_nan.target_pos_si[1] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(h.arm.apply_command(bad_nan, h.now_ns), rcs::ErrorCode::NonFiniteInput);

  rcs::arm::ArmCommandPod bad_limit = move_cmd;
  bad_limit.target_pos_si[0] = 5.0;  // Exceeds 2.0 m limit
  EXPECT_EQ(h.arm.apply_command(bad_limit, h.now_ns), rcs::ErrorCode::LimitExceeded);

  // Execute valid sequential move on P1 (0.0 -> 0.01 m) and J1 (0.0 -> 0.02 rad)
  move_cmd.target_pos_si[0] = 0.01;
  move_cmd.target_pos_si[1] = 0.02;
  move_cmd.vel_scale_ratio = 0.5;
  EXPECT_EQ(h.arm.apply_command(move_cmd, h.now_ns), rcs::ErrorCode::None);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Moving);

  // Step halfway and pause
  h.step_cycles(100);
  rcs::arm::ArmCommandPod pause_cmd{};
  pause_cmd.action = rcs::arm::ArmAction::Pause;
  EXPECT_EQ(h.arm.apply_command(pause_cmd, h.now_ns), rcs::ErrorCode::None);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Paused);

  // Resume to Idle and finish move (keep heartbeat alive)
  rcs::arm::ArmCommandPod resume_cmd{};
  resume_cmd.action = rcs::arm::ArmAction::Resume;
  EXPECT_EQ(h.arm.apply_command(resume_cmd, h.now_ns), rcs::ErrorCode::None);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Idle);

  EXPECT_EQ(h.arm.apply_command(move_cmd, h.now_ns), rcs::ErrorCode::None);
  for (int batch = 0; batch < 10 && h.arm.state() == rcs::ArmState::Moving; ++batch) {
    h.arm.feed_heartbeat(h.now_ns);
    h.step_cycles(200);
  }
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Idle);
  EXPECT_NEAR(h.arm.feedback().actual_pos_si[0], 0.01, 5e-4);
  EXPECT_NEAR(h.arm.feedback().actual_pos_si[1], 0.02, 5e-4);
}

void test_stream_and_heartbeat_watchdog() {
  SimHarness h;
  rcs::WatchdogConfig wd{};
  wd.stream_timeout_ns = 20'000'000ULL;
  wd.heartbeat_timeout_ns = 100'000'000ULL;
  EXPECT_TRUE(h.init(wd));

  rcs::arm::ArmCommandPod en_cmd{};
  en_cmd.action = rcs::arm::ArmAction::Enable;
  EXPECT_EQ(h.arm.apply_command(en_cmd, h.now_ns), rcs::ErrorCode::None);
  h.step_cycles(5);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Idle);

  // Stream a target, then stop streaming for 25 ms -> must pause with WatchdogTimeout
  rcs::arm::ArmStreamTargetPod st{};
  st.target_pos_si[0] = 0.05;
  EXPECT_EQ(h.arm.apply_stream_target(st, h.now_ns), rcs::ErrorCode::None);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Moving);

  h.step_cycles(25);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Paused);
  EXPECT_EQ(h.arm.error_code(), rcs::ErrorCode::WatchdogTimeout);
  EXPECT_TRUE(h.arm.feedback().stream_starving);

  // Stop feeding heartbeat for 110 ms -> must fault to Error and engage brakes
  h.step_cycles(110);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Error);
  EXPECT_EQ(h.arm.error_code(), rcs::ErrorCode::WatchdogTimeout);
  EXPECT_TRUE(!h.arm.brake_release());
}

void test_drive_fault_and_reset() {
  SimHarness h;
  EXPECT_TRUE(h.init());

  rcs::arm::ArmCommandPod en_cmd{};
  en_cmd.action = rcs::arm::ArmAction::Enable;
  EXPECT_EQ(h.arm.apply_command(en_cmd, h.now_ns), rcs::ErrorCode::None);
  h.step_cycles(5);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Idle);

  // Inject fault on drive 2
  h.master.inject_drive_fault(2);
  h.step_cycles(2);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Error);
  EXPECT_EQ(h.arm.error_code(), rcs::ErrorCode::MotorFault);

  // Reset fault and verify clean recovery to Disabled
  rcs::arm::ArmCommandPod rst_cmd{};
  rst_cmd.action = rcs::arm::ArmAction::ResetFault;
  EXPECT_EQ(h.arm.apply_command(rst_cmd, h.now_ns), rcs::ErrorCode::None);
  h.step_cycles(4);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Disabled);
  EXPECT_EQ(h.arm.error_code(), rcs::ErrorCode::None);
}

void test_following_error_all_axes_quick_stop() {
  auto params = rcs::arm::make_default_tbm_arm_parameters();
  params.max_following_error_pulses = 100.0;

  rcs::hal::SimMaster master;
  EXPECT_TRUE(master.init(params.num_joints));
  for (std::size_t i = 0; i < params.num_joints; ++i) {
    master.set_initial_position_pulses(i, params.joints[i].si_to_pulses(0.0));
  }

  rcs::arm::ArmController arm;
  EXPECT_TRUE(arm.init(params));

  uint64_t now_ns = 1'000'000'000ULL;
  rcs::arm::ArmCommandPod en_cmd{};
  en_cmd.action = rcs::arm::ArmAction::Enable;
  EXPECT_EQ(arm.apply_command(en_cmd, now_ns), rcs::ErrorCode::None);

  std::array<rcs::hal::DriveInput, rcs::kMaxJoints> in{};
  std::array<rcs::hal::DriveOutput, rcs::kMaxJoints> out{};
  for (int c = 0; c < 5; ++c) {
    now_ns += 1'000'000ULL;
    for (std::size_t i = 0; i < params.num_joints; ++i) {
      in[i] = master.drive_input(i);
    }
    arm.cycle_update(now_ns, rcs::ClockDomain::Sim, in, out);
    for (std::size_t i = 0; i < params.num_joints; ++i) {
      master.drive_output(i) = out[i];
    }
    master.cycle_send();
  }
  EXPECT_EQ(arm.state(), rcs::ArmState::Idle);

  // Start a move, then simulate a stalled encoder on joint 3 (index 3) so following error trips.
  rcs::arm::ArmCommandPod move_cmd{};
  move_cmd.action = rcs::arm::ArmAction::Move;
  move_cmd.target_pos_si[3] = 0.2;
  move_cmd.vel_scale_ratio = 1.0;
  EXPECT_EQ(arm.apply_command(move_cmd, now_ns), rcs::ErrorCode::None);

  now_ns += 1'000'000ULL;
  for (std::size_t i = 0; i < params.num_joints; ++i) {
    in[i] = master.drive_input(i);
  }
  // Freeze joint 3 actual pulses far from target to guarantee following error > 100 pulses.
  in[3].actual_pos_pulses -= 50000;
  arm.cycle_update(now_ns, rcs::ClockDomain::Sim, in, out);

  EXPECT_EQ(arm.state(), rcs::ArmState::Error);
  EXPECT_EQ(arm.error_code(), rcs::ErrorCode::FollowingError);
  for (std::size_t i = 0; i < params.num_joints; ++i) {
    EXPECT_EQ(out[i].control_word, static_cast<uint16_t>(rcs::hal::Ds402Command::QuickStop));
    EXPECT_EQ(out[i].target_pos_pulses, in[i].actual_pos_pulses);
  }
}

void test_pod_trivially_copyable_contracts() {
  static_assert(std::is_trivially_copyable_v<rcs::hal::DriveInput>);
  static_assert(std::is_trivially_copyable_v<rcs::hal::DriveOutput>);
  static_assert(std::is_trivially_copyable_v<rcs::arm::ArmCommandPod>);
  static_assert(std::is_trivially_copyable_v<rcs::arm::ArmStreamTargetPod>);
  static_assert(std::is_trivially_copyable_v<rcs::arm::ArmFeedbackPod>);
  static_assert(std::is_trivially_copyable_v<rcs::sensor::FtStatePod>);
  static_assert(std::is_trivially_copyable_v<rcs::sensor::UlStatePod>);
  static_assert(std::is_trivially_copyable_v<rcs::gripper::GripperStatePod>);
  static_assert(std::is_trivially_copyable_v<rcs::door::AutoDoorStatePod>);
  static_assert(std::is_trivially_copyable_v<rcs::turntable::TurntableStatePod>);
  static_assert(std::is_trivially_copyable_v<rcs::slideway::SlidewayStatePod>);
  static_assert(std::is_trivially_copyable_v<rcs::wrench::WrenchToolStatePod>);
  static_assert(std::is_trivially_copyable_v<rcs::cutter_magazine::CutterMagazineStatePod>);
  static_assert(std::is_trivially_copyable_v<rcs::io::IoStatePod>);

  rcs::hal::IghMaster igh(0);
  EXPECT_TRUE(!igh.is_operational());
}

void test_arm_safety_edge_cases() {
  // 1. Invalid JointParam in ArmController::init must be rejected
  auto bad_params = rcs::arm::make_default_tbm_arm_parameters();
  bad_params.joints[0].limit_min_si = 3.0;
  bad_params.joints[0].limit_max_si = 1.0;  // Inverted bounds
  rcs::arm::ArmController bad_arm;
  EXPECT_TRUE(!bad_arm.init(bad_params));

  // 2. Brake stays engaged during Disabled/EnableWait, releases only in Idle/Moving/Paused
  SimHarness h;
  EXPECT_TRUE(h.init());
  EXPECT_TRUE(!h.arm.brake_release());

  rcs::arm::ArmCommandPod en_cmd{};
  en_cmd.action = rcs::arm::ArmAction::Enable;
  EXPECT_EQ(h.arm.apply_command(en_cmd, h.now_ns), rcs::ErrorCode::None);
  h.step_cycles(1);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::EnableWait);
  EXPECT_TRUE(!h.arm.brake_release());

  h.step_cycles(5);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Idle);
  EXPECT_TRUE(h.arm.brake_release());

  // 3. Stream target must NOT hijack an active Sequential move
  rcs::arm::ArmCommandPod seq_cmd{};
  seq_cmd.action = rcs::arm::ArmAction::Move;
  seq_cmd.mode = rcs::MotionMode::Sequential;
  seq_cmd.target_pos_si[0] = 0.05;
  seq_cmd.vel_scale_ratio = 0.2;
  EXPECT_EQ(h.arm.apply_command(seq_cmd, h.now_ns), rcs::ErrorCode::None);

  rcs::arm::ArmStreamTargetPod stray_stream{};
  stray_stream.target_pos_si[0] = 0.2;
  EXPECT_EQ(h.arm.apply_stream_target(stray_stream, h.now_ns), rcs::ErrorCode::InvalidCmd);
  EXPECT_EQ(h.arm.feedback().active_mode, rcs::MotionMode::Sequential);

  // 4. Unexpected drive drop-out (e.g. STO -> SwitchOnDisabled) faults immediately on same cycle
  std::array<rcs::hal::DriveInput, rcs::kMaxJoints> in{};
  std::array<rcs::hal::DriveOutput, rcs::kMaxJoints> out{};
  for (std::size_t i = 0; i < h.params.num_joints; ++i) {
    in[i] = h.master.drive_input(i);
  }
  in[1].status_word = 0x0040U;  // Sudden SwitchOnDisabled without Fault bit
  h.now_ns += 1'000'000ULL;
  h.arm.cycle_update(h.now_ns, rcs::ClockDomain::Sim, in, out);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Error);
  EXPECT_EQ(h.arm.error_code(), rcs::ErrorCode::MotorFault);
  EXPECT_TRUE(!h.arm.brake_release());
  for (std::size_t i = 0; i < h.params.num_joints; ++i) {
    EXPECT_EQ(out[i].control_word, static_cast<uint16_t>(rcs::hal::Ds402Command::QuickStop));
    EXPECT_EQ(out[i].target_pos_pulses, in[i].actual_pos_pulses);
  }

  // 5. Offline drive yields EthercatFault and cannot be reset while still offline
  SimHarness h2;
  EXPECT_TRUE(h2.init());
  EXPECT_EQ(h2.arm.apply_command(en_cmd, h2.now_ns), rcs::ErrorCode::None);
  h2.step_cycles(5);
  EXPECT_EQ(h2.arm.state(), rcs::ArmState::Idle);

  h2.master.set_drive_online(0, false);
  h2.step_cycles(1);
  EXPECT_EQ(h2.arm.state(), rcs::ArmState::Error);
  EXPECT_EQ(h2.arm.error_code(), rcs::ErrorCode::EthercatFault);

  rcs::arm::ArmCommandPod rst_cmd{};
  rst_cmd.action = rcs::arm::ArmAction::ResetFault;
  EXPECT_EQ(h2.arm.apply_command(rst_cmd, h2.now_ns), rcs::ErrorCode::None);
  h2.step_cycles(2);
  EXPECT_EQ(h2.arm.state(), rcs::ArmState::Error);
  EXPECT_EQ(h2.arm.error_code(), rcs::ErrorCode::EthercatFault);

  h2.master.set_drive_online(0, true);
  h2.step_cycles(2);
  EXPECT_EQ(h2.arm.state(), rcs::ArmState::Disabled);
  EXPECT_EQ(h2.arm.error_code(), rcs::ErrorCode::None);

  // 6. Resume after StreamTimeout clears WatchdogTimeout error code
  SimHarness h3;
  rcs::WatchdogConfig wd{};
  wd.stream_timeout_ns = 10'000'000ULL;
  wd.heartbeat_timeout_ns = 500'000'000ULL;
  EXPECT_TRUE(h3.init(wd));
  EXPECT_EQ(h3.arm.apply_command(en_cmd, h3.now_ns), rcs::ErrorCode::None);
  h3.step_cycles(5);
  rcs::arm::ArmStreamTargetPod st{};
  st.target_pos_si[0] = 0.05;
  EXPECT_EQ(h3.arm.apply_stream_target(st, h3.now_ns), rcs::ErrorCode::None);
  h3.step_cycles(15);
  EXPECT_EQ(h3.arm.state(), rcs::ArmState::Paused);
  EXPECT_EQ(h3.arm.error_code(), rcs::ErrorCode::WatchdogTimeout);
  rcs::arm::ArmCommandPod resume_cmd{};
  resume_cmd.action = rcs::arm::ArmAction::Resume;
  EXPECT_EQ(h3.arm.apply_command(resume_cmd, h3.now_ns), rcs::ErrorCode::None);
  EXPECT_EQ(h3.arm.state(), rcs::ArmState::Idle);
  EXPECT_EQ(h3.arm.error_code(), rcs::ErrorCode::None);
}

void test_sensor_hub() {
  rcs::sensor::SensorHub hub;

  // Verify default TwinCAT hardware calibrations:
  //   FT default scale = 0.001 (raw 2500 -> 2.5 N)
  //   UL default ADC formula: 0.001 * (raw_adc / 32768.0 * 240.0 + 10.0)
  //     raw_adc = 0 -> 0.010 m; raw_adc = 16384 -> 0.130 m
  rcs::hal::FtRawPdo ft{};
  ft.valid = true;
  ft.raw_channels[0] = 2500;

  rcs::hal::UlRawPdo ul{};
  ul.valid = true;
  ul.raw_adc[0] = 0;
  ul.raw_adc[1] = 16384;

  hub.update(12345ULL, rcs::ClockDomain::Sim, ft, ul);
  EXPECT_TRUE(hub.ft_state().header.valid);
  EXPECT_NEAR(hub.ft_state().wrench_sensor_si[0], 2.5, 1e-12);
  EXPECT_TRUE(hub.ul_state().header.valid);
  EXPECT_NEAR(hub.ul_state().distances_m[0], 0.010, 1e-9);
  EXPECT_NEAR(hub.ul_state().distances_m[1], 0.130, 1e-9);

  // Verify custom calibration override
  hub.set_ft_calibration(0, 0.01, 100.0);
  ft.raw_channels[0] = 350;  // (350 - 100) * 0.01 = 2.5 N
  hub.update(12346ULL, rcs::ClockDomain::Sim, ft, ul);
  EXPECT_NEAR(hub.ft_state().wrench_sensor_si[0], 2.5, 1e-12);
}

void test_pre_op_startup_offline_and_post_op_drop() {
  SimHarness h;
  EXPECT_TRUE(h.init());

  // Simulate real-hardware EtherCAT INIT -> PREOP -> SAFEOP startup before first OP.
  for (std::size_t j = 0; j < h.params.num_joints; ++j) {
    h.master.set_drive_online(j, false);
  }
  h.step_cycles(10);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Disabled);
  EXPECT_EQ(h.arm.error_code(), rcs::ErrorCode::None);
  EXPECT_TRUE(!h.arm.brake_release());

  // Enable must be rejected while drives are offline before OP.
  rcs::arm::ArmCommandPod en_cmd{};
  en_cmd.action = rcs::arm::ArmAction::Enable;
  EXPECT_EQ(h.arm.apply_command(en_cmd, h.now_ns), rcs::ErrorCode::EthercatFault);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Disabled);

  // Slaves reach OP -> still cleanly Disabled, now Enable succeeds.
  for (std::size_t j = 0; j < h.params.num_joints; ++j) {
    h.master.set_drive_online(j, true);
  }
  h.step_cycles(2);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Disabled);
  EXPECT_EQ(h.arm.error_code(), rcs::ErrorCode::None);

  // Once the bus has been online, a later drop MUST latch EthercatFault even in Disabled.
  h.master.set_drive_online(0, false);
  h.step_cycles(1);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Error);
  EXPECT_EQ(h.arm.error_code(), rcs::ErrorCode::EthercatFault);
}

}  // namespace

int main() {
  test_joint_si_pulse_conversion();
  test_arm_enable_move_pause_stop();
  test_stream_and_heartbeat_watchdog();
  test_drive_fault_and_reset();
  test_following_error_all_axes_quick_stop();
  test_pod_trivially_copyable_contracts();
  test_arm_safety_edge_cases();
  test_sensor_hub();
  test_pre_op_startup_offline_and_post_op_drop();

  if (g_failures > 0) {
    std::cerr << "test_arm_sim FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_arm_sim PASSED.\n";
  return 0;
}
