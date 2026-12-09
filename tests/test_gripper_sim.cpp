#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>

#include "core/types.hpp"
#include "hardware/sim_master.hpp"
#include "modules/gripper/gripper_controller.hpp"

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

struct GripperHarness {
  rcs::gripper::GripperHwConfigPod cfg = rcs::gripper::make_default_gripper_config();
  rcs::hal::SimMaster master;
  rcs::gripper::GripperController gripper;
  uint64_t now_ns = 1'000'000'000ULL;
  std::array<rcs::hal::DriveOutput, rcs::kNumGripperJaws> last_outputs{};

  bool init() {
    if (!master.init(1)) {
      return false;
    }
    master.set_gripper_position_pulses(0, cfg.up_pulse_closed);
    master.set_gripper_position_pulses(1, cfg.down_pulse_closed);
    master.set_gripper_cst_gain(4);  // 4000 pulses/cycle at 1000 per-mil -> ~550 cycles full stroke
    return gripper.init(cfg);
  }

  void step_cycles(uint32_t count) {
    std::array<rcs::hal::DriveInput, rcs::kNumGripperJaws> in{};
    for (uint32_t c = 0; c < count; ++c) {
      now_ns += 1'000'000ULL;
      (void)master.cycle_receive();
      for (std::size_t i = 0; i < rcs::kNumGripperJaws; ++i) {
        in[i] = master.gripper_input(i);
      }
      gripper.cycle_update(now_ns, rcs::ClockDomain::Sim, in, last_outputs);
      for (std::size_t i = 0; i < rcs::kNumGripperJaws; ++i) {
        master.gripper_output(i) = last_outputs[i];
      }
      master.cycle_send();
    }
  }

  bool enable_to_idle() {
    rcs::gripper::GripperCommandPod cmd{};
    cmd.action = rcs::gripper::GripperAction::Enable;
    if (gripper.apply_command(cmd) != rcs::ErrorCode::None) {
      return false;
    }
    step_cycles(5);
    return gripper.state() == rcs::gripper::GripperState::Idle;
  }
};

void test_open_close_cycle_and_cst_mode() {
  GripperHarness h;
  EXPECT_TRUE(h.init());
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Disabled);

  // Open while disabled rejected
  rcs::gripper::GripperCommandPod open_cmd{};
  open_cmd.action = rcs::gripper::GripperAction::Open;
  EXPECT_EQ(h.gripper.apply_command(open_cmd), rcs::ErrorCode::NotEnabled);

  // Enable and confirm CST mode (10) on both jaws
  EXPECT_TRUE(h.enable_to_idle());
  EXPECT_TRUE(h.gripper.feedback().enabled);
  EXPECT_TRUE(h.gripper.feedback().fully_closed);
  EXPECT_NEAR(h.gripper.feedback().open_degree_up_pct, 0.0, 1e-6);
  EXPECT_NEAR(h.gripper.feedback().open_degree_down_pct, 0.0, 1e-6);
  EXPECT_EQ(h.last_outputs[0].op_mode, static_cast<int8_t>(rcs::hal::OpMode::CyclicSyncTorque));
  EXPECT_EQ(h.last_outputs[1].op_mode, static_cast<int8_t>(rcs::hal::OpMode::CyclicSyncTorque));

  // Reject wrong-sign or excessive override torque
  rcs::gripper::GripperCommandPod bad_open = open_cmd;
  bad_open.target_torque_permil = -500;
  EXPECT_EQ(h.gripper.apply_command(bad_open), rcs::ErrorCode::InvalidCmd);
  bad_open.target_torque_permil = 5000;
  EXPECT_EQ(h.gripper.apply_command(bad_open), rcs::ErrorCode::InvalidCmd);

  // Open with default torque -> reaches >= 90% and stops automatically
  EXPECT_EQ(h.gripper.apply_command(open_cmd), rcs::ErrorCode::None);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Opening);
  h.step_cycles(10);
  EXPECT_EQ(h.last_outputs[0].target_torque_permil, h.cfg.torque_open_permil);
  EXPECT_EQ(h.last_outputs[1].target_torque_permil, h.cfg.torque_open_permil);

  h.step_cycles(700);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Idle);
  EXPECT_TRUE(h.gripper.feedback().fully_open);
  EXPECT_TRUE(!h.gripper.feedback().busy);
  EXPECT_TRUE(h.gripper.feedback().open_degree_up_pct >= 90.0);
  EXPECT_TRUE(h.gripper.feedback().open_degree_down_pct >= 90.0);
  EXPECT_EQ(h.last_outputs[0].target_torque_permil, 0);
  EXPECT_EQ(h.last_outputs[1].target_torque_permil, 0);

  // Close with custom torque (-800) -> reaches <= 5% and stops automatically
  rcs::gripper::GripperCommandPod close_cmd{};
  close_cmd.action = rcs::gripper::GripperAction::Close;
  close_cmd.target_torque_permil = -800;
  EXPECT_EQ(h.gripper.apply_command(close_cmd), rcs::ErrorCode::None);
  h.step_cycles(5);
  EXPECT_EQ(h.last_outputs[0].target_torque_permil, -800);
  EXPECT_EQ(h.last_outputs[1].target_torque_permil, -800);

  // Test early Stop mid-motion
  rcs::gripper::GripperCommandPod stop_cmd{};
  stop_cmd.action = rcs::gripper::GripperAction::Stop;
  EXPECT_EQ(h.gripper.apply_command(stop_cmd), rcs::ErrorCode::None);
  h.step_cycles(2);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Idle);
  EXPECT_EQ(h.last_outputs[0].target_torque_permil, 0);
  EXPECT_EQ(h.last_outputs[1].target_torque_permil, 0);

  // Resume closing to full close limit
  EXPECT_EQ(h.gripper.apply_command(close_cmd), rcs::ErrorCode::None);
  h.step_cycles(800);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Idle);
  EXPECT_TRUE(h.gripper.feedback().fully_closed);
  EXPECT_TRUE(h.gripper.feedback().open_degree_up_pct <= 5.0);
  EXPECT_TRUE(h.gripper.feedback().open_degree_down_pct <= 5.0);
}

void test_asymmetric_jaw_per_jaw_limit_protection() {
  GripperHarness h;
  EXPECT_TRUE(h.init());
  // Start upper jaw at ~88%, lower jaw at ~20%
  const int32_t up_88 =
      h.cfg.up_pulse_closed + static_cast<int32_t>((h.cfg.up_pulse_open - h.cfg.up_pulse_closed) * 0.88);
  const int32_t down_20 =
      h.cfg.down_pulse_closed + static_cast<int32_t>((h.cfg.down_pulse_open - h.cfg.down_pulse_closed) * 0.20);
  h.master.set_gripper_position_pulses(0, up_88);
  h.master.set_gripper_position_pulses(1, down_20);

  EXPECT_TRUE(h.enable_to_idle());
  rcs::gripper::GripperCommandPod open_cmd{};
  open_cmd.action = rcs::gripper::GripperAction::Open;
  EXPECT_EQ(h.gripper.apply_command(open_cmd), rcs::ErrorCode::None);

  // Step 30 cycles: upper jaw reaches >= 90% and drops to 0 torque while lower jaw still drives!
  h.step_cycles(30);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Opening);
  EXPECT_TRUE(h.gripper.feedback().open_degree_up_pct >= 90.0);
  EXPECT_TRUE(h.gripper.feedback().open_degree_down_pct < 90.0);
  EXPECT_EQ(h.last_outputs[0].target_torque_permil, 0);
  EXPECT_EQ(h.last_outputs[1].target_torque_permil, h.cfg.torque_open_permil);

  // Finish opening lower jaw
  h.step_cycles(600);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Idle);
  EXPECT_TRUE(h.gripper.feedback().fully_open);
}

void test_runtime_calibration_and_inverted_direction() {
  GripperHarness h;
  EXPECT_TRUE(h.init());
  EXPECT_TRUE(h.enable_to_idle());

  // Invalid calibration rejected
  auto bad_cfg = h.cfg;
  bad_cfg.up_pulse_open = bad_cfg.up_pulse_closed;
  EXPECT_EQ(h.gripper.apply_config(bad_cfg), rcs::ErrorCode::InvalidCmd);

  bad_cfg = h.cfg;
  bad_cfg.percent_min = 95;
  bad_cfg.percent_max = 90;
  EXPECT_EQ(h.gripper.apply_config(bad_cfg), rcs::ErrorCode::InvalidCmd);

  // Valid inverted-pulse calibration (open < closed)
  auto inv_cfg = h.cfg;
  inv_cfg.up_pulse_closed = 1'000'000;
  inv_cfg.up_pulse_open = 0;
  inv_cfg.down_pulse_closed = 500'000;
  inv_cfg.down_pulse_open = -500'000;
  EXPECT_EQ(h.gripper.apply_config(inv_cfg), rcs::ErrorCode::None);

  h.master.set_gripper_position_pulses(0, 500'000);  // 50%
  h.master.set_gripper_position_pulses(1, 0);        // 50%
  h.step_cycles(1);
  EXPECT_NEAR(h.gripper.feedback().open_degree_up_pct, 50.0, 1e-6);
  EXPECT_NEAR(h.gripper.feedback().open_degree_down_pct, 50.0, 1e-6);

  // Config update rejected while actively Opening
  rcs::gripper::GripperCommandPod open_cmd{};
  open_cmd.action = rcs::gripper::GripperAction::Open;
  EXPECT_EQ(h.gripper.apply_command(open_cmd), rcs::ErrorCode::None);
  EXPECT_EQ(h.gripper.apply_config(h.cfg), rcs::ErrorCode::InvalidCmd);
}

void test_fault_offline_and_timeout_safety() {
  // 1. Jaw 1 fault + reset recovery
  GripperHarness h;
  EXPECT_TRUE(h.init());
  EXPECT_TRUE(h.enable_to_idle());

  h.master.inject_gripper_fault(1);
  h.step_cycles(2);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Error);
  EXPECT_EQ(h.gripper.error_code(), rcs::ErrorCode::MotorFault);
  EXPECT_EQ(h.last_outputs[0].target_torque_permil, 0);
  EXPECT_EQ(h.last_outputs[1].target_torque_permil, 0);

  rcs::gripper::GripperCommandPod rst{};
  rst.action = rcs::gripper::GripperAction::ResetFault;
  EXPECT_EQ(h.gripper.apply_command(rst), rcs::ErrorCode::None);
  h.step_cycles(4);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Disabled);
  EXPECT_EQ(h.gripper.error_code(), rcs::ErrorCode::None);

  // 2. Jaw 0 offline -> EthercatFault, cannot reset while offline
  EXPECT_TRUE(h.enable_to_idle());
  h.master.set_gripper_online(0, false);
  h.step_cycles(1);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Error);
  EXPECT_EQ(h.gripper.error_code(), rcs::ErrorCode::EthercatFault);

  EXPECT_EQ(h.gripper.apply_command(rst), rcs::ErrorCode::None);
  h.step_cycles(2);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Error);
  h.master.set_gripper_online(0, true);
  h.step_cycles(2);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Disabled);

  // 3. Enable timeout -> CommTimeout
  GripperHarness h2;
  h2.cfg.enable_timeout_cycles = 10;
  EXPECT_TRUE(h2.init());
  h2.master.set_gripper_status_word(1, 0x0000U);  // Stuck NotReadyToSwitchOn
  rcs::gripper::GripperCommandPod en{};
  en.action = rcs::gripper::GripperAction::Enable;
  EXPECT_EQ(h2.gripper.apply_command(en), rcs::ErrorCode::None);
  h2.step_cycles(12);
  EXPECT_EQ(h2.gripper.state(), rcs::gripper::GripperState::Error);
  EXPECT_EQ(h2.gripper.error_code(), rcs::ErrorCode::CommTimeout);
}

void test_reversed_torque_polarity_parity() {
  // Verify lab_params.json polarity: torque_open < 0, torque_close > 0.
  GripperHarness h;
  h.cfg.up_pulse_closed = 0;
  h.cfg.up_pulse_open = -2'000'000;
  h.cfg.down_pulse_closed = 0;
  h.cfg.down_pulse_open = -2'000'000;
  h.cfg.torque_open_permil = -1000;
  h.cfg.torque_close_permil = 1000;
  EXPECT_TRUE(h.cfg.is_valid());
  EXPECT_TRUE(h.init());
  EXPECT_TRUE(h.enable_to_idle());

  // Invalid configs: zero or same-sign torques must be rejected
  auto bad = h.cfg;
  bad.torque_open_permil = 0;
  EXPECT_TRUE(!bad.is_valid());
  bad = h.cfg;
  bad.torque_open_permil = 1000;
  bad.torque_close_permil = 1000;
  EXPECT_TRUE(!bad.is_valid());
  bad.torque_open_permil = -1000;
  bad.torque_close_permil = -1000;
  EXPECT_TRUE(!bad.is_valid());

  // Open rejects positive override torque when configured open torque is negative
  rcs::gripper::GripperCommandPod open_cmd{};
  open_cmd.action = rcs::gripper::GripperAction::Open;
  open_cmd.target_torque_permil = 500;
  EXPECT_EQ(h.gripper.apply_command(open_cmd), rcs::ErrorCode::InvalidCmd);

  // Open succeeds with negative override torque
  open_cmd.target_torque_permil = -900;
  EXPECT_EQ(h.gripper.apply_command(open_cmd), rcs::ErrorCode::None);
  h.step_cycles(5);
  EXPECT_EQ(h.last_outputs[0].target_torque_permil, -900);
  h.step_cycles(700);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Idle);
  EXPECT_TRUE(h.gripper.feedback().fully_open);

  // Close rejects negative override torque when configured close torque is positive
  rcs::gripper::GripperCommandPod close_cmd{};
  close_cmd.action = rcs::gripper::GripperAction::Close;
  close_cmd.target_torque_permil = -500;
  EXPECT_EQ(h.gripper.apply_command(close_cmd), rcs::ErrorCode::InvalidCmd);

  // Close succeeds with positive override torque
  close_cmd.target_torque_permil = 800;
  EXPECT_EQ(h.gripper.apply_command(close_cmd), rcs::ErrorCode::None);
  h.step_cycles(5);
  EXPECT_EQ(h.last_outputs[0].target_torque_permil, 800);
  h.step_cycles(700);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Idle);
  EXPECT_TRUE(h.gripper.feedback().fully_closed);
}

void test_pre_op_startup_offline_and_post_op_drop() {
  GripperHarness h;
  EXPECT_TRUE(h.init());

  h.master.set_gripper_online(0, false);
  h.master.set_gripper_online(1, false);
  h.step_cycles(10);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Disabled);
  EXPECT_EQ(h.gripper.error_code(), rcs::ErrorCode::None);

  rcs::gripper::GripperCommandPod en{};
  en.action = rcs::gripper::GripperAction::Enable;
  EXPECT_EQ(h.gripper.apply_command(en), rcs::ErrorCode::EthercatFault);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Disabled);

  h.master.set_gripper_online(0, true);
  h.master.set_gripper_online(1, true);
  h.step_cycles(2);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Disabled);
  EXPECT_EQ(h.gripper.error_code(), rcs::ErrorCode::None);

  h.master.set_gripper_online(1, false);
  h.step_cycles(1);
  EXPECT_EQ(h.gripper.state(), rcs::gripper::GripperState::Error);
  EXPECT_EQ(h.gripper.error_code(), rcs::ErrorCode::EthercatFault);
}

}  // namespace

int main() {
  test_open_close_cycle_and_cst_mode();
  test_asymmetric_jaw_per_jaw_limit_protection();
  test_runtime_calibration_and_inverted_direction();
  test_fault_offline_and_timeout_safety();
  test_reversed_torque_polarity_parity();
  test_pre_op_startup_offline_and_post_op_drop();

  if (g_failures > 0) {
    std::cerr << "test_gripper_sim FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_gripper_sim PASSED.\n";
  return 0;
}
