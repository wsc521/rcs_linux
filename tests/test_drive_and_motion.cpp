#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <new>
#include <type_traits>
#include <vector>

#include "core/types.hpp"
#include "hardware/drive_io.hpp"
#include "hardware/ds402.hpp"
#include "hardware/sim_master.hpp"
#include "modules/arm/arm_controller.hpp"
#include "modules/arm/arm_drive.hpp"
#include "modules/arm/arm_motion.hpp"
#include "modules/arm/joint_config.hpp"
#include "modules/gripper/gripper_controller.hpp"
#include "modules/gripper/gripper_drive.hpp"

#if !defined(__SANITIZE_ADDRESS__)
#if defined(__has_feature)
#if !__has_feature(address_sanitizer)
#define RCS_ENABLE_RT_ALLOC_TRAP 1
#endif
#else
#define RCS_ENABLE_RT_ALLOC_TRAP 1
#endif
#endif

namespace {

thread_local bool g_in_rt_section = false;
std::atomic<uint64_t> g_rt_alloc_count{0};

struct RtNoAllocScope {
  RtNoAllocScope() noexcept : prev_(g_in_rt_section) { g_in_rt_section = true; }
  ~RtNoAllocScope() noexcept { g_in_rt_section = prev_; }
  bool prev_;
};

}  // namespace

#if defined(RCS_ENABLE_RT_ALLOC_TRAP)
#if defined(__GNUC__) || defined(__clang__)
#define RCS_NOINLINE __attribute__((noinline))
#else
#define RCS_NOINLINE
#endif

RCS_NOINLINE void* operator new(std::size_t size) {
  if (g_in_rt_section) {
    g_rt_alloc_count.fetch_add(1, std::memory_order_relaxed);
  }
  void* ptr = std::malloc(size == 0 ? 1 : size);
  if (ptr == nullptr) {
    throw std::bad_alloc();
  }
  return ptr;
}

RCS_NOINLINE void operator delete(void* ptr) noexcept { std::free(ptr); }
RCS_NOINLINE void operator delete(void* ptr, std::size_t) noexcept { std::free(ptr); }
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

void test_joint_param_si_drive_conversions() {
  static_assert(std::is_trivially_copyable_v<rcs::arm::JointDriveCommand>);
  static_assert(std::is_trivially_copyable_v<rcs::arm::ArmDriveFeedback>);
  static_assert(std::is_trivially_copyable_v<rcs::arm::MotionOutput>);

  const auto params = rcs::arm::make_default_tbm_arm_parameters();
  const auto& j1 = params.joints[1];  // Revolute, direction = -1, max_output_effort_si = 3272 Nm

  // Velocity SI <-> pulses/s round-trip with negative direction
  const int32_t vel_pulses = j1.si_vel_to_pulses_s(0.1);
  EXPECT_TRUE(vel_pulses < 0);
  EXPECT_NEAR(j1.pulses_vel_to_si_s(vel_pulses), 0.1, 1e-6);

  // Non-finite / overflow velocity safely handled
  EXPECT_EQ(j1.si_vel_to_pulses_s(std::numeric_limits<double>::quiet_NaN()), 0);
  EXPECT_EQ(j1.si_vel_to_pulses_s(std::numeric_limits<double>::infinity()), 0);
  EXPECT_EQ(j1.si_vel_to_pulses_s(1e20), std::numeric_limits<int32_t>::min());
  EXPECT_EQ(j1.si_vel_to_pulses_s(-1e20), std::numeric_limits<int32_t>::max());

  // Effort SI <-> per-mil round-trip with negative direction
  const int16_t torque_permil = j1.effort_si_to_permil(327.2);  // 10% of rated -> -100 per-mil
  EXPECT_EQ(torque_permil, -100);
  EXPECT_NEAR(j1.permil_to_effort_si(torque_permil), 327.2, 1e-6);

  // Effort clamping at +/-3000 per-mil and zero max_output_effort_si safety
  EXPECT_EQ(j1.effort_si_to_permil(1e9), -3000);
  EXPECT_EQ(j1.effort_si_to_permil(-1e9), 3000);
  EXPECT_EQ(j1.effort_si_to_permil(std::numeric_limits<double>::quiet_NaN()), 0);
  EXPECT_EQ(params.joints[7].effort_si_to_permil(100.0), 0);  // max_output_effort_si == 0

  // Huge finite inputs that overflow double product must saturate cleanly (never wrap to 0/offset)
  EXPECT_EQ(params.joints[0].si_to_pulses(1e308), std::numeric_limits<int32_t>::min());
  EXPECT_EQ(params.joints[0].si_to_pulses(-1e308), std::numeric_limits<int32_t>::max());
  EXPECT_EQ(params.joints[0].si_vel_to_pulses_s(1e308), std::numeric_limits<int32_t>::min());
  EXPECT_EQ(params.joints[0].si_vel_to_pulses_s(-1e308), std::numeric_limits<int32_t>::max());
  EXPECT_EQ(params.joints[6].effort_si_to_permil(1e308), -3000);
  EXPECT_EQ(params.joints[6].effort_si_to_permil(-1e308), 3000);

  // compute_max_motor_speed_rpm must not invoke UB when max_rpm exceeds UINT32_MAX
  EXPECT_EQ(params.joints[0].compute_max_motor_speed_rpm(
                std::numeric_limits<int32_t>::max(), std::numeric_limits<int32_t>::min(), 30.0,
                1e20, 1e-11),
            std::numeric_limits<uint32_t>::max());
}

void test_arm_drive_api_modes_feedforward_and_safety() {
  auto params = rcs::arm::make_default_tbm_arm_parameters();
  params.max_following_error_pulses = 50000.0;

  // Reject invalid parameters and uninitialized usage
  rcs::arm::ArmDrive drive;
  EXPECT_EQ(drive.apply_config(params), rcs::ErrorCode::InvalidCmd);
  EXPECT_EQ(drive.set_op_mode(rcs::hal::OpMode::CyclicSyncPosition), rcs::ErrorCode::InvalidCmd);
  EXPECT_EQ(drive.set_joint_op_mode(0, rcs::hal::OpMode::CyclicSyncTorque),
            rcs::ErrorCode::InvalidCmd);
  EXPECT_EQ(drive.set_joint_profile_dec(0, 100U), rcs::ErrorCode::InvalidCmd);
  EXPECT_TRUE(!drive.all_op_modes_matched());
  auto bad_params = params;
  bad_params.num_joints = 0;
  EXPECT_TRUE(!drive.init(bad_params));
  EXPECT_TRUE(drive.init(params));

  rcs::hal::SimMaster sim;
  EXPECT_TRUE(sim.init(params.num_joints));
  for (std::size_t i = 0; i < params.num_joints; ++i) {
    sim.set_initial_position_pulses(i, params.joints[i].si_to_pulses(0.0));
  }

  std::array<rcs::hal::DriveInput, rcs::kMaxJoints> in{};
  std::array<rcs::hal::DriveOutput, rcs::kMaxJoints> out{};
  auto read_sim = [&]() {
    (void)sim.cycle_receive();
    for (std::size_t i = 0; i < params.num_joints; ++i) {
      in[i] = sim.drive_input(i);
    }
    drive.read_feedback(in);
  };
  auto write_sim = [&]() {
    for (std::size_t i = 0; i < params.num_joints; ++i) {
      sim.drive_output(i) = out[i];
    }
    sim.cycle_send();
  };

  // Brake cannot be released while drives are SwitchOnDisabled
  read_sim();
  EXPECT_TRUE(!drive.all_op_enabled());
  EXPECT_TRUE(!drive.has_drive_fault());
  drive.set_brake(true);
  EXPECT_TRUE(!drive.brake_release());

  // write_joint rejected while not enabled
  rcs::arm::JointDriveCommand jcmd{};
  jcmd.target_pos_si = 0.001;
  EXPECT_EQ(drive.write_joint(0, jcmd, out[0]), rcs::ErrorCode::NotEnabled);
  EXPECT_EQ(drive.write_joint(99, jcmd, out[0]), rcs::ErrorCode::InvalidCmd);

  // Enable all axes via CiA 402
  drive.enable_all();
  for (int c = 0; c < 5; ++c) {
    read_sim();
    drive.step_ds402(out);
    write_sim();
  }
  read_sim();
  EXPECT_TRUE(drive.all_op_enabled());
  drive.set_brake(true);
  EXPECT_TRUE(drive.brake_release());

  // Custom profile_dec and op_mode validation; apply_config rejected while enabled
  EXPECT_EQ(drive.apply_config(params), rcs::ErrorCode::InvalidCmd);
  EXPECT_EQ(drive.set_op_mode(rcs::hal::OpMode::None), rcs::ErrorCode::InvalidCmd);
  EXPECT_EQ(drive.set_joint_op_mode(params.num_joints, rcs::hal::OpMode::CyclicSyncTorque),
            rcs::ErrorCode::InvalidCmd);
  EXPECT_EQ(drive.set_joint_profile_dec(params.num_joints, 12345U), rcs::ErrorCode::InvalidCmd);
  drive.set_profile_dec(0x12345678U);
  EXPECT_EQ(drive.profile_dec(0), 0x12345678U);

  // 1. CSP mode with velocity & torque feedforward hooks (fresh DriveOutput must get EnableOperation)
  EXPECT_EQ(drive.set_op_mode(rcs::hal::OpMode::CyclicSyncPosition), rcs::ErrorCode::None);
  EXPECT_TRUE(drive.all_op_modes_matched());
  EXPECT_EQ(drive.op_mode_display(1), rcs::hal::OpMode::CyclicSyncPosition);
  out[1] = rcs::hal::DriveOutput{};
  rcs::arm::JointDriveCommand csp_cmd{};
  csp_cmd.target_pos_si = 0.0001;       // Within 50,000 pulse following limit
  csp_cmd.target_vel_si_s = 0.05;       // Velocity feedforward
  csp_cmd.torque_ff_si = 327.2;         // Torque feedforward on J1 (10% rated -> -100 per-mil)
  csp_cmd.profile_dec_pulses_s2 = 999U;
  EXPECT_EQ(drive.write_joint(1, csp_cmd, out[1]), rcs::ErrorCode::None);
  EXPECT_EQ(out[1].control_word, static_cast<uint16_t>(rcs::hal::Ds402Command::EnableOperation));
  EXPECT_EQ(out[1].op_mode, static_cast<int8_t>(rcs::hal::OpMode::CyclicSyncPosition));
  EXPECT_EQ(out[1].target_pos_pulses, params.joints[1].si_to_pulses(0.0001));
  EXPECT_EQ(out[1].target_vel_pulses_s, params.joints[1].si_vel_to_pulses_s(0.05));
  EXPECT_EQ(out[1].target_torque_permil, -100);
  EXPECT_EQ(out[1].profile_dec_pulses_s2, 999U);
  EXPECT_TRUE(out[1].max_motor_speed_rpm >= static_cast<uint32_t>(params.motor_min_speed_rpm));

  // 2. CSV mode on joint 2 (ignores large target_pos_si difference, writes velocity + torque ff)
  EXPECT_EQ(drive.set_joint_op_mode(2, rcs::hal::OpMode::CyclicSyncVelocity), rcs::ErrorCode::None);
  rcs::arm::JointDriveCommand csv_cmd{};
  csv_cmd.target_pos_si = 1.5;  // Would trip CSP following error if checked in CSV
  csv_cmd.target_vel_si_s = 0.02;
  csv_cmd.torque_ff_si = 445.5;  // 10% of 4455 Nm -> -100 per-mil
  EXPECT_EQ(drive.write_joint(2, csv_cmd, out[2]), rcs::ErrorCode::None);
  EXPECT_EQ(out[2].op_mode, static_cast<int8_t>(rcs::hal::OpMode::CyclicSyncVelocity));
  EXPECT_EQ(out[2].target_pos_pulses, in[2].actual_pos_pulses);
  EXPECT_EQ(out[2].target_vel_pulses_s, params.joints[2].si_vel_to_pulses_s(0.02));
  EXPECT_EQ(out[2].target_torque_permil, -100);
  EXPECT_EQ(out[2].max_motor_speed_rpm, static_cast<uint32_t>(params.motor_max_speed_rpm));

  // 3. CST mode on joint 3 (writes torque only, zeroes target_vel, tracks actual_pos)
  EXPECT_EQ(drive.set_joint_op_mode(3, rcs::hal::OpMode::CyclicSyncTorque), rcs::ErrorCode::None);
  rcs::arm::JointDriveCommand cst_cmd{};
  cst_cmd.target_pos_si = 1.0;
  cst_cmd.target_vel_si_s = 0.5;
  cst_cmd.torque_ff_si = -601.5;  // -10% of 6015 Nm with dir=-1 -> +100 per-mil
  EXPECT_EQ(drive.write_joint(3, cst_cmd, out[3]), rcs::ErrorCode::None);
  EXPECT_EQ(out[3].op_mode, static_cast<int8_t>(rcs::hal::OpMode::CyclicSyncTorque));
  EXPECT_EQ(out[3].target_pos_pulses, in[3].actual_pos_pulses);
  EXPECT_EQ(out[3].target_vel_pulses_s, 0);
  EXPECT_EQ(out[3].target_torque_permil, 100);

  // 3b. Direct write_joint NonFiniteInput trips fail-safe QuickStop and drops brake,
  //     and subsequent write_joint on other joints also emits QuickStop (never stale EnableOperation)
  rcs::arm::JointDriveCommand nan_jcmd{};
  nan_jcmd.target_pos_si = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(drive.write_joint(1, nan_jcmd, out[1]), rcs::ErrorCode::NonFiniteInput);
  EXPECT_EQ(out[1].control_word, static_cast<uint16_t>(rcs::hal::Ds402Command::QuickStop));
  EXPECT_TRUE(!drive.brake_release());
  out[2].control_word = static_cast<uint16_t>(rcs::hal::Ds402Command::EnableOperation);
  EXPECT_EQ(drive.write_joint(2, csv_cmd, out[2]), rcs::ErrorCode::NotEnabled);
  EXPECT_EQ(out[2].control_word, static_cast<uint16_t>(rcs::hal::Ds402Command::QuickStop));

  // Re-enable before testing atomic write_all_joints
  drive.enable_all();
  for (int c = 0; c < 5; ++c) {
    read_sim();
    drive.step_ds402(out);
    write_sim();
  }
  read_sim();
  drive.set_brake(true);
  EXPECT_TRUE(drive.brake_release());

  // 4. Atomic write_all_joints following-error protection across all axes
  EXPECT_EQ(drive.set_op_mode(rcs::hal::OpMode::CyclicSyncPosition), rcs::ErrorCode::None);
  std::array<double, rcs::kMaxJoints> bad_pos{};
  bad_pos[4] = 0.5;  // Far beyond 50,000 pulses following error
  EXPECT_EQ(drive.write_all_joints(bad_pos, out), rcs::ErrorCode::FollowingError);
  EXPECT_TRUE(!drive.brake_release());
  EXPECT_TRUE(drive.quick_stop_requested());
  for (std::size_t i = 0; i < params.num_joints; ++i) {
    EXPECT_EQ(out[i].control_word, static_cast<uint16_t>(rcs::hal::Ds402Command::QuickStop));
    EXPECT_EQ(out[i].target_pos_pulses, in[i].actual_pos_pulses);
    EXPECT_EQ(out[i].target_vel_pulses_s, 0);
    EXPECT_EQ(out[i].target_torque_permil, 0);
  }

  // Re-enable and verify huge finite target_pos_si (1e308) cannot bypass FollowingError
  drive.enable_all();
  for (int c = 0; c < 5; ++c) {
    read_sim();
    drive.step_ds402(out);
    write_sim();
  }
  read_sim();
  drive.set_brake(true);
  EXPECT_TRUE(drive.brake_release());
  std::array<double, rcs::kMaxJoints> huge_pos{};
  huge_pos[0] = 1e308;
  EXPECT_EQ(drive.write_all_joints(huge_pos, out), rcs::ErrorCode::FollowingError);
  EXPECT_TRUE(!drive.brake_release());
  for (std::size_t i = 0; i < params.num_joints; ++i) {
    EXPECT_EQ(out[i].control_word, static_cast<uint16_t>(rcs::hal::Ds402Command::QuickStop));
  }

  // Re-enable and verify brake interlock latches OFF immediately on read_feedback offline drop-out
  drive.enable_all();
  for (int c = 0; c < 5; ++c) {
    read_sim();
    drive.step_ds402(out);
    write_sim();
  }
  read_sim();
  drive.set_brake(true);
  EXPECT_TRUE(drive.brake_release());
  sim.set_drive_online(0, false);
  read_sim();
  EXPECT_TRUE(drive.any_offline());
  EXPECT_TRUE(!drive.brake_release());
  sim.set_drive_online(0, true);
  read_sim();
  // Brake must stay latched OFF until explicitly re-requested via set_brake(true)
  EXPECT_TRUE(!drive.brake_release());

  // Verify atomic NonFiniteInput rejection on torque_ff_si
  std::array<double, rcs::kMaxJoints> zero_pos{};
  std::array<double, rcs::kMaxJoints> nan_ff{};
  nan_ff[2] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(drive.write_all_joints(zero_pos, out, nullptr, &nan_ff),
            rcs::ErrorCode::NonFiniteInput);
  for (std::size_t i = 0; i < params.num_joints; ++i) {
    EXPECT_EQ(out[i].control_word, static_cast<uint16_t>(rcs::hal::Ds402Command::QuickStop));
  }

  // Verify apply_config clears stale unused joint feedback when num_joints shrinks and resets on grow
  drive.disable_all();
  auto shrunk = params;
  shrunk.num_joints = 4;
  EXPECT_EQ(drive.apply_config(shrunk), rcs::ErrorCode::None);
  EXPECT_NEAR(drive.actual_pos_si()[6], 0.0, 1e-12);
  EXPECT_EQ(drive.apply_config(params), rcs::ErrorCode::None);
  EXPECT_TRUE(!drive.all_op_enabled());

  // Fault + reset_faults + clear_reset_request lifecycle
  sim.inject_drive_fault(0);
  read_sim();
  write_sim();
  read_sim();
  EXPECT_TRUE(drive.any_fault());
  EXPECT_TRUE(drive.has_drive_fault());

  drive.reset_faults();
  for (int c = 0; c < 4; ++c) {
    read_sim();
    drive.step_ds402(out);
    write_sim();
  }
  read_sim();
  EXPECT_TRUE(!drive.has_drive_fault());
  drive.clear_reset_request();
  EXPECT_TRUE(!drive.reset_requested());
}

void test_arm_motion_api_all_modes_and_edges() {
  auto params = rcs::arm::make_default_tbm_arm_parameters();
  params.offline_buffer_capacity = 512;

  rcs::arm::ArmMotion motion;
  EXPECT_TRUE(motion.init(params));
  EXPECT_EQ(motion.offline_buffer_capacity(), 512U);
  EXPECT_TRUE(!motion.is_active());
  EXPECT_TRUE(motion.is_completed());

  // apply_config preserves pre-allocated offline buffer capacity
  auto updated = params;
  updated.offline_buffer_capacity = 999999;
  updated.joints[0].limit_max_si = 1.2;
  EXPECT_EQ(motion.apply_config(updated), rcs::ErrorCode::None);
  EXPECT_EQ(motion.offline_buffer_capacity(), 512U);

  // Reject invalid targets and invalid dt_s without mutating active state
  std::array<double, rcs::kMaxJoints> target{};
  target[0] = 1.5;  // > updated 1.2 m limit
  EXPECT_EQ(motion.plan_ptp(target, 0.5), rcs::ErrorCode::LimitExceeded);
  target[0] = 0.01;
  EXPECT_EQ(motion.plan_ptp(target, 0.0), rcs::ErrorCode::InvalidCmd);
  EXPECT_EQ(motion.plan_ptp(target, 1.5), rcs::ErrorCode::InvalidCmd);
  EXPECT_EQ(motion.plan_ptp(target, 0.5, rcs::TrajectoryType::SCurve, 3),
            rcs::ErrorCode::InvalidCmd);
  rcs::arm::MotionOutput out{};
  EXPECT_EQ(motion.update(0.0, out), rcs::ErrorCode::InvalidCmd);
  EXPECT_EQ(motion.update(-0.001, out), rcs::ErrorCode::InvalidCmd);

  // 1. Sequential PTP (SCurve) to 0.01 m on P1; apply_config rejected while active
  EXPECT_EQ(motion.plan_ptp(target, 0.5, rcs::TrajectoryType::SCurve), rcs::ErrorCode::None);
  EXPECT_TRUE(motion.is_active());
  EXPECT_TRUE(!motion.is_completed());
  EXPECT_EQ(motion.apply_config(updated), rcs::ErrorCode::InvalidCmd);
  for (int i = 0; i < 2000 && motion.is_active(); ++i) {
    EXPECT_EQ(motion.update(params.cycle_time_s, out), rcs::ErrorCode::None);
  }
  EXPECT_TRUE(!motion.is_active());
  EXPECT_TRUE(motion.is_completed());
  EXPECT_NEAR(motion.cmd_pos_si()[0], 0.01, 1e-4);

  // 2. Override mode with mid-flight retarget + completion
  target[0] = 0.05;
  EXPECT_EQ(motion.plan_override(target, 0.8), rcs::ErrorCode::None);
  EXPECT_EQ(motion.active_mode(), rcs::MotionMode::Override);
  for (int i = 0; i < 150; ++i) {
    EXPECT_EQ(motion.update(params.cycle_time_s, out), rcs::ErrorCode::None);
  }
  EXPECT_TRUE(motion.is_active());
  target[0] = 0.02;
  EXPECT_EQ(motion.plan_override(target, 0.8), rcs::ErrorCode::None);
  for (int i = 0; i < 2500 && !motion.is_completed(); ++i) {
    EXPECT_EQ(motion.update(params.cycle_time_s, out), rcs::ErrorCode::None);
  }
  EXPECT_TRUE(motion.is_completed());
  EXPECT_TRUE(!motion.is_active());
  EXPECT_NEAR(motion.cmd_pos_si()[0], 0.02, 1e-4);

  // 3. FirmwareRuckig mode + mid-flight vel_scale_ratio step-down (1.0 -> 0.1)
  target[0] = 0.0;
  EXPECT_EQ(motion.plan_ruckig(target, 0.8), rcs::ErrorCode::None);
  EXPECT_EQ(motion.active_mode(), rcs::MotionMode::FirmwareRuckig);
  for (int i = 0; i < 2500 && motion.is_active(); ++i) {
    EXPECT_EQ(motion.update(params.cycle_time_s, out), rcs::ErrorCode::None);
  }
  EXPECT_TRUE(motion.is_completed());
  EXPECT_NEAR(motion.cmd_pos_si()[0], 0.0, 1e-4);

  target[0] = 0.04;
  EXPECT_EQ(motion.plan_ruckig(target, 1.0), rcs::ErrorCode::None);
  for (int i = 0; i < 250; ++i) {
    EXPECT_EQ(motion.update(params.cycle_time_s, out), rcs::ErrorCode::None);
  }
  EXPECT_TRUE(motion.is_active());
  EXPECT_EQ(motion.plan_ruckig(target, 0.1), rcs::ErrorCode::None);
  for (int i = 0; i < 6000 && motion.is_active(); ++i) {
    EXPECT_EQ(motion.update(params.cycle_time_s, out), rcs::ErrorCode::None);
    EXPECT_TRUE(std::isfinite(out.cmd_pos_si[0]) && std::isfinite(out.cmd_vel_si_s[0]));
  }
  EXPECT_TRUE(motion.is_completed());
  EXPECT_NEAR(motion.cmd_pos_si()[0], 0.04, 1e-4);

  // 3b. OnlineGroupTrajectory near-limit reversal must stay inside soft limits and resync cleanly
  {
    auto lim_params = updated;
    lim_params.joints[0].limit_min_si = 0.0;
    lim_params.joints[0].limit_max_si = 0.10;
    rcs::arm::OnlineGroupTrajectory ogt;
    ogt.init(lim_params);
    std::array<double, rcs::kMaxJoints> sp{};
    std::array<double, rcs::kMaxJoints> sv{};
    sp[0] = 0.099;
    sv[0] = 0.09;  // High velocity heading straight into limit_max_si = 0.10
    ogt.sync(sp, sv);
    std::array<double, rcs::kMaxJoints> rev_target{};
    rev_target[0] = 0.05;
    ogt.set_target(rev_target, 1.0);
    std::array<double, rcs::kMaxJoints> op{};
    std::array<double, rcs::kMaxJoints> ov{};
    bool done = false;
    for (int i = 0; i < 4000 && !done; ++i) {
      done = ogt.update(lim_params.cycle_time_s, op, ov);
      EXPECT_TRUE(!ogt.has_error());
      EXPECT_TRUE(op[0] >= lim_params.joints[0].limit_min_si - 1e-12);
      EXPECT_TRUE(op[0] <= lim_params.joints[0].limit_max_si + 1e-12);
    }
    EXPECT_TRUE(done);
    EXPECT_NEAR(op[0], 0.05, 1e-4);

    // Non-finite state triggers planner fault (has_error() == true) instead of silent hang
    sp[0] = std::numeric_limits<double>::quiet_NaN();
    ogt.sync(sp, std::array<double, rcs::kMaxJoints>{});
    ogt.set_target(rev_target, 1.0);
    (void)ogt.update(lim_params.cycle_time_s, op, ov);
    EXPECT_TRUE(ogt.has_error());
    EXPECT_TRUE(!ogt.is_active());
  }

  // Return P1 to 0.0 before Streaming tests
  motion.sync_to_actual(std::array<double, rcs::kMaxJoints>{});

  // 4. Streaming mode + stream starvation flag
  std::array<double, rcs::kMaxJoints> stream_start{};
  stream_start[0] = 0.0;
  motion.init_streaming(stream_start);
  EXPECT_EQ(motion.active_mode(), rcs::MotionMode::Streaming);
  target[0] = 0.005;
  EXPECT_EQ(motion.push_stream_target(target, 1.0), rcs::ErrorCode::None);
  for (int i = 0; i < 50; ++i) {
    EXPECT_EQ(motion.update(params.cycle_time_s, out), rcs::ErrorCode::None);
  }
  EXPECT_TRUE(out.active);
  EXPECT_NEAR(motion.cmd_pos_si()[0], 0.005, 1e-4);

  motion.set_stream_starving(true);
  EXPECT_TRUE(motion.is_stream_starving());
  motion.push_stream_target(target, 1.0);
  EXPECT_TRUE(!motion.is_stream_starving());

  // 5. Offline Buffer mode (upload, guard against mid-playback upload, completion)
  std::vector<rcs::arm::TrajectoryPointPod> buf_pts(50);
  for (std::size_t i = 0; i < buf_pts.size(); ++i) {
    buf_pts[i].joint_pos_si[0] = 0.005 + 0.005 * static_cast<double>(i + 1) / 50.0;
  }
  EXPECT_EQ(motion.load_offline_buffer(buf_pts), rcs::ErrorCode::None);
  EXPECT_EQ(motion.offline_buffer_total_points(), 50U);
  EXPECT_EQ(motion.start_offline_buffer(), rcs::ErrorCode::None);
  EXPECT_EQ(motion.begin_buffer_upload(10), rcs::ErrorCode::InvalidCmd);  // Busy in Buffer mode
  for (int i = 0; i < 100 && motion.is_active(); ++i) {
    EXPECT_EQ(motion.update(params.cycle_time_s, out), rcs::ErrorCode::None);
  }
  EXPECT_TRUE(motion.is_completed());
  EXPECT_NEAR(motion.cmd_pos_si()[0], 0.01, 2e-4);

  // 6. RingBuffer mode + clear_ring_buffer_tail + clear_ring_buffer + ring_buffer_fed
  EXPECT_EQ(motion.start_ring_buffer(), rcs::ErrorCode::InvalidCmd);  // Empty
  std::vector<rcs::arm::TrajectoryPointPod> rb_pts(20);
  for (std::size_t i = 0; i < rb_pts.size(); ++i) {
    rb_pts[i].joint_pos_si[0] = 0.01 + 0.005 * static_cast<double>(i + 1) / 20.0;
  }
  EXPECT_EQ(motion.append_ring_buffer(rb_pts), rcs::ErrorCode::None);
  EXPECT_EQ(motion.ring_buffer_count(), 20U);
  motion.clear_ring_buffer_tail(5);
  EXPECT_EQ(motion.ring_buffer_count(), 5U);
  motion.clear_ring_buffer();
  EXPECT_EQ(motion.ring_buffer_count(), 0U);

  EXPECT_EQ(motion.append_ring_buffer(rb_pts), rcs::ErrorCode::None);
  EXPECT_EQ(motion.start_ring_buffer(), rcs::ErrorCode::None);
  bool saw_fed = false;
  for (int i = 0; i < 200 && motion.is_active(); ++i) {
    EXPECT_EQ(motion.update(params.cycle_time_s, out), rcs::ErrorCode::None);
    if (out.ring_buffer_fed) {
      saw_fed = true;
    }
  }
  EXPECT_TRUE(saw_fed);
  EXPECT_TRUE(motion.is_completed());
  EXPECT_EQ(motion.ring_buffer_count(), 0U);
  EXPECT_NEAR(motion.cmd_pos_si()[0], 0.015, 2e-4);

  // 7. sync_to_actual resets state cleanly; NaN in init_streaming / sync_to_actual does not poison
  std::array<double, rcs::kMaxJoints> actual{};
  actual[0] = 0.25;
  motion.sync_to_actual(actual);
  EXPECT_NEAR(motion.cmd_pos_si()[0], 0.25, 1e-12);
  EXPECT_TRUE(!motion.is_active());
  EXPECT_TRUE(motion.is_completed());

  std::array<double, rcs::kMaxJoints> nan_pos{};
  nan_pos[0] = std::numeric_limits<double>::quiet_NaN();
  motion.init_streaming(nan_pos);
  EXPECT_TRUE(std::isfinite(motion.cmd_pos_si()[0]));
  EXPECT_NEAR(motion.cmd_pos_si()[0], 0.25, 1e-12);
  motion.sync_to_actual(nan_pos);
  EXPECT_TRUE(std::isfinite(motion.cmd_pos_si()[0]));
  EXPECT_NEAR(motion.cmd_pos_si()[0], 0.25, 1e-12);

  // Failed update() preserves current cmd_pos_si instead of zeroing out.cmd_pos_si
  EXPECT_EQ(motion.update(-0.001, out), rcs::ErrorCode::InvalidCmd);
  EXPECT_NEAR(out.cmd_pos_si[0], 0.25, 1e-12);

  // 8. Atomic load_offline_buffer: failed upload must preserve previously loaded valid trajectory
  std::vector<rcs::arm::TrajectoryPointPod> good_buf(10);
  for (std::size_t i = 0; i < good_buf.size(); ++i) {
    good_buf[i].joint_pos_si[0] = 0.25 + 0.001 * static_cast<double>(i + 1);
  }
  EXPECT_EQ(motion.load_offline_buffer(good_buf), rcs::ErrorCode::None);
  std::vector<rcs::arm::TrajectoryPointPod> bad_buf(1);
  bad_buf[0].joint_pos_si[0] = 99.0;  // LimitExceeded
  EXPECT_EQ(motion.load_offline_buffer(bad_buf), rcs::ErrorCode::LimitExceeded);
  EXPECT_EQ(motion.offline_buffer_total_points(), 10U);
  EXPECT_EQ(motion.start_offline_buffer(), rcs::ErrorCode::None);
  motion.hold_current_position(true);

  // 9. out.active must stay true while slewing to a large Buffer jump even after buffer end-hold
  std::vector<rcs::arm::TrajectoryPointPod> jump_buf(1);
  jump_buf[0].joint_pos_si[0] = 0.30;  // 5 cm jump -> slews for ~500 ms
  EXPECT_EQ(motion.load_offline_buffer(jump_buf), rcs::ErrorCode::None);
  EXPECT_EQ(motion.start_offline_buffer(), rcs::ErrorCode::None);
  for (int i = 0; i < 12; ++i) {
    EXPECT_EQ(motion.update(params.cycle_time_s, out), rcs::ErrorCode::None);
  }
  EXPECT_TRUE(motion.is_active());
  EXPECT_TRUE(out.active);
  EXPECT_TRUE(!out.completed);
  motion.hold_current_position(true);

  // 10. apply_config clears stale offline/ring buffers when num_joints or soft limits change
  EXPECT_EQ(motion.append_ring_buffer(good_buf), rcs::ErrorCode::None);
  EXPECT_EQ(motion.offline_buffer_total_points(), 1U);
  EXPECT_EQ(motion.ring_buffer_count(), 10U);
  auto changed_dof = updated;
  changed_dof.num_joints = 4;
  changed_dof.joints[0].limit_max_si = 0.5;
  EXPECT_EQ(motion.apply_config(changed_dof), rcs::ErrorCode::None);
  EXPECT_EQ(motion.offline_buffer_capacity(), 512U);
  EXPECT_EQ(motion.offline_buffer_total_points(), 0U);
  EXPECT_EQ(motion.ring_buffer_count(), 0U);
  EXPECT_EQ(motion.start_offline_buffer(), rcs::ErrorCode::InvalidCmd);
  EXPECT_EQ(motion.start_ring_buffer(), rcs::ErrorCode::InvalidCmd);

  // 11. Uninitialized ArmMotion guards & init(capacity=0) clears previous offline buffer storage
  rcs::arm::ArmMotion uninit_motion;
  EXPECT_EQ(uninit_motion.begin_buffer_upload(10), rcs::ErrorCode::InvalidCmd);
  EXPECT_EQ(uninit_motion.start_offline_buffer(), rcs::ErrorCode::InvalidCmd);
  EXPECT_EQ(uninit_motion.start_ring_buffer(), rcs::ErrorCode::InvalidCmd);

  auto zero_cap = params;
  zero_cap.offline_buffer_capacity = 0;
  EXPECT_TRUE(motion.init(zero_cap));
  EXPECT_EQ(motion.offline_buffer_capacity(), 0U);
  EXPECT_EQ(motion.offline_buffer_total_points(), 0U);
}

void test_gripper_drive_api_direct() {
  rcs::gripper::GripperDrive drive;
  drive.init();

  rcs::hal::SimMaster sim;
  EXPECT_TRUE(sim.init(1));
  sim.set_gripper_position_pulses(0, -100000);
  sim.set_gripper_position_pulses(1, -200000);
  sim.set_gripper_cst_gain(2);

  std::array<rcs::hal::DriveInput, rcs::kNumGripperJaws> in{};
  std::array<rcs::hal::DriveOutput, rcs::kNumGripperJaws> out{};
  auto step = [&]() {
    (void)sim.cycle_receive();
    for (std::size_t i = 0; i < rcs::kNumGripperJaws; ++i) {
      in[i] = sim.gripper_input(i);
    }
    drive.read_feedback(in);
    drive.write_outputs(out);
    for (std::size_t i = 0; i < rcs::kNumGripperJaws; ++i) {
      sim.gripper_output(i) = out[i];
    }
    sim.cycle_send();
  };

  // Torque is clamped to +/-kMaxTorquePermil and NEVER emitted while not OperationEnabled
  drive.set_torque(5000, -5000);
  EXPECT_EQ(drive.target_torque_permil(0), rcs::gripper::kMaxTorquePermil);
  EXPECT_EQ(drive.target_torque_permil(1), -rcs::gripper::kMaxTorquePermil);
  step();
  EXPECT_TRUE(!drive.all_ready());
  EXPECT_EQ(out[0].target_torque_permil, 0);
  EXPECT_EQ(out[1].target_torque_permil, 0);
  EXPECT_EQ(drive.actual_pos_pulses(0), -100000);
  EXPECT_EQ(drive.actual_pos_pulses(1), -200000);
  EXPECT_EQ(drive.actual_pos_pulses(99), 0);  // Out-of-bounds safe default

  // Enable both jaws and verify asymmetric CST torque output
  drive.enable_all();
  for (int c = 0; c < 5; ++c) {
    step();
  }
  EXPECT_TRUE(drive.all_ready());
  drive.set_torque(750, 0);
  step();
  EXPECT_EQ(out[0].op_mode, static_cast<int8_t>(rcs::hal::OpMode::CyclicSyncTorque));
  EXPECT_EQ(out[0].target_torque_permil, 750);
  EXPECT_EQ(out[1].target_torque_permil, 0);

  // QuickStop immediately zeroes torque and emits QuickStop control word
  drive.quick_stop_all();
  step();
  EXPECT_EQ(out[0].control_word, static_cast<uint16_t>(rcs::hal::Ds402Command::QuickStop));
  EXPECT_EQ(out[0].target_torque_permil, 0);
  EXPECT_EQ(out[1].target_torque_permil, 0);

  // Offline jaw detection must also latch stored torque to zero (no stale torque survival)
  drive.set_torque(600, 600);
  sim.set_gripper_online(1, false);
  step();
  EXPECT_TRUE(drive.any_offline());
  EXPECT_TRUE(drive.has_drive_fault());
  EXPECT_TRUE(!drive.all_ready());
  EXPECT_EQ(drive.target_torque_permil(0), 0);
  EXPECT_EQ(drive.target_torque_permil(1), 0);
  EXPECT_EQ(drive.op_mode_display(0), rcs::hal::OpMode::CyclicSyncTorque);

  // Recover online + fault reset
  sim.set_gripper_online(1, true);
  sim.inject_gripper_fault(0);
  step();
  step();
  EXPECT_TRUE(drive.any_fault());
  drive.reset_faults();
  for (int c = 0; c < 4; ++c) {
    step();
  }
  EXPECT_TRUE(!drive.has_drive_fault());
  drive.clear_reset_request();
  drive.disable_all();
  step();
  EXPECT_EQ(out[0].target_torque_permil, 0);
}

void test_decoupled_motion_plus_drive_dynamics_ff_composition() {
  // Demonstrates future Pinocchio dynamics torque-feedforward composition:
  // ArmMotion produces (cmd_pos_si, cmd_vel_si_s) -> dynamics computes torque_ff_si -> ArmDrive writes PDOs.
  const auto params = rcs::arm::make_default_tbm_arm_parameters();
  rcs::hal::SimMaster sim;
  EXPECT_TRUE(sim.init(params.num_joints));
  for (std::size_t i = 0; i < params.num_joints; ++i) {
    sim.set_initial_position_pulses(i, params.joints[i].si_to_pulses(0.0));
  }

  rcs::arm::ArmDrive drive;
  rcs::arm::ArmMotion motion;
  EXPECT_TRUE(drive.init(params));
  EXPECT_TRUE(motion.init(params));

  std::array<rcs::hal::DriveInput, rcs::kMaxJoints> in{};
  std::array<rcs::hal::DriveOutput, rcs::kMaxJoints> out{};

  drive.enable_all();
  for (int c = 0; c < 5; ++c) {
    (void)sim.cycle_receive();
    for (std::size_t i = 0; i < params.num_joints; ++i) {
      in[i] = sim.drive_input(i);
    }
    drive.read_feedback(in);
    motion.sync_to_actual(drive.actual_pos_si());
    drive.step_ds402(out);
    for (std::size_t i = 0; i < params.num_joints; ++i) {
      sim.drive_output(i) = out[i];
    }
    sim.cycle_send();
  }
  EXPECT_TRUE(drive.all_op_enabled());

  std::array<double, rcs::kMaxJoints> goal{};
  goal[0] = 0.01;
  goal[1] = 0.02;
  EXPECT_EQ(motion.plan_ptp(goal, 0.5, rcs::TrajectoryType::SCurve), rcs::ErrorCode::None);

  bool saw_nonzero_ff = false;
  for (int c = 0; c < 2000 && motion.is_active(); ++c) {
    (void)sim.cycle_receive();
    for (std::size_t i = 0; i < params.num_joints; ++i) {
      in[i] = sim.drive_input(i);
    }
    drive.read_feedback(in);

    rcs::arm::MotionOutput m_out{};
    EXPECT_EQ(motion.update(params.cycle_time_s, m_out), rcs::ErrorCode::None);

    // Synthetic Pinocchio-like gravity + viscous feedforward torque
    std::array<double, rcs::kMaxJoints> torque_ff_si{};
    torque_ff_si[1] = 327.2 * std::cos(m_out.cmd_pos_si[1]);  // ~100 per-mil gravity compensation

    EXPECT_EQ(drive.write_all_joints(m_out.cmd_pos_si, out, &m_out.cmd_vel_si_s, &torque_ff_si),
              rcs::ErrorCode::None);
    if (out[1].target_torque_permil != 0 && out[1].target_vel_pulses_s != 0) {
      saw_nonzero_ff = true;
    }

    for (std::size_t i = 0; i < params.num_joints; ++i) {
      sim.drive_output(i) = out[i];
    }
    sim.cycle_send();
  }

  EXPECT_TRUE(motion.is_completed());
  EXPECT_TRUE(saw_nonzero_ff);
  EXPECT_NEAR(drive.actual_pos_si()[0], 0.01, 2e-4);
  EXPECT_NEAR(drive.actual_pos_si()[1], 0.02, 2e-4);

  // Verify ArmController allows immediate apply_config right after Disable from Moving
  rcs::arm::ArmController ctrl;
  EXPECT_TRUE(ctrl.init(params));
  uint64_t now_ns = 1'000'000'000ULL;
  rcs::arm::ArmCommandPod en_cmd{};
  en_cmd.action = rcs::arm::ArmAction::Enable;
  EXPECT_EQ(ctrl.apply_command(en_cmd, now_ns), rcs::ErrorCode::None);
  for (int c = 0; c < 5; ++c) {
    now_ns += 1'000'000ULL;
    (void)sim.cycle_receive();
    for (std::size_t i = 0; i < params.num_joints; ++i) {
      in[i] = sim.drive_input(i);
    }
    ctrl.cycle_update(now_ns, rcs::ClockDomain::Sim, in, out);
    for (std::size_t i = 0; i < params.num_joints; ++i) {
      sim.drive_output(i) = out[i];
    }
    sim.cycle_send();
  }
  EXPECT_EQ(ctrl.state(), rcs::ArmState::Idle);
  rcs::arm::ArmCommandPod mv_cmd{};
  mv_cmd.action = rcs::arm::ArmAction::Move;
  mv_cmd.target_pos_si[0] = 0.05;
  mv_cmd.vel_scale_ratio = 0.5;
  EXPECT_EQ(ctrl.apply_command(mv_cmd, now_ns), rcs::ErrorCode::None);
  EXPECT_EQ(ctrl.state(), rcs::ArmState::Moving);
  rcs::arm::ArmCommandPod dis_cmd{};
  dis_cmd.action = rcs::arm::ArmAction::Disable;
  EXPECT_EQ(ctrl.apply_command(dis_cmd, now_ns), rcs::ErrorCode::None);
  EXPECT_EQ(ctrl.state(), rcs::ArmState::Disabled);
  auto next_params = params;
  next_params.joints[0].limit_max_si = 1.8;
  next_params.cycle_time_s = 0.002;
  next_params.indicator_blink_hz = 50.0;  // half-period = 0.01 s -> 5 ticks at 2 ms cycle
  EXPECT_EQ(ctrl.apply_config(next_params), rcs::ErrorCode::None);
  EXPECT_NEAR(ctrl.parameters().cycle_time_s, 0.002, 1e-12);
}

void test_mixed_mode_transitions_and_rt_zero_alloc() {
#if defined(RCS_ENABLE_RT_ALLOC_TRAP)
  // Self-verify that the global operator new trap is genuinely active under this build.
  {
    const uint64_t probe_before = g_rt_alloc_count.load(std::memory_order_relaxed);
    {
      RtNoAllocScope probe_guard;
      void* probe_mem = ::operator new(16);
      ::operator delete(probe_mem);
    }
    const uint64_t probe_after = g_rt_alloc_count.load(std::memory_order_relaxed);
    EXPECT_TRUE(probe_after > probe_before);
  }
#endif

  // 1. Closed-loop mixed-mode CSP -> CSV -> CST -> sync_to_actual -> CSP on SimMaster
  const auto params = rcs::arm::make_default_tbm_arm_parameters();
  rcs::hal::SimMaster sim;
  EXPECT_TRUE(sim.init(params.num_joints));
  for (std::size_t i = 0; i < params.num_joints; ++i) {
    sim.set_initial_position_pulses(i, params.joints[i].si_to_pulses(0.0));
  }

  rcs::arm::ArmDrive drive;
  rcs::arm::ArmMotion motion;
  rcs::arm::ArmController arm_ctrl;
  rcs::gripper::GripperDrive grip_drive;
  rcs::gripper::GripperController grip_ctrl;
  EXPECT_TRUE(drive.init(params));
  EXPECT_TRUE(motion.init(params));
  EXPECT_TRUE(arm_ctrl.init(params));
  grip_drive.init();
  EXPECT_TRUE(grip_ctrl.init());

  std::array<rcs::hal::DriveInput, rcs::kMaxJoints> in{};
  std::array<rcs::hal::DriveOutput, rcs::kMaxJoints> out{};
  std::array<rcs::hal::DriveInput, rcs::kNumGripperJaws> gin{};
  std::array<rcs::hal::DriveOutput, rcs::kNumGripperJaws> gout{};

  auto read_arm = [&]() {
    (void)sim.cycle_receive();
    for (std::size_t i = 0; i < params.num_joints; ++i) {
      in[i] = sim.drive_input(i);
    }
    drive.read_feedback(in);
  };
  auto send_arm = [&]() {
    for (std::size_t i = 0; i < params.num_joints; ++i) {
      sim.drive_output(i) = out[i];
    }
    sim.cycle_send();
  };

  // Audit EVERY [RT] path under RtNoAllocScope to prove zero heap allocations at runtime.
  const uint64_t alloc_before = g_rt_alloc_count.load(std::memory_order_relaxed);
  {
    RtNoAllocScope rt_guard;

    // Enable in CSP
    drive.enable_all();
    for (int c = 0; c < 5; ++c) {
      read_arm();
      motion.sync_to_actual(drive.actual_pos_si());
      drive.step_ds402(out);
      send_arm();
    }
    read_arm();
    EXPECT_TRUE(drive.all_op_enabled());
    EXPECT_TRUE(drive.all_op_modes_matched());

    // Switch joint 0 to CSV and drive at +0.05 m/s for 20 ms (~1 mm)
    EXPECT_EQ(drive.set_joint_op_mode(0, rcs::hal::OpMode::CyclicSyncVelocity),
              rcs::ErrorCode::None);
    std::array<double, rcs::kMaxJoints> vel_cmd{};
    vel_cmd[0] = 0.05;
    for (int c = 0; c < 20; ++c) {
      read_arm();
      EXPECT_EQ(drive.write_all_joints(motion.cmd_pos_si(), out, &vel_cmd, nullptr),
                rcs::ErrorCode::None);
      send_arm();
    }
    read_arm();
    EXPECT_TRUE(drive.all_op_modes_matched());
    EXPECT_EQ(drive.op_mode_display(0), rcs::hal::OpMode::CyclicSyncVelocity);
    const double pos_after_csv = drive.actual_pos_si()[0];
    EXPECT_TRUE(pos_after_csv > 0.0005);

    // Switch joint 0 to CST and apply positive effort for 10 cycles
    EXPECT_EQ(drive.set_joint_op_mode(0, rcs::hal::OpMode::CyclicSyncTorque), rcs::ErrorCode::None);
    std::array<double, rcs::kMaxJoints> torque_cmd{};
    torque_cmd[0] = 7508.4;  // 10% of 75084 N -> -100 per-mil (dir=-1 -> moves +pos in sim)
    for (int c = 0; c < 10; ++c) {
      read_arm();
      EXPECT_EQ(drive.write_all_joints(motion.cmd_pos_si(), out, nullptr, &torque_cmd),
                rcs::ErrorCode::None);
      send_arm();
    }
    read_arm();
    EXPECT_TRUE(drive.all_op_modes_matched());
    EXPECT_EQ(drive.op_mode_display(0), rcs::hal::OpMode::CyclicSyncTorque);
    const double pos_after_cst = drive.actual_pos_si()[0];
    EXPECT_TRUE(pos_after_cst > pos_after_csv);

    // Safe CST -> CSP handoff: sync_to_actual before switching back to CSP -> zero jump / no fault
    motion.sync_to_actual(drive.actual_pos_si());
    EXPECT_EQ(drive.set_joint_op_mode(0, rcs::hal::OpMode::CyclicSyncPosition),
              rcs::ErrorCode::None);
    std::array<double, rcs::kMaxJoints> back_goal{};
    back_goal[0] = 0.0;
    EXPECT_EQ(motion.plan_ptp(back_goal, 0.5, rcs::TrajectoryType::SCurve), rcs::ErrorCode::None);
    for (int c = 0; c < 1000 && motion.is_active(); ++c) {
      read_arm();
      rcs::arm::MotionOutput mo{};
      EXPECT_EQ(motion.update(params.cycle_time_s, mo), rcs::ErrorCode::None);
      EXPECT_EQ(drive.write_all_joints(mo.cmd_pos_si, out), rcs::ErrorCode::None);
      send_arm();
    }
    read_arm();
    EXPECT_TRUE(motion.is_completed());
    EXPECT_TRUE(drive.all_op_modes_matched());
    EXPECT_NEAR(drive.actual_pos_si()[0], 0.0, 2e-4);

    // Exercise FirmwareRuckig & Override mid-flight retarget + vel_scale step-down under zero-alloc trap
    std::array<double, rcs::kMaxJoints> ruckig_goal{};
    ruckig_goal[0] = 0.02;
    EXPECT_EQ(motion.plan_ruckig(ruckig_goal, 1.0), rcs::ErrorCode::None);
    for (int c = 0; c < 150; ++c) {
      rcs::arm::MotionOutput mo{};
      EXPECT_EQ(motion.update(params.cycle_time_s, mo), rcs::ErrorCode::None);
    }
    ruckig_goal[0] = 0.0;
    EXPECT_EQ(motion.plan_override(ruckig_goal, 0.2), rcs::ErrorCode::None);
    for (int c = 0; c < 3000 && motion.is_active(); ++c) {
      rcs::arm::MotionOutput mo{};
      EXPECT_EQ(motion.update(params.cycle_time_s, mo), rcs::ErrorCode::None);
    }
    EXPECT_TRUE(motion.is_completed());
    EXPECT_NEAR(motion.cmd_pos_si()[0], 0.0, 1e-4);

    // Also exercise ArmController, GripperDrive, GripperController [RT] paths under zero-alloc trap
    uint64_t now_ns = 1'000'000'000ULL;
    rcs::arm::ArmCommandPod cmd{};
    cmd.action = rcs::arm::ArmAction::Enable;
    EXPECT_EQ(arm_ctrl.apply_command(cmd, now_ns), rcs::ErrorCode::None);
    arm_ctrl.cycle_update(now_ns, rcs::ClockDomain::Sim, in, out);

    for (std::size_t i = 0; i < rcs::kNumGripperJaws; ++i) {
      gin[i] = sim.gripper_input(i);
    }
    grip_drive.enable_all();
    grip_drive.read_feedback(gin);
    grip_drive.set_torque(500, 500);
    grip_drive.write_outputs(gout);

    rcs::gripper::GripperCommandPod gcmd{};
    gcmd.action = rcs::gripper::GripperAction::Enable;
    EXPECT_EQ(grip_ctrl.apply_command(gcmd), rcs::ErrorCode::None);
    grip_ctrl.cycle_update(now_ns, rcs::ClockDomain::Sim, gin, gout);
  }
  const uint64_t alloc_after = g_rt_alloc_count.load(std::memory_order_relaxed);
  EXPECT_EQ(alloc_after - alloc_before, 0ULL);
}

void test_real_hardware_bringup_safety_fixes() {
  // 1. Ds402Axis FaultReset pulse width: immediate rising edge on cycle 0, held 50 ms high / 50 ms low
  rcs::hal::Ds402Axis axis;
  rcs::hal::DriveInput fault_in{};
  fault_in.online = true;
  fault_in.status_word = 0x0008U;  // Fault
  fault_in.actual_pos_pulses = 12345;
  rcs::hal::DriveOutput out{};
  for (uint16_t c = 0; c < rcs::hal::Ds402Axis::kFaultResetHalfPeriodCycles; ++c) {
    axis.step(fault_in, false, true, false, out);
    EXPECT_EQ(out.control_word, static_cast<uint16_t>(rcs::hal::Ds402Command::FaultReset));
    EXPECT_EQ(out.target_pos_pulses, 12345);
  }
  for (uint16_t c = 0; c < rcs::hal::Ds402Axis::kFaultResetHalfPeriodCycles; ++c) {
    axis.step(fault_in, false, true, false, out);
    EXPECT_EQ(out.control_word, static_cast<uint16_t>(rcs::hal::Ds402Command::DisableVoltage));
  }
  axis.step(fault_in, false, true, false, out);
  EXPECT_EQ(out.control_word, static_cast<uint16_t>(rcs::hal::Ds402Command::FaultReset));

  // 2. ArmDrive::apply_config growing num_joints must mark any_offline until read_feedback confirms
  auto params2 = rcs::arm::make_default_tbm_arm_parameters();
  params2.num_joints = 2;
  rcs::arm::ArmDrive drive;
  EXPECT_TRUE(drive.init(params2));
  std::array<rcs::hal::DriveInput, rcs::kMaxJoints> inputs{};
  inputs[0].online = true;
  inputs[0].status_word = 0x0040U;
  inputs[1].online = true;
  inputs[1].status_word = 0x0027U;  // OperationEnabled
  drive.read_feedback(inputs);
  EXPECT_TRUE(!drive.any_offline());
  EXPECT_TRUE(!drive.all_op_enabled());
  EXPECT_TRUE(drive.any_op_enabled());

  auto params3 = params2;
  params3.num_joints = 3;
  EXPECT_EQ(drive.apply_config(params3), rcs::ErrorCode::None);
  EXPECT_TRUE(drive.any_offline());

  // 3. Starting slightly outside soft limits in Sequential & FirmwareRuckig must slew smoothly
  //    back inside limits without a 1 ms boundary teleport jump
  rcs::arm::ArmMotion motion;
  EXPECT_TRUE(motion.init(params2));
  std::array<double, rcs::kMaxJoints> oob_start{};
  oob_start[0] = -0.02;  // 2 cm below P1 limit_min_si = 0.0
  oob_start[1] = 0.0;
  motion.sync_to_actual(oob_start);

  std::array<double, rcs::kMaxJoints> in_goal{};
  in_goal[0] = 0.01;
  in_goal[1] = 0.0;
  EXPECT_EQ(motion.plan_ptp(in_goal, 0.5, rcs::TrajectoryType::SCurve, 2), rcs::ErrorCode::None);
  const double max_step_p1 = params2.joints[0].max_vel_si_s() * params2.cycle_time_s + 1e-9;
  double prev_p1 = oob_start[0];
  for (int c = 0; c < 1500 && motion.is_active(); ++c) {
    rcs::arm::MotionOutput mo{};
    EXPECT_EQ(motion.update(params2.cycle_time_s, mo), rcs::ErrorCode::None);
    EXPECT_TRUE(std::abs(mo.cmd_pos_si[0] - prev_p1) <= max_step_p1);
    EXPECT_TRUE(mo.cmd_pos_si[0] >= prev_p1 - 1e-9);
    prev_p1 = mo.cmd_pos_si[0];
  }
  EXPECT_TRUE(motion.is_completed());
  EXPECT_NEAR(motion.cmd_pos_si()[0], 0.01, 1e-4);

  // Same check for FirmwareRuckig (online trajectory)
  motion.sync_to_actual(oob_start);
  EXPECT_EQ(motion.plan_ruckig(in_goal, 0.5, 2), rcs::ErrorCode::None);
  prev_p1 = oob_start[0];
  for (int c = 0; c < 2000 && motion.is_active(); ++c) {
    rcs::arm::MotionOutput mo{};
    EXPECT_EQ(motion.update(params2.cycle_time_s, mo), rcs::ErrorCode::None);
    EXPECT_TRUE(std::abs(mo.cmd_pos_si[0] - prev_p1) <= max_step_p1);
    prev_p1 = mo.cmd_pos_si[0];
  }
  EXPECT_TRUE(motion.is_completed());
  EXPECT_NEAR(motion.cmd_pos_si()[0], 0.01, 1e-4);
}

}  // namespace

int main() {
  test_joint_param_si_drive_conversions();
  test_arm_drive_api_modes_feedforward_and_safety();
  test_arm_motion_api_all_modes_and_edges();
  test_gripper_drive_api_direct();
  test_decoupled_motion_plus_drive_dynamics_ff_composition();
  test_mixed_mode_transitions_and_rt_zero_alloc();
  test_real_hardware_bringup_safety_fixes();

  if (g_failures > 0) {
    std::cerr << "test_drive_and_motion FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_drive_and_motion PASSED.\n";
  return 0;
}
