#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <vector>

#include "core/types.hpp"
#include "hardware/sim_master.hpp"
#include "modules/arm/arm_controller.hpp"
#include "modules/arm/arm_indicator.hpp"
#include "modules/arm/joint_config.hpp"
#include "modules/arm/trajectory_buffer.hpp"
#include "modules/arm/trajectory_profile.hpp"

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

struct ArmHarness {
  rcs::arm::ArmController arm;
  uint64_t now_ns = 1'000'000'000ULL;
  rcs::hal::SimMaster master;
  rcs::arm::ArmParameters params = rcs::arm::make_default_tbm_arm_parameters();
  std::array<rcs::hal::DriveOutput, rcs::kMaxJoints> last_outputs{};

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
    for (uint32_t c = 0; c < count; ++c) {
      now_ns += 1'000'000ULL;
      (void)master.cycle_receive();
      for (std::size_t i = 0; i < params.num_joints; ++i) {
        in[i] = master.drive_input(i);
      }
      arm.cycle_update(now_ns, rcs::ClockDomain::Sim, in, last_outputs);
      for (std::size_t i = 0; i < params.num_joints; ++i) {
        master.drive_output(i) = last_outputs[i];
      }
      master.cycle_send();
    }
  }

  bool enable_to_idle() {
    rcs::arm::ArmCommandPod en{};
    en.action = rcs::arm::ArmAction::Enable;
    if (arm.apply_command(en, now_ns) != rcs::ErrorCode::None) {
      return false;
    }
    step_cycles(5);
    return arm.state() == rcs::ArmState::Idle;
  }
};

void test_trapezoidal_and_scurve_profiles() {
  // 1. Trapezoidal: cruise + rescale + negative direction
  rcs::arm::TrapezoidalProfile trap;
  trap.plan(0.0, 1.0, 0.5, 1.0, 1.0, 0.0);
  EXPECT_NEAR(trap.total_time_s(), 2.5, 1e-9);
  double p = 0.0;
  double v = 0.0;
  trap.evaluate(0.0, p, v);
  EXPECT_NEAR(p, 0.0, 1e-12);
  trap.evaluate(1.25, p, v);
  EXPECT_NEAR(p, 0.5, 1e-9);
  EXPECT_NEAR(v, 0.5, 1e-9);
  trap.evaluate(2.5, p, v);
  EXPECT_NEAR(p, 1.0, 1e-12);
  EXPECT_NEAR(v, 0.0, 1e-12);

  // Rescaling total time doubles duration and halves peak velocity while preserving endpoint.
  trap.rescale_time(5.0);
  EXPECT_NEAR(trap.total_time_s(), 5.0, 1e-9);
  trap.evaluate(2.5, p, v);
  EXPECT_NEAR(p, 0.5, 1e-9);
  EXPECT_NEAR(v, 0.25, 1e-9);
  trap.evaluate(5.0, p, v);
  EXPECT_NEAR(p, 1.0, 1e-12);

  // 2. S-Curve: verify all 4 regimes for C2 continuity and exact endpoint arrival
  struct SCurveCase {
    double start;
    double end;
    double vmax;
    double amax;
    double jmax;
  };
  const std::array<SCurveCase, 4> cases = {{
      {0.0, 1.0, 0.4, 1.0, 10.0},    // Full 7-segment with cruise + const accel
      {0.2, -0.5, 0.05, 1.0, 10.0},  // Cruise without reaching amax (negative dir)
      {0.0, 0.05, 2.0, 1.0, 10.0},   // Triangular with const accel (no cruise)
      {0.0, 0.0005, 1.0, 1.0, 5.0},  // Pure 4-segment short jerk-limited move
  }};

  for (const auto& tc : cases) {
    rcs::arm::SCurveProfile sc;
    sc.plan(tc.start, tc.end, tc.vmax, tc.amax, tc.amax, tc.jmax, 0.0);
    const double total_t = sc.total_time_s();
    EXPECT_TRUE(total_t > 0.0);

    double prev_p = tc.start;
    double prev_v = 0.0;
    const double dt = 0.001;
    const int steps = static_cast<int>(std::ceil(total_t / dt)) + 2;
    for (int k = 1; k <= steps; ++k) {
      const double t = k * dt;
      sc.evaluate(t, p, v);
      EXPECT_TRUE(std::isfinite(p) && std::isfinite(v));
      // Velocity stays within vmax (+ numerical slack)
      EXPECT_TRUE(std::abs(v) <= tc.vmax + 1e-6);
      // Acceleration stays within amax (+ discretization slack)
      const double a_fd = (v - prev_v) / dt;
      EXPECT_TRUE(std::abs(a_fd) <= tc.amax + 1e-3);
      // Position moves monotonically toward target
      const double dir = (tc.end >= tc.start) ? 1.0 : -1.0;
      EXPECT_TRUE((p - prev_p) * dir >= -1e-12);
      prev_p = p;
      prev_v = v;
    }
    EXPECT_NEAR(prev_p, tc.end, 1e-9);
    EXPECT_NEAR(prev_v, 0.0, 1e-9);

    // Verify S-Curve time rescaling preserves exact endpoint and continuity
    sc.rescale_time(total_t * 1.5);
    EXPECT_NEAR(sc.total_time_s(), total_t * 1.5, 1e-9);
    sc.evaluate(total_t * 1.5, p, v);
    EXPECT_NEAR(p, tc.end, 1e-9);
    EXPECT_NEAR(v, 0.0, 1e-9);
    sc.evaluate(total_t * 0.75, p, v);
    EXPECT_NEAR(p, 0.5 * (tc.start + tc.end), 1e-6);
  }

  // 3. Non-zero start velocity edge cases (overshoot braking, v0 > vmax, velocity reversal)
  struct NonZeroV0Case {
    double start;
    double end;
    double vmax;
    double amax;
    double dmax;
    double v0;
  };
  const std::array<NonZeroV0Case, 4> v0_cases = {{
      {0.0, 0.01, 2.0, 2.0, 2.0, 1.0},    // Overshoot unavoidable (stop_dist=0.25 > 0.01)
      {0.0, 2.0, 1.0, 2.0, 2.0, 1.5},     // v0 > vmax, stops within distance
      {0.0, 0.5, 1.0, 2.0, 2.0, -0.8},    // Velocity reversal (moving away from target)
      {0.5, 0.5, 1.0, 2.0, 2.0, -0.6},    // Zero displacement with non-zero start velocity
  }};
  for (const auto& tc : v0_cases) {
    rcs::arm::TrapezoidalProfile tp;
    tp.plan(tc.start, tc.end, tc.vmax, tc.amax, tc.dmax, tc.v0);
    const double total_t = tp.total_time_s();
    EXPECT_TRUE(total_t > 0.0);

    double prev_p = tc.start;
    double prev_v = tc.v0;
    const double dt = 0.001;
    const double v_bound = std::max(tc.vmax, std::abs(tc.v0)) + 1e-3;
    const int steps = static_cast<int>(std::ceil(total_t / dt)) + 2;
    for (int k = 1; k <= steps; ++k) {
      tp.evaluate(k * dt, p, v);
      EXPECT_TRUE(std::isfinite(p) && std::isfinite(v));
      EXPECT_TRUE(std::abs(p - prev_p) <= v_bound * dt + 1e-6);
      EXPECT_TRUE(std::abs(v - prev_v) <= std::max(tc.amax, tc.dmax) * dt + 1e-4);
      prev_p = p;
      prev_v = v;
    }
    EXPECT_NEAR(prev_p, tc.end, 1e-9);
    EXPECT_NEAR(prev_v, 0.0, 1e-9);
  }
}

void test_synchronized_ptp_and_dynamic_max_motor_speed() {
  ArmHarness h;
  EXPECT_TRUE(h.init());
  EXPECT_TRUE(h.enable_to_idle());

  // Command synchronized S-Curve move on P1 (0.02 m) and J1 (0.01 rad)
  rcs::arm::ArmCommandPod move{};
  move.action = rcs::arm::ArmAction::Move;
  move.mode = rcs::MotionMode::Sequential;
  move.traj_type = rcs::TrajectoryType::SCurve;
  move.target_pos_si[0] = 0.02;
  move.target_pos_si[1] = 0.01;
  move.vel_scale_ratio = 0.5;
  EXPECT_EQ(h.arm.apply_command(move, h.now_ns), rcs::ErrorCode::None);

  bool saw_dynamic_speed_increase = false;
  for (int batch = 0; batch < 15 && h.arm.state() == rcs::ArmState::Moving; ++batch) {
    h.arm.feed_heartbeat(h.now_ns);
    h.step_cycles(100);
    if (h.last_outputs[0].max_motor_speed_rpm >= static_cast<uint32_t>(h.params.motor_min_speed_rpm)) {
      saw_dynamic_speed_increase = true;
    }
  }
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Idle);
  EXPECT_TRUE(saw_dynamic_speed_increase);
  EXPECT_NEAR(h.arm.feedback().actual_pos_si[0], 0.02, 1e-4);
  EXPECT_NEAR(h.arm.feedback().actual_pos_si[1], 0.01, 1e-4);

  // Unit-check dynamic MaxMotorSpeed computation directly at boundary values
  const auto& j0 = h.params.joints[0];
  EXPECT_EQ(j0.compute_max_motor_speed_rpm(1000, 1000, 30.0, 6000.0, 1.0), 30U);
  EXPECT_EQ(j0.compute_max_motor_speed_rpm(std::numeric_limits<int32_t>::max(),
                                           std::numeric_limits<int32_t>::min(),
                                           30.0, 6000.0, 1.0),
            6000U);

  // Command Trapezoidal move back to origin
  move.traj_type = rcs::TrajectoryType::Trapezoidal;
  move.target_pos_si[0] = 0.0;
  move.target_pos_si[1] = 0.0;
  EXPECT_EQ(h.arm.apply_command(move, h.now_ns), rcs::ErrorCode::None);
  for (int batch = 0; batch < 15 && h.arm.state() == rcs::ArmState::Moving; ++batch) {
    h.arm.feed_heartbeat(h.now_ns);
    h.step_cycles(100);
  }
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Idle);
  EXPECT_NEAR(h.arm.feedback().actual_pos_si[0], 0.0, 1e-4);
  EXPECT_NEAR(h.arm.feedback().actual_pos_si[1], 0.0, 1e-4);
}

void test_firmware_ruckig_and_override_mode() {
  ArmHarness h;
  rcs::WatchdogConfig wd{};
  wd.override_timeout_ns = 50'000'000ULL;
  wd.heartbeat_timeout_ns = 500'000'000ULL;
  EXPECT_TRUE(h.init(wd));
  EXPECT_TRUE(h.enable_to_idle());

  // Start FirmwareRuckig move toward +0.05 m on P1, then override mid-flight back to +0.01 m!
  rcs::arm::ArmCommandPod move{};
  move.action = rcs::arm::ArmAction::Move;
  move.mode = rcs::MotionMode::FirmwareRuckig;
  move.target_pos_si[0] = 0.05;
  move.vel_scale_ratio = 0.8;
  EXPECT_EQ(h.arm.apply_command(move, h.now_ns), rcs::ErrorCode::None);
  h.step_cycles(200);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Moving);
  const double mid_pos = h.arm.feedback().actual_pos_si[0];
  EXPECT_TRUE(mid_pos > 0.002);

  // Mid-flight override to 0.01 m
  move.target_pos_si[0] = 0.01;
  EXPECT_EQ(h.arm.apply_command(move, h.now_ns), rcs::ErrorCode::None);
  for (int batch = 0; batch < 25 && h.arm.state() == rcs::ArmState::Moving; ++batch) {
    h.arm.feed_heartbeat(h.now_ns);
    h.step_cycles(100);
  }
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Idle);
  EXPECT_NEAR(h.arm.feedback().actual_pos_si[0], 0.01, 1e-4);

  // Override mode watchdog: start override move and stop feeding -> Paused after >50 ms
  move.mode = rcs::MotionMode::Override;
  move.target_pos_si[0] = 0.08;
  EXPECT_EQ(h.arm.apply_command(move, h.now_ns), rcs::ErrorCode::None);
  h.step_cycles(60);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Paused);
  EXPECT_EQ(h.arm.error_code(), rcs::ErrorCode::WatchdogTimeout);
}

void test_buffer_and_ring_buffer_modes() {
  ArmHarness h;
  EXPECT_TRUE(h.init());
  EXPECT_TRUE(h.enable_to_idle());

  // 1. Offline Buffer mode: empty move rejected
  rcs::arm::ArmCommandPod buf_move{};
  buf_move.action = rcs::arm::ArmAction::Move;
  buf_move.mode = rcs::MotionMode::Buffer;
  EXPECT_EQ(h.arm.apply_command(buf_move, h.now_ns), rcs::ErrorCode::InvalidCmd);

  // Reject out-of-limit point in buffer upload
  std::array<rcs::arm::TrajectoryPointPod, 1> bad_pts{};
  bad_pts[0].joint_pos_si[0] = 9.9;  // > 2.0 m limit
  EXPECT_EQ(h.arm.load_offline_buffer(bad_pts), rcs::ErrorCode::LimitExceeded);

  // Upload 200-point smooth ramp (0.0 -> 0.01 m on P1) in two chunks of 100
  constexpr std::size_t kTotalPts = 200;
  std::vector<rcs::arm::TrajectoryPointPod> chunk1(100);
  std::vector<rcs::arm::TrajectoryPointPod> chunk2(100);
  for (std::size_t i = 0; i < 100; ++i) {
    chunk1[i].joint_pos_si[0] = 0.01 * static_cast<double>(i + 1) / static_cast<double>(kTotalPts);
    chunk2[i].joint_pos_si[0] = 0.01 * static_cast<double>(i + 101) / static_cast<double>(kTotalPts);
  }
  EXPECT_EQ(h.arm.begin_buffer_upload(kTotalPts), rcs::ErrorCode::None);
  EXPECT_EQ(h.arm.append_buffer_chunk(0, chunk1), rcs::ErrorCode::None);
  EXPECT_EQ(h.arm.append_buffer_chunk(100, chunk2), rcs::ErrorCode::None);
  EXPECT_EQ(h.arm.offline_buffer_total_points(), kTotalPts);

  EXPECT_EQ(h.arm.apply_command(buf_move, h.now_ns), rcs::ErrorCode::None);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Moving);
  h.step_cycles(220);  // 200 points + 5 hold cycles
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Idle);
  EXPECT_NEAR(h.arm.feedback().actual_pos_si[0], 0.01, 2e-4);

  // 2. Dynamic RingBuffer mode + clear_tail_and_keep override
  rcs::arm::ArmCommandPod rb_move{};
  rb_move.action = rcs::arm::ArmAction::Move;
  rb_move.mode = rcs::MotionMode::RingBuffer;
  EXPECT_EQ(h.arm.apply_command(rb_move, h.now_ns), rcs::ErrorCode::InvalidCmd);  // Empty

  std::vector<rcs::arm::TrajectoryPointPod> rb_pts(150);
  for (std::size_t i = 0; i < 150; ++i) {
    rb_pts[i].joint_pos_si[0] = 0.01 + 0.01 * static_cast<double>(i + 1) / 150.0;
  }
  EXPECT_EQ(h.arm.append_ring_buffer(rb_pts, h.now_ns), rcs::ErrorCode::None);
  EXPECT_EQ(h.arm.ring_buffer_count(), 150U);

  EXPECT_EQ(h.arm.apply_command(rb_move, h.now_ns), rcs::ErrorCode::None);
  h.step_cycles(30);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Moving);
  EXPECT_TRUE(h.arm.feedback().ring_buffer_count > 100U);

  // Clear tail keeping only 5 points, then append 50 override points returning toward 0.015 m
  h.arm.clear_ring_buffer_tail(5);
  EXPECT_EQ(h.arm.ring_buffer_count(), 5U);
  const double cur_p1 = h.arm.feedback().actual_pos_si[0];
  std::vector<rcs::arm::TrajectoryPointPod> override_pts(50);
  for (std::size_t i = 0; i < 50; ++i) {
    const double alpha = static_cast<double>(i + 1) / 50.0;
    override_pts[i].joint_pos_si[0] = cur_p1 + (0.015 - cur_p1) * alpha;
  }
  EXPECT_EQ(h.arm.append_ring_buffer(override_pts, h.now_ns), rcs::ErrorCode::None);

  for (int batch = 0; batch < 10 && h.arm.state() == rcs::ArmState::Moving; ++batch) {
    h.arm.feed_heartbeat(h.now_ns);
    h.step_cycles(50);
  }
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Idle);
  EXPECT_EQ(h.arm.ring_buffer_count(), 0U);
  EXPECT_NEAR(h.arm.feedback().actual_pos_si[0], 0.015, 2e-4);

  // 3. Coarse RingBuffer points (>1 ms slew per step): must complete without false WatchdogTimeout
  std::vector<rcs::arm::TrajectoryPointPod> coarse_pts(5);
  for (std::size_t i = 0; i < 5; ++i) {
    coarse_pts[i].joint_pos_si[0] = 0.015 + 0.002 * static_cast<double>(i + 1);
    coarse_pts[i].joint_count = static_cast<uint8_t>(h.params.num_joints);
  }
  EXPECT_EQ(h.arm.append_ring_buffer(coarse_pts, h.now_ns), rcs::ErrorCode::None);
  EXPECT_EQ(h.arm.apply_command(rb_move, h.now_ns), rcs::ErrorCode::None);
  for (int batch = 0; batch < 10 && h.arm.state() == rcs::ArmState::Moving; ++batch) {
    h.arm.feed_heartbeat(h.now_ns);
    h.step_cycles(40);
  }
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Idle);
  EXPECT_EQ(h.arm.error_code(), rcs::ErrorCode::None);
  EXPECT_NEAR(h.arm.feedback().actual_pos_si[0], 0.025, 2e-4);

  // 4. Protocol-supplied partial joint arrays must be rejected rather than silently zero-padded
  rcs::arm::ArmCommandPod short_cmd{};
  short_cmd.action = rcs::arm::ArmAction::Move;
  short_cmd.mode = rcs::MotionMode::Sequential;
  short_cmd.vel_scale_ratio = 0.5;
  short_cmd.target_count = 3;
  EXPECT_EQ(h.arm.apply_command(short_cmd, h.now_ns), rcs::ErrorCode::InvalidCmd);

  rcs::arm::ArmStreamTargetPod short_stream{};
  short_stream.target_count = 2;
  EXPECT_EQ(h.arm.apply_stream_target(short_stream, h.now_ns), rcs::ErrorCode::InvalidCmd);

  std::array<rcs::arm::TrajectoryPointPod, 1> short_pt{};
  short_pt[0].joint_count = 4;
  EXPECT_EQ(h.arm.append_ring_buffer(short_pt, h.now_ns), rcs::ErrorCode::InvalidCmd);
}

void test_indicator_and_io16_isolation() {
  ArmHarness h;
  h.params.indicator_blink_hz = 100.0;  // 5 ms half-period (5 ticks ON, 5 ticks OFF)
  EXPECT_TRUE(h.init());

  // Disabled -> Orange, brake OFF (bit 0 = 0)
  h.step_cycles(1);
  EXPECT_TRUE(h.arm.indicator_output().yellow);
  EXPECT_TRUE(!h.arm.indicator_output().green);
  EXPECT_TRUE(!h.arm.indicator_output().red);
  EXPECT_EQ(h.arm.io_16_output(), rcs::arm::ArmIndicator::kBitOrange);

  // Idle -> Green, brake ON (bit 0 = 1)
  EXPECT_TRUE(h.enable_to_idle());
  EXPECT_TRUE(h.arm.indicator_output().green);
  EXPECT_TRUE(!h.arm.indicator_output().yellow);
  EXPECT_EQ(h.arm.io_16_output(),
            static_cast<uint16_t>(rcs::arm::ArmIndicator::kBitBrake |
                                  rcs::arm::ArmIndicator::kBitGreen));

  // Moving -> Blink mode toggles ON/OFF while keeping brake bit 0 intact
  rcs::arm::ArmCommandPod move{};
  move.action = rcs::arm::ArmAction::Move;
  move.target_pos_si[0] = 0.05;
  move.vel_scale_ratio = 0.5;
  EXPECT_EQ(h.arm.apply_command(move, h.now_ns), rcs::ErrorCode::None);

  bool saw_blink_on = false;
  bool saw_blink_off = false;
  for (int i = 0; i < 12; ++i) {
    h.step_cycles(1);
    EXPECT_TRUE((h.arm.io_16_output() & rcs::arm::ArmIndicator::kBitBrake) != 0U);
    EXPECT_TRUE(h.arm.indicator_output().blink);
    if (h.arm.indicator_output().buzzer) {
      saw_blink_on = true;
    } else {
      saw_blink_off = true;
    }
  }
  EXPECT_TRUE(saw_blink_on && saw_blink_off);

  // Error -> Red, brake OFF (bit 0 = 0)
  h.master.inject_drive_fault(0);
  h.step_cycles(2);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Error);
  EXPECT_TRUE(h.arm.indicator_output().red);
  EXPECT_EQ(h.arm.io_16_output(), rcs::arm::ArmIndicator::kBitRed);
}

void test_runtime_config_update() {
  ArmHarness h;
  EXPECT_TRUE(h.init());

  // Valid update while Disabled succeeds
  auto updated = h.params;
  updated.joints[0].limit_max_si = 1.5;
  EXPECT_EQ(h.arm.apply_config(updated), rcs::ErrorCode::None);
  EXPECT_NEAR(h.arm.parameters().joints[0].limit_max_si, 1.5, 1e-12);

  // Invalid update rejected
  auto invalid = updated;
  invalid.joints[0].limit_max_si = -1.0;
  EXPECT_EQ(h.arm.apply_config(invalid), rcs::ErrorCode::InvalidCmd);

  // Update while Idle rejected for safety
  EXPECT_TRUE(h.enable_to_idle());
  EXPECT_EQ(h.arm.apply_config(updated), rcs::ErrorCode::InvalidCmd);
}

void test_streaming_from_nonzero_pose() {
  ArmHarness h;
  EXPECT_TRUE(h.init());
  EXPECT_TRUE(h.enable_to_idle());

  // 1. Move via PTP to a non-zero joint pose
  rcs::arm::ArmCommandPod move{};
  move.action = rcs::arm::ArmAction::Move;
  move.mode = rcs::MotionMode::Sequential;
  move.traj_type = rcs::TrajectoryType::SCurve;
  move.target_pos_si[0] = 0.05;
  move.target_pos_si[1] = 0.03;
  move.target_pos_si[2] = -0.02;
  move.vel_scale_ratio = 0.5;
  EXPECT_EQ(h.arm.apply_command(move, h.now_ns), rcs::ErrorCode::None);

  for (int batch = 0; batch < 20 && h.arm.state() == rcs::ArmState::Moving; ++batch) {
    h.arm.feed_heartbeat(h.now_ns);
    h.step_cycles(100);
  }
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Idle);
  EXPECT_NEAR(h.arm.feedback().actual_pos_si[0], 0.05, 1e-4);
  EXPECT_NEAR(h.arm.feedback().actual_pos_si[1], 0.03, 1e-4);
  EXPECT_NEAR(h.arm.feedback().actual_pos_si[2], -0.02, 1e-4);

  // 2. Start Streaming from this non-zero pose; cmd_pos_si_ must NOT reset to 0.0
  rcs::arm::ArmStreamTargetPod st{};
  st.target_count = static_cast<uint8_t>(h.params.num_joints);
  for (int step = 1; step <= 50; ++step) {
    const double alpha = static_cast<double>(step) / 50.0;
    st.seq = static_cast<uint64_t>(step);
    st.stamp_ns = h.now_ns;
    st.target_pos_si[0] = 0.05 + 0.005 * alpha;
    st.target_pos_si[1] = 0.03 + 0.005 * alpha;
    st.target_pos_si[2] = -0.02 - 0.005 * alpha;
    EXPECT_EQ(h.arm.apply_stream_target(st, h.now_ns), rcs::ErrorCode::None);
    EXPECT_TRUE(h.arm.motion().cmd_pos_si()[0] >= 0.049 &&
                h.arm.motion().cmd_pos_si()[0] <= 0.056);
    EXPECT_TRUE(h.arm.motion().cmd_pos_si()[1] >= 0.029 &&
                h.arm.motion().cmd_pos_si()[1] <= 0.036);
    EXPECT_TRUE(h.arm.motion().cmd_pos_si()[2] <= -0.019 &&
                h.arm.motion().cmd_pos_si()[2] >= -0.026);
    h.arm.feed_heartbeat(h.now_ns);
    h.step_cycles(1);

    EXPECT_EQ(h.arm.error_code(), rcs::ErrorCode::None);
    EXPECT_EQ(h.arm.state(), rcs::ArmState::Moving);
    EXPECT_TRUE(h.arm.motion().cmd_pos_si()[0] >= 0.049 &&
                h.arm.motion().cmd_pos_si()[0] <= 0.056);
    EXPECT_TRUE(h.arm.motion().cmd_pos_si()[1] >= 0.029 &&
                h.arm.motion().cmd_pos_si()[1] <= 0.036);
    EXPECT_TRUE(h.arm.motion().cmd_pos_si()[2] <= -0.019 &&
                h.arm.motion().cmd_pos_si()[2] >= -0.026);
  }

  // Hold final streamed target briefly to settle
  for (int k = 0; k < 20; ++k) {
    st.seq = static_cast<uint64_t>(51 + k);
    st.stamp_ns = h.now_ns;
    EXPECT_EQ(h.arm.apply_stream_target(st, h.now_ns), rcs::ErrorCode::None);
    h.arm.feed_heartbeat(h.now_ns);
    h.step_cycles(1);
    EXPECT_EQ(h.arm.error_code(), rcs::ErrorCode::None);
  }
  EXPECT_NEAR(h.arm.feedback().actual_pos_si[0], 0.055, 2e-4);
  EXPECT_NEAR(h.arm.feedback().actual_pos_si[1], 0.035, 2e-4);
  EXPECT_NEAR(h.arm.feedback().actual_pos_si[2], -0.025, 2e-4);

  // 3. Same-cycle stream target followed by Stop RPC must transition to and stay in Idle
  st.seq = 100;
  st.stamp_ns = h.now_ns;
  EXPECT_EQ(h.arm.apply_stream_target(st, h.now_ns), rcs::ErrorCode::None);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Moving);
  rcs::arm::ArmCommandPod stop_cmd{};
  stop_cmd.action = rcs::arm::ArmAction::Stop;
  EXPECT_EQ(h.arm.apply_command(stop_cmd, h.now_ns), rcs::ErrorCode::None);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Idle);
  h.step_cycles(5);
  EXPECT_EQ(h.arm.state(), rcs::ArmState::Idle);
  EXPECT_EQ(h.arm.error_code(), rcs::ErrorCode::None);
}

}  // namespace

int main() {
  test_trapezoidal_and_scurve_profiles();
  test_synchronized_ptp_and_dynamic_max_motor_speed();
  test_firmware_ruckig_and_override_mode();
  test_buffer_and_ring_buffer_modes();
  test_indicator_and_io16_isolation();
  test_runtime_config_update();
  test_streaming_from_nonzero_pose();

  if (g_failures > 0) {
    std::cerr << "test_arm_features FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_arm_features PASSED.\n";
  return 0;
}
