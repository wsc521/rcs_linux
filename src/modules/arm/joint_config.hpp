#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>

#include "core/safety_guard.hpp"
#include "core/types.hpp"

namespace rcs::arm {

enum class JointType : uint8_t {
  Prismatic = 0,  // Internal unit: meters (m)
  Revolute = 1,   // Internal unit: radians (rad)
};

// Joint kinematic and drive parameters in internal SI units.
// Pulse conversions happen strictly at the drive HAL boundary.
struct JointParam {
  JointType type = JointType::Revolute;
  double gear_ratio = 1.0;
  double screw_lead_m = 0.0;        // Non-zero for prismatic ball-screw joints (P1)
  double zero_offset_pulses = 0.0;
  double limit_min_si = 0.0;        // m (prismatic) or rad (revolute)
  double limit_max_si = 0.0;        // m (prismatic) or rad (revolute)
  double motor_max_rpm = 3000.0;
  double motor_max_acc_rpm_s = 6000.0;
  double motor_max_dec_rpm_s = 6000.0;
  int32_t direction = 1;            // +1 or -1
  double max_output_effort_si = 0.0;  // N (prismatic) or Nm (revolute) at 1000 per-mil
  double encoder_ppr = kDefaultEncoderPpr;
  double electronic_gear_ratio = 1.0;

  // [RT] Pulses per meter (prismatic) or pulses per radian (revolute).
  constexpr double pulses_per_si_unit() const noexcept {
    if (gear_ratio <= 1e-12 || encoder_ppr <= 0.0) {
      return 0.0;
    }
    const double effective_ppr =
        (electronic_gear_ratio > 1e-12) ? (encoder_ppr / electronic_gear_ratio) : encoder_ppr;
    if (type == JointType::Prismatic) {
      return (screw_lead_m > 1e-12) ? (effective_ppr * gear_ratio / screw_lead_m) : 0.0;
    }
    return (effective_ppr * gear_ratio) / (2.0 * std::numbers::pi);
  }

  // [RT] Maximum joint velocity in m/s (prismatic) or rad/s (revolute).
  constexpr double max_vel_si_s() const noexcept {
    if (gear_ratio <= 1e-12 || motor_max_rpm < 0.0) {
      return 0.0;
    }
    const double motor_rev_s = motor_max_rpm / 60.0;
    if (type == JointType::Prismatic) {
      return (motor_rev_s * screw_lead_m) / gear_ratio;
    }
    return (motor_rev_s * 2.0 * std::numbers::pi) / gear_ratio;
  }

  // [RT] Maximum joint acceleration in m/s^2 or rad/s^2.
  constexpr double max_acc_si_s2() const noexcept {
    if (gear_ratio <= 1e-12 || motor_max_acc_rpm_s < 0.0) {
      return 0.0;
    }
    const double motor_rev_s2 = motor_max_acc_rpm_s / 60.0;
    if (type == JointType::Prismatic) {
      return (motor_rev_s2 * screw_lead_m) / gear_ratio;
    }
    return (motor_rev_s2 * 2.0 * std::numbers::pi) / gear_ratio;
  }

  // [RT] Maximum joint deceleration in m/s^2 or rad/s^2.
  constexpr double max_dec_si_s2() const noexcept {
    if (gear_ratio <= 1e-12 || motor_max_dec_rpm_s < 0.0) {
      return 0.0;
    }
    const double motor_rev_s2 = motor_max_dec_rpm_s / 60.0;
    if (type == JointType::Prismatic) {
      return (motor_rev_s2 * screw_lead_m) / gear_ratio;
    }
    return (motor_rev_s2 * 2.0 * std::numbers::pi) / gear_ratio;
  }

  // [RT] Estimated maximum joint jerk in m/s^3 or rad/s^3 (10x max acceleration).
  constexpr double max_jerk_si_s3() const noexcept { return max_acc_si_s2() * 10.0; }

  // [RT] Dynamic MaxMotorSpeed (0x6080) limiting ported from TwinCAT ArmDrive::WriteJointOutput.
  // Scales allowed motor RPM proportionally to |target_pulses - actual_pulses| to prevent overshoot.
  uint32_t compute_max_motor_speed_rpm(int32_t target_pulses,
                                       int32_t actual_pulses,
                                       double min_rpm,
                                       double max_rpm,
                                       double lag_rate) const noexcept {
    if (!std::isfinite(min_rpm) || !std::isfinite(max_rpm) || !std::isfinite(lag_rate) ||
        min_rpm < 0.0 || max_rpm < min_rpm || lag_rate <= 1e-12 || encoder_ppr <= 1e-12) {
      return 0U;
    }
    const int64_t diff = static_cast<int64_t>(target_pulses) - static_cast<int64_t>(actual_pulses);
    const auto abs_delta = static_cast<double>(diff >= 0 ? diff : -diff);
    const double pulse_to_rpm = (electronic_gear_ratio > 1e-12)
                                    ? (60.0 * electronic_gear_ratio / encoder_ppr)
                                    : (60.0 / encoder_ppr);
    const double raw_rpm = (abs_delta * pulse_to_rpm) / lag_rate;
    constexpr auto kMaxU32 = static_cast<double>(std::numeric_limits<uint32_t>::max());
    const double clamped_rpm = std::isnan(raw_rpm) ? min_rpm : std::clamp(raw_rpm, min_rpm, max_rpm);
    const double safe_u32_rpm = std::clamp(clamped_rpm, 0.0, kMaxU32);
    return static_cast<uint32_t>(std::llround(safe_u32_rpm));
  }

  // Validates finiteness and physical invariants before accepting configuration.
  bool is_valid() const noexcept {
    if (!std::isfinite(gear_ratio) || !std::isfinite(screw_lead_m) ||
        !std::isfinite(zero_offset_pulses) || !std::isfinite(limit_min_si) ||
        !std::isfinite(limit_max_si) || !std::isfinite(motor_max_rpm) ||
        !std::isfinite(motor_max_acc_rpm_s) || !std::isfinite(motor_max_dec_rpm_s) ||
        !std::isfinite(max_output_effort_si) || !std::isfinite(encoder_ppr) ||
        !std::isfinite(electronic_gear_ratio)) {
      return false;
    }
    if (direction != 1 && direction != -1) {
      return false;
    }
    if (limit_min_si > limit_max_si || motor_max_rpm < 0.0 || motor_max_acc_rpm_s < 0.0 ||
        motor_max_dec_rpm_s < 0.0 || max_output_effort_si < 0.0 || electronic_gear_ratio < 0.0) {
      return false;
    }
    return pulses_per_si_unit() > 1e-12;
  }

  // [RT] Convert raw encoder pulses to internal SI position (m or rad).
  double pulses_to_si(int32_t raw_pulses) const noexcept {
    const double ppu = pulses_per_si_unit();
    if (ppu <= 1e-12) {
      return 0.0;
    }
    const double dir = (direction < 0) ? -1.0 : 1.0;
    return dir * (static_cast<double>(raw_pulses) - zero_offset_pulses) / ppu;
  }

  // [RT] Convert raw drive velocity (pulses/s) to internal SI velocity (m/s or rad/s).
  double pulses_vel_to_si_s(int32_t raw_vel_pulses_s) const noexcept {
    const double ppu = pulses_per_si_unit();
    if (ppu <= 1e-12) {
      return 0.0;
    }
    const double dir = (direction < 0) ? -1.0 : 1.0;
    return dir * static_cast<double>(raw_vel_pulses_s) / ppu;
  }

  // [RT] Convert internal SI position (m or rad) to clamped 32-bit drive target pulses.
  int32_t si_to_pulses(double pos_si) const noexcept {
    constexpr auto kMinI32 = static_cast<double>(std::numeric_limits<int32_t>::min());
    constexpr auto kMaxI32 = static_cast<double>(std::numeric_limits<int32_t>::max());

    const double ppu = pulses_per_si_unit();
    if (!std::isfinite(pos_si) || !std::isfinite(zero_offset_pulses) || ppu <= 1e-12) {
      if (!std::isfinite(zero_offset_pulses)) {
        return 0;
      }
      return static_cast<int32_t>(std::llround(std::clamp(zero_offset_pulses, kMinI32, kMaxI32)));
    }
    const double dir = (direction < 0) ? -1.0 : 1.0;
    const double raw = zero_offset_pulses + dir * pos_si * ppu;
    if (std::isinf(raw)) {
      return (raw > 0.0) ? std::numeric_limits<int32_t>::max()
                         : std::numeric_limits<int32_t>::min();
    }
    if (!std::isfinite(raw)) {
      return static_cast<int32_t>(std::llround(std::clamp(zero_offset_pulses, kMinI32, kMaxI32)));
    }
    // Clamp in double BEFORE std::llround to avoid long long overflow UB on huge inputs.
    const double clamped = std::clamp(raw, kMinI32, kMaxI32);
    return static_cast<int32_t>(std::llround(clamped));
  }

  // [RT] Convert internal SI velocity (m/s or rad/s) to clamped 32-bit drive velocity (pulses/s).
  int32_t si_vel_to_pulses_s(double vel_si_s) const noexcept {
    constexpr auto kMinI32 = static_cast<double>(std::numeric_limits<int32_t>::min());
    constexpr auto kMaxI32 = static_cast<double>(std::numeric_limits<int32_t>::max());

    const double ppu = pulses_per_si_unit();
    if (ppu <= 1e-12 || !std::isfinite(vel_si_s)) {
      return 0;
    }
    const double dir = (direction < 0) ? -1.0 : 1.0;
    const double raw = dir * vel_si_s * ppu;
    if (std::isinf(raw)) {
      return (raw > 0.0) ? std::numeric_limits<int32_t>::max()
                         : std::numeric_limits<int32_t>::min();
    }
    if (!std::isfinite(raw)) {
      return 0;
    }
    const double clamped = std::clamp(raw, kMinI32, kMaxI32);
    return static_cast<int32_t>(std::llround(clamped));
  }

  // [RT] Convert drive torque (per-mil of rated) to effort in N or Nm.
  constexpr double permil_to_effort_si(int16_t torque_permil) const noexcept {
    const double dir = (direction < 0) ? -1.0 : 1.0;
    return dir * (static_cast<double>(torque_permil) / 1000.0) * max_output_effort_si;
  }

  // [RT] Convert internal SI effort (N or Nm) to clamped per-mil of rated torque.
  int16_t effort_si_to_permil(double effort_si, int16_t max_permil = 3000) const noexcept {
    if (!std::isfinite(effort_si) || max_output_effort_si <= 1e-12 || max_permil <= 0) {
      return 0;
    }
    const double dir = (direction < 0) ? -1.0 : 1.0;
    const double raw = dir * (effort_si / max_output_effort_si) * 1000.0;
    if (std::isinf(raw)) {
      return (raw > 0.0) ? max_permil : static_cast<int16_t>(-max_permil);
    }
    if (!std::isfinite(raw)) {
      return 0;
    }
    const auto bound = static_cast<double>(max_permil);
    const double clamped = std::clamp(raw, -bound, bound);
    return static_cast<int16_t>(std::llround(clamped));
  }

  constexpr JointLimitSpec limit_spec() const noexcept {
    return JointLimitSpec{limit_min_si, limit_max_si, max_vel_si_s()};
  }
};

struct ArmParameters {
  std::size_t num_joints = kDefaultNumJoints;
  double cycle_time_s = kCycleTimeS;
  uint32_t enable_timeout_cycles = kEnableTimeoutCycles;
  double max_following_error_pulses = 10'000'000.0;
  double motor_min_speed_rpm = 30.0;
  double motor_max_speed_rpm = 6000.0;
  double motor_lag_rate = 1.0;
  double indicator_blink_hz = 1.0;
  std::size_t offline_buffer_capacity = 65536;
  std::array<JointParam, kMaxJoints> joints{};
};

inline bool is_valid_arm_parameters(const ArmParameters& params) noexcept {
  if (params.num_joints == 0 || params.num_joints > kMaxJoints ||
      !std::isfinite(params.cycle_time_s) || params.cycle_time_s <= 0.0 ||
      params.enable_timeout_cycles == 0 ||
      !std::isfinite(params.max_following_error_pulses) ||
      params.max_following_error_pulses <= 0.0 ||
      !std::isfinite(params.motor_min_speed_rpm) || !std::isfinite(params.motor_max_speed_rpm) ||
      !std::isfinite(params.motor_lag_rate) || params.motor_min_speed_rpm < 0.0 ||
      params.motor_max_speed_rpm < params.motor_min_speed_rpm || params.motor_lag_rate <= 1e-12 ||
      !std::isfinite(params.indicator_blink_hz) || params.indicator_blink_hz <= 0.0) {
    return false;
  }

  for (std::size_t i = 0; i < params.num_joints; ++i) {
    if (!params.joints[i].is_valid()) {
      return false;
    }
  }
  return true;
}

constexpr double deg_to_rad(double deg) noexcept { return deg * std::numbers::pi / 180.0; }

// Default 7-axis TBM robotic arm parameters migrated to internal SI units (m, rad).
inline ArmParameters make_default_tbm_arm_parameters() noexcept {
  ArmParameters params{};
  params.num_joints = kDefaultNumJoints;
  params.cycle_time_s = kCycleTimeS;

  // P1: Prismatic joint (0..2.0 m)
  params.joints[0] = {JointType::Prismatic, 5.0, 0.01, 75777045.0, 0.0, 2.0,
                      3000.0, 6000.0, 6000.0, -1, 75084.0, kDefaultEncoderPpr, 1.0};
  // J1..J6: Revolute joints (limits converted from degrees to radians)
  params.joints[1] = {JointType::Revolute, 20.0 * 5.0 * 35.61, 0.0, 464023.0,
                      deg_to_rad(-40.0), deg_to_rad(40.0),
                      3000.0, 9000.0, 9000.0, -1, 3272.0, kDefaultEncoderPpr, 1.0};
  params.joints[2] = {JointType::Revolute, 12.0 * 5.0 * 35.61, 0.0, -8675516.0,
                      deg_to_rad(-160.0), deg_to_rad(160.0),
                      3000.0, 6000.0, 6000.0, -1, 4455.0, kDefaultEncoderPpr, 1.0};
  params.joints[3] = {JointType::Revolute, 5.0 * 3.0 * 171.0, 0.0, 280184.0,
                      deg_to_rad(-140.0), deg_to_rad(140.0),
                      3000.0, 6000.0, 6000.0, -1, 6015.0, kDefaultEncoderPpr, 1.0};
  params.joints[4] = {JointType::Revolute, 10.0 * 5.23 * 34.86, 0.0, 54583.0,
                      deg_to_rad(-180.0), deg_to_rad(180.0),
                      3000.0, 6000.0, 6000.0, -1, 1575.0, kDefaultEncoderPpr, 1.0};
  params.joints[5] = {JointType::Revolute, 3.0 * 5.0 * 161.0, 0.0, 383401.0,
                      deg_to_rad(-90.0), deg_to_rad(90.0),
                      3000.0, 6000.0, 6000.0, -1, 1525.0, kDefaultEncoderPpr, 1.0};
  params.joints[6] = {JointType::Revolute, 5.0 * 3.0 * 36.57, 0.0, -30009288.0,
                      deg_to_rad(-180.0), deg_to_rad(180.0),
                      3000.0, 6000.0, 6000.0, -1, 265.0, kDefaultEncoderPpr, 1.0};
  // J7: Reserved
  params.joints[7] = {JointType::Revolute, 1.0, 0.0, 0.0, 0.0, 0.0,
                      3000.0, 6000.0, 6000.0, 1, 0.0, kDefaultEncoderPpr, 1.0};

  return params;
}

}  // namespace rcs::arm
