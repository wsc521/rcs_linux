#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>

#include "core/types.hpp"

namespace rcs {

struct JointLimitSpec {
  double min_si = 0.0;       // m (prismatic) or rad (revolute)
  double max_si = 0.0;       // m (prismatic) or rad (revolute)
  double max_vel_si_s = 0.0; // m/s or rad/s
};

// [RT] Checks that a joint limit specification has finite bounds with min <= max.
inline bool is_valid_limit_spec(const JointLimitSpec& spec) noexcept {
  return std::isfinite(spec.min_si) && std::isfinite(spec.max_si) &&
         std::isfinite(spec.max_vel_si_s) && spec.min_si <= spec.max_si &&
         spec.max_vel_si_s >= 0.0;
}

// [RT] Validates finiteness and soft limits of a joint target vector.
inline ErrorCode validate_joint_targets(std::span<const double> targets_si,
                                        std::span<const JointLimitSpec> limits) noexcept {
  if (targets_si.size() != limits.size()) {
    return ErrorCode::InvalidCmd;
  }
  for (std::size_t i = 0; i < targets_si.size(); ++i) {
    if (!is_valid_limit_spec(limits[i])) {
      return ErrorCode::InvalidCmd;
    }
    const double val = targets_si[i];
    if (!std::isfinite(val)) {
      return ErrorCode::NonFiniteInput;
    }
    if (val < limits[i].min_si || val > limits[i].max_si) {
      return ErrorCode::LimitExceeded;
    }
  }
  return ErrorCode::None;
}

// [RT] Applies per-cycle slew-rate clamping and soft-limit saturation before PDO output.
// Validates all joints before mutating out_cmd_si so failures never leave partial updates.
inline ErrorCode clamp_joint_step(std::span<const double> current_si,
                                  std::span<const double> desired_si,
                                  std::span<const JointLimitSpec> limits,
                                  double dt_s,
                                  std::span<double> out_cmd_si) noexcept {
  if (!std::isfinite(dt_s) || dt_s <= 0.0) {
    return ErrorCode::InvalidCmd;
  }
  if (current_si.size() != desired_si.size() || current_si.size() != limits.size() ||
      current_si.size() != out_cmd_si.size()) {
    return ErrorCode::InvalidCmd;
  }

  for (std::size_t i = 0; i < current_si.size(); ++i) {
    if (!is_valid_limit_spec(limits[i])) {
      return ErrorCode::InvalidCmd;
    }
    if (!std::isfinite(current_si[i]) || !std::isfinite(desired_si[i])) {
      return ErrorCode::NonFiniteInput;
    }
  }

  for (std::size_t i = 0; i < current_si.size(); ++i) {
    const double cur = current_si[i];
    const double des = desired_si[i];
    const double clamped_target = std::clamp(des, limits[i].min_si, limits[i].max_si);
    const double max_step = limits[i].max_vel_si_s * dt_s;
    const double delta = clamped_target - cur;
    const double clamped_delta = std::clamp(delta, -max_step, max_step);
    // Never move further outside soft limits, and never teleport onto the boundary faster than
    // max_step if current_si starts outside [min_si, max_si] (e.g. uncalibrated bench drive).
    const double env_min = std::min(cur, limits[i].min_si);
    const double env_max = std::max(cur, limits[i].max_si);
    out_cmd_si[i] = std::clamp(cur + clamped_delta, env_min, env_max);
  }
  return ErrorCode::None;
}

}  // namespace rcs
