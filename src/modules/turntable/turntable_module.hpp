#pragma once

#include <cstdint>

#include "core/types.hpp"

namespace rcs::turntable {

struct TurntableStatePod {
  MsgHeaderPod header{};
  bool enabled = false;
  bool busy = false;
  ErrorCode error_code = ErrorCode::None;
  double angle_rad = 0.0;
  double velocity_rad_s = 0.0;
};

struct TurntableCommandPod {
  uint64_t request_id = 0;
  bool enable = false;
  double target_angle_rad = 0.0;
  double target_vel_rad_s = 0.0;
};

}  // namespace rcs::turntable
