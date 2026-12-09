#pragma once

#include <cstdint>

#include "core/types.hpp"

namespace rcs::wrench {

struct WrenchToolStatePod {
  MsgHeaderPod header{};
  bool enabled = false;
  bool busy = false;
  ErrorCode error_code = ErrorCode::None;
  double torque_nm = 0.0;
  double angle_rad = 0.0;
};

struct WrenchToolCommandPod {
  uint64_t request_id = 0;
  bool enable = false;
  double target_torque_nm = 0.0;
};

}  // namespace rcs::wrench
