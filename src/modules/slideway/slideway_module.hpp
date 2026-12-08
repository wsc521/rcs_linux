#pragma once

#include <cstdint>

#include "core/types.hpp"

namespace rcs::slideway {

struct SlidewayStatePod {
  MsgHeaderPod header{};
  bool enabled = false;
  bool busy = false;
  ErrorCode error_code = ErrorCode::None;
  double position_m = 0.0;
  double velocity_m_s = 0.0;
};

struct SlidewayCommandPod {
  uint64_t request_id = 0;
  bool enable = false;
  double target_position_m = 0.0;
  double target_vel_m_s = 0.0;
};

}  // namespace rcs::slideway
