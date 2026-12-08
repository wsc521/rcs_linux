#pragma once

#include <cstdint>

#include "core/types.hpp"

namespace rcs::door {

struct AutoDoorStatePod {
  MsgHeaderPod header{};
  bool enabled = false;
  bool busy = false;
  ErrorCode error_code = ErrorCode::None;
  double position_m = 0.0;
  bool open_limit_active = false;
  bool close_limit_active = false;
};

struct AutoDoorCommandPod {
  uint64_t request_id = 0;
  bool enable = false;
  double target_position_m = 0.0;
};

}  // namespace rcs::door
