#pragma once

#include <cstdint>

#include "core/types.hpp"

namespace rcs::cutter_magazine {

struct CutterMagazineStatePod {
  MsgHeaderPod header{};
  bool enabled = false;
  bool busy = false;
  ErrorCode error_code = ErrorCode::None;
  int32_t active_slot = 0;
  double position_rad = 0.0;
};

struct CutterMagazineCommandPod {
  uint64_t request_id = 0;
  bool enable = false;
  int32_t target_slot = 0;
};

}  // namespace rcs::cutter_magazine
