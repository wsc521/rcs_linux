#pragma once

#include <cstdint>

#include "core/types.hpp"

namespace rcs::io {

struct IoStatePod {
  MsgHeaderPod header{};
  uint64_t digital_inputs_mask = 0;
  uint64_t digital_outputs_mask = 0;
  ErrorCode error_code = ErrorCode::None;
};

struct IoCommandPod {
  uint64_t request_id = 0;
  uint64_t output_mask = 0;
  uint64_t output_values = 0;
};

}  // namespace rcs::io
