#pragma once

#include <cstddef>
#include <cstdint>

namespace rcs {

inline constexpr std::size_t kMaxJoints = 8;
inline constexpr std::size_t kDefaultNumJoints = 7;
inline constexpr std::size_t kNumGripperJaws = 2;
inline constexpr std::size_t kFtChannels = 6;
inline constexpr std::size_t kUlChannels = 8;
inline constexpr double kCycleTimeS = 0.001;
inline constexpr uint32_t kEnableTimeoutCycles = 2000;
inline constexpr double kDefaultEncoderPpr = 8388608.0 / 10.0;

enum class ClockDomain : uint8_t {
  Unspecified = 0,
  Monotonic = 1,
  Ptp = 2,
  Sim = 3,
};

enum class ErrorCode : uint16_t {
  None = 0,
  MotorFault = 1,
  LimitExceeded = 2,
  CommTimeout = 3,
  InvalidCmd = 4,
  FollowingError = 5,
  NonFiniteInput = 6,
  LeaseRejected = 7,
  NotEnabled = 8,
  WatchdogTimeout = 9,
  EthercatFault = 10,
  BufferOverflow = 11,
};

enum class MotionMode : uint8_t {
  Sequential = 0,
  Override = 1,
  Streaming = 2,
  Buffer = 3,
  RingBuffer = 4,
  FirmwareRuckig = 5,
};

enum class TrajectoryType : uint8_t {
  Trapezoidal = 0,
  SCurve = 1,
};

enum class ArmState : uint8_t {
  Disabled = 0,
  EnableWait = 1,
  Idle = 2,
  Moving = 3,
  Paused = 4,
  Error = 5,
};

enum class ArmEvent : uint8_t {
  None = 0,
  EnableOn = 1,
  EnableOff = 2,
  MotorsReady = 3,
  Execute = 4,
  MotionComplete = 5,
  PauseOn = 6,
  PauseOff = 7,
  Fault = 8,
  ResetDone = 9,
  Timeout = 10,
};

struct MsgHeaderPod {
  uint64_t seq = 0;
  uint64_t stamp_ns = 0;
  ClockDomain clock_domain = ClockDomain::Monotonic;
  bool valid = false;
};

struct FieldbusStatusPod {
  bool link_up = false;
  uint32_t slaves_responding = 0;
  uint8_t al_states = 0;
  uint8_t wc_state = 0;  // 0=ZERO, 1=INCOMPLETE, 2=COMPLETE (matches IgH ec_wc_state_t)
  uint32_t working_counter = 0;
};

struct SystemStatePod {
  MsgHeaderPod header{};
  bool sim_mode = false;
  bool ethercat_operational = false;
  ErrorCode error_code = ErrorCode::None;
  double rt_cycle_time_us = 0.0;
  double rt_max_jitter_us = 0.0;
  FieldbusStatusPod fieldbus{};
};

constexpr const char* arm_state_name(ArmState state) noexcept {
  switch (state) {
    case ArmState::Disabled:
      return "DISABLED";
    case ArmState::EnableWait:
      return "ENABLE_WAIT";
    case ArmState::Idle:
      return "IDLE";
    case ArmState::Moving:
      return "MOVING";
    case ArmState::Paused:
      return "PAUSED";
    case ArmState::Error:
      return "ERROR";
  }
  return "UNKNOWN";
}

constexpr const char* error_code_name(ErrorCode code) noexcept {
  switch (code) {
    case ErrorCode::None:
      return "NONE";
    case ErrorCode::MotorFault:
      return "MOTOR_FAULT";
    case ErrorCode::LimitExceeded:
      return "LIMIT_EXCEEDED";
    case ErrorCode::CommTimeout:
      return "COMM_TIMEOUT";
    case ErrorCode::InvalidCmd:
      return "INVALID_CMD";
    case ErrorCode::FollowingError:
      return "FOLLOWING_ERROR";
    case ErrorCode::NonFiniteInput:
      return "NON_FINITE_INPUT";
    case ErrorCode::LeaseRejected:
      return "LEASE_REJECTED";
    case ErrorCode::NotEnabled:
      return "NOT_ENABLED";
    case ErrorCode::WatchdogTimeout:
      return "WATCHDOG_TIMEOUT";
    case ErrorCode::EthercatFault:
      return "ETHERCAT_FAULT";
    case ErrorCode::BufferOverflow:
      return "BUFFER_OVERFLOW";
  }
  return "UNKNOWN";
}

}  // namespace rcs
