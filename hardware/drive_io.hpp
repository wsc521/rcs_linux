#pragma once

#include <array>
#include <cstdint>

#include "core/types.hpp"

namespace rcs::hal {

enum class Ds402Command : uint16_t {
  DisableVoltage = 0x0000,
  QuickStop = 0x0002,
  Shutdown = 0x0006,
  SwitchOn = 0x0007,
  EnableOperation = 0x000F,
  FaultReset = 0x0080,
};

enum class Ds402State : uint8_t {
  NotReadyToSwitchOn = 0,
  SwitchOnDisabled = 1,
  ReadyToSwitchOn = 2,
  SwitchedOn = 3,
  OperationEnabled = 4,
  QuickStopActive = 5,
  FaultReactionActive = 6,
  Fault = 7,
  Unknown = 8,
};

enum class OpMode : int8_t {
  None = 0,
  ProfilePosition = 1,
  ProfileVelocity = 3,
  CyclicSyncPosition = 8,
  CyclicSyncVelocity = 9,
  CyclicSyncTorque = 10,
};

// Pure POD TxPDO (Drive -> Controller). Units are raw drive units (pulses, pulses/s, per-mil).
struct DriveInput {
  uint16_t status_word = 0;
  int32_t actual_pos_pulses = 0;
  int32_t actual_vel_pulses_s = 0;
  int16_t actual_torque_permil = 0;
  int8_t op_mode_display = 0;
  uint16_t error_code = 0;
  bool online = false;
};

// Pure POD RxPDO (Controller -> Drive).
struct DriveOutput {
  uint16_t control_word = 0;
  int32_t target_pos_pulses = 0;
  int32_t target_vel_pulses_s = 0;
  int16_t target_torque_permil = 0;
  int8_t op_mode = static_cast<int8_t>(OpMode::CyclicSyncPosition);
  uint32_t max_motor_speed_rpm = 0;
  uint32_t profile_dec_pulses_s2 = 0xFFFFFFFFU;
};

struct FtRawPdo {
  std::array<int32_t, kFtChannels> raw_channels{};
  bool valid = false;
};

struct UlRawPdo {
  // Raw 15-bit signed ADC counts from ultrasonic sensor module (matches TwinCAT ArmULsensor).
  std::array<int16_t, kUlChannels> raw_adc{};
  bool valid = false;
};

struct IoRawPdo {
  uint16_t digital_inputs = 0;
  bool valid = false;
};

}  // namespace rcs::hal
