#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "core/types.hpp"
#include "hardware/ds402.hpp"
#include "hardware/ethercat_master.hpp"

namespace rcs::hal {

// Virtual --sim EtherCAT backend for off-target development and unit testing.
// Simulates CiA 402 state transitions, 1 ms CSP arm tracking, and 1 ms CST gripper torque motion.
class SimMaster final : public EthercatMaster {
 public:
  bool init(std::size_t num_drives) override {
    if (num_drives == 0 || num_drives > kMaxJoints) {
      return false;
    }
    num_drives_ = num_drives;
    for (std::size_t i = 0; i < kMaxJoints; ++i) {
      inputs_[i] = DriveInput{};
      outputs_[i] = DriveOutput{};
      if (i < num_drives_) {
        inputs_[i].status_word = 0x0040U;  // SwitchOnDisabled
        inputs_[i].online = true;
      }
      fault_injected_[i] = false;
      prev_reset_bit_[i] = false;
    }

    for (std::size_t i = 0; i < kNumGripperJaws; ++i) {
      gripper_inputs_[i] = DriveInput{};
      gripper_outputs_[i] = DriveOutput{};
      gripper_outputs_[i].op_mode = static_cast<int8_t>(OpMode::CyclicSyncTorque);
      gripper_inputs_[i].status_word = 0x0040U;  // SwitchOnDisabled
      gripper_inputs_[i].online = true;
      gripper_fault_injected_[i] = false;
      gripper_prev_reset_bit_[i] = false;
    }

    ft_raw_ = FtRawPdo{};
    ft_raw_.valid = true;
    ul_raw_ = UlRawPdo{};
    ul_raw_.valid = true;
    io_raw_ = IoRawPdo{};
    io_raw_.valid = true;
    io_out_bits_ = 0;
    operational_ = true;
    return true;
  }

  void shutdown() noexcept override { operational_ = false; }

  // [RT]
  bool cycle_receive() noexcept override { return operational_; }

  // [RT] Advance simulated CiA 402 arm & gripper drives by one 1 ms cycle.
  void cycle_send() noexcept override {
    if (!operational_) {
      return;
    }
    for (std::size_t i = 0; i < num_drives_; ++i) {
      step_simulated_drive(inputs_[i], outputs_[i], fault_injected_[i], prev_reset_bit_[i],
                           arm_cst_pulses_per_permil_cycle_);
    }
    for (std::size_t i = 0; i < kNumGripperJaws; ++i) {
      step_simulated_drive(gripper_inputs_[i], gripper_outputs_[i], gripper_fault_injected_[i],
                           gripper_prev_reset_bit_[i], gripper_cst_pulses_per_permil_cycle_);
    }
  }

  // [RT]
  const DriveInput& drive_input(std::size_t index) const noexcept override {
    return inputs_[index < kMaxJoints ? index : 0];
  }

  // [RT]
  DriveOutput& drive_output(std::size_t index) noexcept override {
    return outputs_[index < kMaxJoints ? index : 0];
  }

  // [RT]
  const DriveInput& gripper_input(std::size_t index) const noexcept override {
    return gripper_inputs_[index < kNumGripperJaws ? index : 0];
  }

  // [RT]
  DriveOutput& gripper_output(std::size_t index) noexcept override {
    return gripper_outputs_[index < kNumGripperJaws ? index : 0];
  }

  // [RT]
  const FtRawPdo& ft_raw() const noexcept override { return ft_raw_; }

  // [RT]
  const UlRawPdo& ul_raw() const noexcept override { return ul_raw_; }

  // [RT]
  const IoRawPdo& io_raw() const noexcept override { return io_raw_; }

  // [RT]
  uint16_t& io_output_bits() noexcept override { return io_out_bits_; }

  // [RT]
  bool is_operational() const noexcept override { return operational_; }

  // [RT]
  FieldbusStatusPod fieldbus_status() const noexcept override {
    FieldbusStatusPod st{};
    st.link_up = operational_;
    st.slaves_responding = operational_ ? static_cast<uint32_t>(num_drives_ + kNumGripperJaws) : 0U;
    st.al_states = operational_ ? static_cast<uint8_t>(0x08U) : static_cast<uint8_t>(0x01U);
    st.wc_state = operational_ ? static_cast<uint8_t>(2U) : static_cast<uint8_t>(0U);
    st.working_counter = st.slaves_responding;
    return st;
  }

  std::size_t num_drives() const noexcept override { return num_drives_; }

  std::size_t num_gripper_drives() const noexcept override { return kNumGripperJaws; }

  // [RT] Dynamically resize active simulated drives on runtime apply_config() without allocation.
  void set_num_drives(std::size_t num_drives) noexcept {
    if (num_drives == 0 || num_drives > kMaxJoints) {
      return;
    }
    num_drives_ = num_drives;
    for (std::size_t i = 0; i < kMaxJoints; ++i) {
      const bool active = (i < num_drives_);
      inputs_[i].online = active;
      if (active && inputs_[i].status_word == 0U) {
        inputs_[i].status_word = 0x0040U;  // SwitchOnDisabled
      }
    }
  }

  // Simulation helpers for tests.
  void set_initial_position_pulses(std::size_t index, int32_t pulses) noexcept {
    if (index < kMaxJoints) {
      inputs_[index].actual_pos_pulses = pulses;
      outputs_[index].target_pos_pulses = pulses;
    }
  }

  void inject_drive_fault(std::size_t index) noexcept {
    if (index < kMaxJoints) {
      fault_injected_[index] = true;
    }
  }

  void set_drive_online(std::size_t index, bool online) noexcept {
    if (index < kMaxJoints) {
      inputs_[index].online = online;
    }
  }

  void set_drive_status_word(std::size_t index, uint16_t status_word) noexcept {
    if (index < kMaxJoints) {
      inputs_[index].status_word = status_word;
    }
  }

  void set_gripper_position_pulses(std::size_t index, int32_t pulses) noexcept {
    if (index < kNumGripperJaws) {
      gripper_inputs_[index].actual_pos_pulses = pulses;
      gripper_outputs_[index].target_pos_pulses = pulses;
    }
  }

  void inject_gripper_fault(std::size_t index) noexcept {
    if (index < kNumGripperJaws) {
      gripper_fault_injected_[index] = true;
    }
  }

  void set_gripper_online(std::size_t index, bool online) noexcept {
    if (index < kNumGripperJaws) {
      gripper_inputs_[index].online = online;
    }
  }

  void set_gripper_status_word(std::size_t index, uint16_t status_word) noexcept {
    if (index < kNumGripperJaws) {
      gripper_inputs_[index].status_word = status_word;
    }
  }

  void set_gripper_cst_gain(int32_t pulses_per_permil_cycle) noexcept {
    gripper_cst_pulses_per_permil_cycle_ = pulses_per_permil_cycle;
  }

  void set_ft_raw(const FtRawPdo& pdo) noexcept { ft_raw_ = pdo; }
  void set_ul_raw(const UlRawPdo& pdo) noexcept { ul_raw_ = pdo; }
  void set_io_raw(const IoRawPdo& pdo) noexcept { io_raw_ = pdo; }

 private:
  // [RT]
  static void step_simulated_drive(DriveInput& in,
                                   const DriveOutput& out,
                                   bool& fault_injected,
                                   bool& prev_reset_bit,
                                   int32_t cst_gain_pulses_per_permil) noexcept {
    const bool cur_reset_bit = (out.control_word & 0x0080U) != 0U;
    const bool reset_rising_edge = cur_reset_bit && !prev_reset_bit;
    prev_reset_bit = cur_reset_bit;

    if (fault_injected) {
      in.status_word = 0x0008U;  // Fault
      in.error_code = 0x2310U;
      in.actual_vel_pulses_s = 0;
      in.actual_torque_permil = 0;
      if (reset_rising_edge) {
        fault_injected = false;
        in.error_code = 0;
        in.status_word = 0x0040U;  // SwitchOnDisabled
      }
      return;
    }

    const Ds402State cur = decode_ds402_state(in.status_word);
    const uint16_t cw = out.control_word;

    if (cw == static_cast<uint16_t>(Ds402Command::DisableVoltage)) {
      if (cur != Ds402State::NotReadyToSwitchOn) {
        in.status_word = 0x0040U;  // SwitchOnDisabled
      }
      in.actual_vel_pulses_s = 0;
      in.actual_torque_permil = 0;
    } else if (cw == static_cast<uint16_t>(Ds402Command::QuickStop)) {
      in.status_word = 0x0007U;  // QuickStopActive
      in.actual_vel_pulses_s = 0;
      in.actual_torque_permil = 0;
    } else if (cw == static_cast<uint16_t>(Ds402Command::Shutdown) &&
               (cur == Ds402State::SwitchOnDisabled || cur == Ds402State::QuickStopActive ||
                cur == Ds402State::OperationEnabled || cur == Ds402State::SwitchedOn)) {
      in.status_word = 0x0021U;  // ReadyToSwitchOn
      in.actual_vel_pulses_s = 0;
      in.actual_torque_permil = 0;
    } else if (cw == static_cast<uint16_t>(Ds402Command::SwitchOn) &&
               cur == Ds402State::ReadyToSwitchOn) {
      in.status_word = 0x0023U;  // SwitchedOn
      in.actual_vel_pulses_s = 0;
      in.actual_torque_permil = 0;
    } else if (cw == static_cast<uint16_t>(Ds402Command::EnableOperation) &&
               (cur == Ds402State::SwitchedOn || cur == Ds402State::OperationEnabled)) {
      in.status_word = 0x0027U;  // OperationEnabled
      in.op_mode_display = out.op_mode;
      if (out.op_mode == static_cast<int8_t>(OpMode::CyclicSyncTorque)) {
        const int64_t delta_pulses =
            static_cast<int64_t>(out.target_torque_permil) *
            static_cast<int64_t>(cst_gain_pulses_per_permil);
        const int64_t next_pos = std::clamp<int64_t>(
            static_cast<int64_t>(in.actual_pos_pulses) + delta_pulses,
            static_cast<int64_t>(std::numeric_limits<int32_t>::min()),
            static_cast<int64_t>(std::numeric_limits<int32_t>::max()));
        const int64_t vel_pulses_s = std::clamp<int64_t>(
            delta_pulses * 1000,
            static_cast<int64_t>(std::numeric_limits<int32_t>::min()),
            static_cast<int64_t>(std::numeric_limits<int32_t>::max()));
        in.actual_pos_pulses = static_cast<int32_t>(next_pos);
        in.actual_vel_pulses_s = static_cast<int32_t>(vel_pulses_s);
        in.actual_torque_permil = out.target_torque_permil;
      } else if (out.op_mode == static_cast<int8_t>(OpMode::CyclicSyncVelocity)) {
        const int64_t delta_pulses = static_cast<int64_t>(out.target_vel_pulses_s) / 1000;
        const int64_t next_pos = std::clamp<int64_t>(
            static_cast<int64_t>(in.actual_pos_pulses) + delta_pulses,
            static_cast<int64_t>(std::numeric_limits<int32_t>::min()),
            static_cast<int64_t>(std::numeric_limits<int32_t>::max()));
        in.actual_pos_pulses = static_cast<int32_t>(next_pos);
        in.actual_vel_pulses_s = out.target_vel_pulses_s;
        in.actual_torque_permil = out.target_torque_permil;
      } else {
        const int64_t delta_pulses =
            static_cast<int64_t>(out.target_pos_pulses) -
            static_cast<int64_t>(in.actual_pos_pulses);
        const int64_t vel_pulses_s = std::clamp<int64_t>(
            delta_pulses * 1000,
            static_cast<int64_t>(std::numeric_limits<int32_t>::min()),
            static_cast<int64_t>(std::numeric_limits<int32_t>::max()));
        in.actual_pos_pulses = out.target_pos_pulses;
        in.actual_vel_pulses_s = static_cast<int32_t>(vel_pulses_s);
      }
    }
  }

  std::size_t num_drives_ = 0;
  bool operational_ = false;
  std::array<DriveInput, kMaxJoints> inputs_{};
  std::array<DriveOutput, kMaxJoints> outputs_{};
  std::array<bool, kMaxJoints> fault_injected_{};
  std::array<bool, kMaxJoints> prev_reset_bit_{};

  std::array<DriveInput, kNumGripperJaws> gripper_inputs_{};
  std::array<DriveOutput, kNumGripperJaws> gripper_outputs_{};
  std::array<bool, kNumGripperJaws> gripper_fault_injected_{};
  std::array<bool, kNumGripperJaws> gripper_prev_reset_bit_{};

  // Default CST torque gain: at 1000 per-mil, advances 2500 pulses/ms (~2.2M pulses in ~0.88 s).
  int32_t arm_cst_pulses_per_permil_cycle_ = 1;
  int32_t gripper_cst_pulses_per_permil_cycle_ = 3;

  FtRawPdo ft_raw_{};
  UlRawPdo ul_raw_{};
  IoRawPdo io_raw_{};
  uint16_t io_out_bits_ = 0;
};

}  // namespace rcs::hal
