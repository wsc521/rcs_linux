#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "core/types.hpp"
#include "hardware/ethercat_master.hpp"
#include "hardware/ethercat_profiles.hpp"

#if defined(RCS_ENABLE_IGH) && defined(__linux__)
#include <ecrt.h>
#endif

namespace rcs::hal {

struct EthercatSlaveBinding {
  uint16_t alias = 0;
  uint16_t position = 0;
  uint32_t vendor_id = 0;
  uint32_t product_code = 0;

  constexpr bool is_configured() const noexcept {
    return vendor_id != 0U && product_code != 0U;
  }
};

enum class IoSlaveModel : uint8_t {
  None = 0,
  Ex1616dn = 1,
  Gr101616etne = 2,
};

struct IghMasterConfig {
  uint32_t master_index = 0;
  uint32_t cycle_time_ns = profiles::kDefaultCycleTimeNs;
  bool dc_sync_enable = true;
  int32_t dc_sync0_shift_ns = profiles::kDefaultSync0ShiftNs;
  uint16_t sm_watchdog_ms = 100;

  std::array<EthercatSlaveBinding, kMaxJoints> arm_slaves{};

  bool enable_gripper = false;
  std::array<EthercatSlaveBinding, kNumGripperJaws> gripper_slaves{};

  bool enable_ft = false;
  EthercatSlaveBinding ft_slave{};

  bool enable_ul = false;
  EthercatSlaveBinding ul_slave{};

  IoSlaveModel io_model = IoSlaveModel::None;
  EthercatSlaveBinding io_slave{};
};

// Default TBM hardware binding matching TwinCAT RCS_LOW.tsproj slave identities.
// Uses EEPROM alias binding (position=0) so physical cabling order is decoupled.
inline IghMasterConfig make_default_tbm_igh_config() noexcept {
  IghMasterConfig cfg{};
  cfg.master_index = 0;
  cfg.cycle_time_ns = profiles::kDefaultCycleTimeNs;
  cfg.dc_sync_enable = true;
  cfg.dc_sync0_shift_ns = profiles::kDefaultSync0ShiftNs;
  cfg.sm_watchdog_ms = 100;

  // Arm joints P1..J6 (Panasonic A6B)
  cfg.arm_slaves[0] = {101, 0, profiles::kVendorPanasonic, profiles::kProductPanasonicMcdln35be};
  cfg.arm_slaves[1] = {102, 0, profiles::kVendorPanasonic, profiles::kProductPanasonicMddln55be};
  cfg.arm_slaves[2] = {103, 0, profiles::kVendorPanasonic, profiles::kProductPanasonicMddln55be};
  cfg.arm_slaves[3] = {104, 0, profiles::kVendorPanasonic, profiles::kProductPanasonicMddln55be};
  cfg.arm_slaves[4] = {105, 0, profiles::kVendorPanasonic, profiles::kProductPanasonicMcdln35be};
  cfg.arm_slaves[5] = {106, 0, profiles::kVendorPanasonic, profiles::kProductPanasonicMbdln25be};
  cfg.arm_slaves[6] = {107, 0, profiles::kVendorPanasonic, profiles::kProductPanasonicMbdln25be};

  // Gripper dual jaws ZHUA1 / ZHUA2 (ZeroErr)
  cfg.enable_gripper = true;
  cfg.gripper_slaves[0] = {111, 0, profiles::kVendorZeroErr, profiles::kProductZeroErrDriver};
  cfg.gripper_slaves[1] = {112, 0, profiles::kVendorZeroErr, profiles::kProductZeroErrDriver};

  // Sensors & IO
  cfg.enable_ft = true;
  cfg.ft_slave = {201, 0, profiles::kVendorKunWeiTech, profiles::kProductKunWeiTechFt};

  cfg.enable_ul = true;
  cfg.ul_slave = {202, 0, profiles::kVendorEvIo, profiles::kProductEv0808a2};

  cfg.io_model = IoSlaveModel::Ex1616dn;
  cfg.io_slave = {203, 0, profiles::kVendorEvIo, profiles::kProductEx1616dn};
  return cfg;
}

// Validates that an IghMasterConfig has non-zero cycle timing, valid slave IDs,
// and unique (alias, position) bindings across all enabled devices.
inline bool is_valid_igh_config(const IghMasterConfig& cfg, std::size_t num_drives) noexcept {
  if (num_drives == 0 || num_drives > kMaxJoints || cfg.cycle_time_ns == 0) {
    return false;
  }

  constexpr std::size_t kMaxTotalSlaves = kMaxJoints + kNumGripperJaws + 3;
  std::array<EthercatSlaveBinding, kMaxTotalSlaves> active{};
  std::size_t active_count = 0;

  auto register_slave = [&](const EthercatSlaveBinding& b) noexcept -> bool {
    if (!b.is_configured()) {
      return false;
    }
    for (std::size_t k = 0; k < active_count; ++k) {
      if (active[k].alias == b.alias && active[k].position == b.position) {
        return false;
      }
    }
    active[active_count++] = b;
    return true;
  };

  for (std::size_t i = 0; i < num_drives; ++i) {
    if (!register_slave(cfg.arm_slaves[i])) {
      return false;
    }
  }
  if (cfg.enable_gripper) {
    for (std::size_t i = 0; i < kNumGripperJaws; ++i) {
      if (!register_slave(cfg.gripper_slaves[i])) {
        return false;
      }
    }
  }
  if (cfg.enable_ft && !register_slave(cfg.ft_slave)) {
    return false;
  }
  if (cfg.enable_ul && !register_slave(cfg.ul_slave)) {
    return false;
  }
  if (cfg.io_model != IoSlaveModel::None && !register_slave(cfg.io_slave)) {
    return false;
  }
  return true;
}

// Concrete Linux IgH EtherCAT master backend (libethercat / ecrt.h).
class IghMaster final : public EthercatMaster {
 public:
  explicit IghMaster(uint32_t master_index = 0) noexcept {
    config_ = make_default_tbm_igh_config();
    config_.master_index = master_index;
  }

  explicit IghMaster(const IghMasterConfig& config) noexcept : config_(config) {}

  ~IghMaster() override { shutdown(); }

  bool init(std::size_t num_drives) override;
  void shutdown() noexcept override;

  // [RT]
  bool cycle_receive() noexcept override;

  // [RT]
  void cycle_send() noexcept override;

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
  FieldbusStatusPod fieldbus_status() const noexcept override { return fieldbus_status_; }

  std::size_t num_drives() const noexcept override { return num_drives_; }

  std::size_t num_gripper_drives() const noexcept override {
    return config_.enable_gripper ? kNumGripperJaws : 0;
  }

  const IghMasterConfig& config() const noexcept { return config_; }

 private:
  struct DrivePdoOffsets {
    unsigned int control_word = 0;
    unsigned int op_mode = 0;
    unsigned int target_torque = 0;
    unsigned int target_pos = 0;
    unsigned int max_motor_speed = 0;
    unsigned int target_vel = 0;

    unsigned int error_code = 0;
    unsigned int status_word = 0;
    unsigned int op_mode_display = 0;
    unsigned int actual_pos = 0;
    unsigned int actual_vel = 0;
    unsigned int actual_torque = 0;

    bool has_max_motor_speed = false;
    bool has_target_vel = false;
    bool has_error_code = false;
    bool has_actual_vel = false;
  };

  IghMasterConfig config_{};
  std::size_t num_drives_ = 0;
  bool operational_ = false;
  FieldbusStatusPod fieldbus_status_{};

  std::array<DriveInput, kMaxJoints> inputs_{};
  std::array<DriveOutput, kMaxJoints> outputs_{};
  std::array<DriveInput, kNumGripperJaws> gripper_inputs_{};
  std::array<DriveOutput, kNumGripperJaws> gripper_outputs_{};
  FtRawPdo ft_raw_{};
  UlRawPdo ul_raw_{};
  IoRawPdo io_raw_{};
  uint16_t io_out_bits_ = 0;

#if defined(RCS_ENABLE_IGH) && defined(__linux__)
  uint32_t dc_sync_counter_ = 0;
  std::array<DrivePdoOffsets, kMaxJoints> arm_offsets_{};
  std::array<DrivePdoOffsets, kNumGripperJaws> gripper_offsets_{};
  std::array<unsigned int, kFtChannels> ft_in_offsets_{};
  std::array<unsigned int, kUlChannels> ul_in_offsets_{};
  unsigned int io_in_lo_offset_ = 0;
  unsigned int io_in_hi_offset_ = 0;
  unsigned int io_out_lo_offset_ = 0;
  unsigned int io_out_hi_offset_ = 0;

  ec_master_t* master_ = nullptr;
  ec_domain_t* domain_ = nullptr;
  uint8_t* domain_pd_ = nullptr;
  std::array<ec_slave_config_t*, kMaxJoints> arm_sc_{};
  std::array<ec_slave_config_t*, kNumGripperJaws> gripper_sc_{};
  ec_slave_config_t* ft_sc_ = nullptr;
  ec_slave_config_t* ul_sc_ = nullptr;
  ec_slave_config_t* io_sc_ = nullptr;
#endif
};

}  // namespace rcs::hal
