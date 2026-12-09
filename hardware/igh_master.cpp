#include "hardware/igh_master.hpp"

#include <array>
#include <iomanip>
#include <iostream>
#include <vector>

#include "core/rt_clock.hpp"

namespace rcs::hal {

#if defined(RCS_ENABLE_IGH) && defined(__linux__)
namespace {

// Panasonic A6B SyncManager & PDO tables matching RCS_LOW.tsproj.
std::array<ec_pdo_entry_info_t, 7> panasonic_rx_entries = {{
    {0x6040U, 0x00U, 16U},
    {0x6060U, 0x00U, 8U},
    {0x6071U, 0x00U, 16U},
    {0x607AU, 0x00U, 32U},
    {0x6080U, 0x00U, 32U},
    {0x60B8U, 0x00U, 16U},
    {0x60FFU, 0x00U, 32U},
}};

std::array<ec_pdo_entry_info_t, 9> panasonic_tx_entries = {{
    {0x603FU, 0x00U, 16U},
    {0x6041U, 0x00U, 16U},
    {0x6061U, 0x00U, 8U},
    {0x6064U, 0x00U, 32U},
    {0x606CU, 0x00U, 32U},
    {0x6077U, 0x00U, 16U},
    {0x60B9U, 0x00U, 16U},
    {0x60BAU, 0x00U, 32U},
    {0x60FDU, 0x00U, 32U},
}};

std::array<ec_pdo_info_t, 1> panasonic_rx_pdos = {{
    {profiles::kPanasonicRxPdoIndex, 7U, panasonic_rx_entries.data()},
}};

std::array<ec_pdo_info_t, 1> panasonic_tx_pdos = {{
    {profiles::kPanasonicTxPdoIndex, 9U, panasonic_tx_entries.data()},
}};

std::array<ec_sync_info_t, 5> panasonic_syncs = {{
    {0U, EC_DIR_OUTPUT, 0U, nullptr, EC_WD_DISABLE},
    {1U, EC_DIR_INPUT, 0U, nullptr, EC_WD_DISABLE},
    {2U, EC_DIR_OUTPUT, 1U, panasonic_rx_pdos.data(), EC_WD_ENABLE},
    {3U, EC_DIR_INPUT, 1U, panasonic_tx_pdos.data(), EC_WD_DISABLE},
    {0xFFU, EC_DIR_INVALID, 0U, nullptr, EC_WD_DEFAULT},
}};

// ZeroErr Driver (Gripper ZHUA1 / ZHUA2) SyncManager & PDO tables.
std::array<ec_pdo_entry_info_t, 5> zero_err_rx_entries = {{
    {0x607AU, 0x00U, 32U},
    {0x6040U, 0x00U, 16U},
    {0x6060U, 0x00U, 8U},
    {0x6071U, 0x00U, 16U},
    {0x0000U, 0x00U, 8U},
}};

std::array<ec_pdo_entry_info_t, 6> zero_err_tx_entries = {{
    {0x6064U, 0x00U, 32U},
    {0x60F4U, 0x00U, 32U},
    {0x6077U, 0x00U, 16U},
    {0x6041U, 0x00U, 16U},
    {0x6061U, 0x00U, 8U},
    {0x0000U, 0x00U, 8U},
}};

std::array<ec_pdo_info_t, 1> zero_err_rx_pdos = {{
    {profiles::kZeroErrRxPdoIndex, 5U, zero_err_rx_entries.data()},
}};

std::array<ec_pdo_info_t, 1> zero_err_tx_pdos = {{
    {profiles::kZeroErrTxPdoIndex, 6U, zero_err_tx_entries.data()},
}};

std::array<ec_sync_info_t, 5> zero_err_syncs = {{
    {0U, EC_DIR_OUTPUT, 0U, nullptr, EC_WD_DISABLE},
    {1U, EC_DIR_INPUT, 0U, nullptr, EC_WD_DISABLE},
    {2U, EC_DIR_OUTPUT, 1U, zero_err_rx_pdos.data(), EC_WD_ENABLE},
    {3U, EC_DIR_INPUT, 1U, zero_err_tx_pdos.data(), EC_WD_DISABLE},
    {0xFFU, EC_DIR_INVALID, 0U, nullptr, EC_WD_DEFAULT},
}};

// KunWeiTech 6-Axis FT Sensor SyncManager & PDO tables.
std::array<ec_pdo_entry_info_t, 1> kun_wei_ft_rx_entries = {{
    {0x7010U, 0x01U, 32U},
}};

std::array<ec_pdo_entry_info_t, 6> kun_wei_ft_tx_entries = {{
    {0x6020U, 0x01U, 32U},
    {0x6020U, 0x02U, 32U},
    {0x6020U, 0x03U, 32U},
    {0x6020U, 0x04U, 32U},
    {0x6020U, 0x05U, 32U},
    {0x6020U, 0x06U, 32U},
}};

std::array<ec_pdo_info_t, 1> kun_wei_ft_rx_pdos = {{
    {profiles::kKunWeiFtRxPdoIndex, 1U, kun_wei_ft_rx_entries.data()},
}};

std::array<ec_pdo_info_t, 1> kun_wei_ft_tx_pdos = {{
    {profiles::kKunWeiFtTxPdoIndex, 6U, kun_wei_ft_tx_entries.data()},
}};

std::array<ec_sync_info_t, 5> kun_wei_ft_syncs = {{
    {0U, EC_DIR_OUTPUT, 0U, nullptr, EC_WD_DISABLE},
    {1U, EC_DIR_INPUT, 0U, nullptr, EC_WD_DISABLE},
    {2U, EC_DIR_OUTPUT, 1U, kun_wei_ft_rx_pdos.data(), EC_WD_DISABLE},
    {3U, EC_DIR_INPUT, 1U, kun_wei_ft_tx_pdos.data(), EC_WD_DISABLE},
    {0xFFU, EC_DIR_INVALID, 0U, nullptr, EC_WD_DEFAULT},
}};

// EV0808A2-V3.1 8-Channel ADC (UL sensors).
std::array<ec_pdo_entry_info_t, 8> ev0808_rx_entries = {{
    {0x7020U, 0x01U, 16U}, {0x7020U, 0x02U, 16U}, {0x7020U, 0x03U, 16U}, {0x7020U, 0x04U, 16U},
    {0x7020U, 0x05U, 16U}, {0x7020U, 0x06U, 16U}, {0x7020U, 0x07U, 16U}, {0x7020U, 0x08U, 16U},
}};

std::array<ec_pdo_entry_info_t, 8> ev0808_tx_entries = {{
    {0x6020U, 0x01U, 16U}, {0x6020U, 0x02U, 16U}, {0x6020U, 0x03U, 16U}, {0x6020U, 0x04U, 16U},
    {0x6020U, 0x05U, 16U}, {0x6020U, 0x06U, 16U}, {0x6020U, 0x07U, 16U}, {0x6020U, 0x08U, 16U},
}};

std::array<ec_pdo_info_t, 1> ev0808_rx_pdos = {{
    {profiles::kEv0808RxPdoIndex, 8U, ev0808_rx_entries.data()},
}};

std::array<ec_pdo_info_t, 1> ev0808_tx_pdos = {{
    {profiles::kEv0808TxPdoIndex, 8U, ev0808_tx_entries.data()},
}};

std::array<ec_sync_info_t, 5> ev0808_syncs = {{
    {0U, EC_DIR_OUTPUT, 0U, nullptr, EC_WD_DISABLE},
    {1U, EC_DIR_INPUT, 0U, nullptr, EC_WD_DISABLE},
    {2U, EC_DIR_OUTPUT, 1U, ev0808_rx_pdos.data(), EC_WD_DISABLE},
    {3U, EC_DIR_INPUT, 1U, ev0808_tx_pdos.data(), EC_WD_DISABLE},
    {0xFFU, EC_DIR_INVALID, 0U, nullptr, EC_WD_DEFAULT},
}};

// EX1616DN Digital IO.
std::array<ec_pdo_entry_info_t, 1> ex1616_rx_entries = {{{0x7000U, 0x01U, 16U}}};
std::array<ec_pdo_entry_info_t, 1> ex1616_tx_entries = {{{0x6000U, 0x01U, 16U}}};
std::array<ec_pdo_info_t, 1> ex1616_rx_pdos = {{{profiles::kEx1616RxPdoIndex, 1U, ex1616_rx_entries.data()}}};
std::array<ec_pdo_info_t, 1> ex1616_tx_pdos = {{{profiles::kEx1616TxPdoIndex, 1U, ex1616_tx_entries.data()}}};
std::array<ec_sync_info_t, 5> ex1616_syncs = {{
    {0U, EC_DIR_OUTPUT, 0U, nullptr, EC_WD_DISABLE},
    {1U, EC_DIR_INPUT, 0U, nullptr, EC_WD_DISABLE},
    {2U, EC_DIR_OUTPUT, 1U, ex1616_rx_pdos.data(), EC_WD_ENABLE},
    {3U, EC_DIR_INPUT, 1U, ex1616_tx_pdos.data(), EC_WD_DISABLE},
    {0xFFU, EC_DIR_INVALID, 0U, nullptr, EC_WD_DEFAULT},
}};

// GR10_1616ETNE Digital IO.
std::array<ec_pdo_entry_info_t, 2> gr10_rx_entries = {{{0x6200U, 0x01U, 8U}, {0x6200U, 0x02U, 8U}}};
std::array<ec_pdo_entry_info_t, 2> gr10_tx_entries = {{{0x6000U, 0x01U, 8U}, {0x6000U, 0x02U, 8U}}};
std::array<ec_pdo_info_t, 1> gr10_rx_pdos = {{{profiles::kGr10RxPdoIndex, 2U, gr10_rx_entries.data()}}};
std::array<ec_pdo_info_t, 1> gr10_tx_pdos = {{{profiles::kGr10TxPdoIndex, 2U, gr10_tx_entries.data()}}};
std::array<ec_sync_info_t, 5> gr10_syncs = {{
    {0U, EC_DIR_OUTPUT, 0U, nullptr, EC_WD_DISABLE},
    {1U, EC_DIR_INPUT, 0U, nullptr, EC_WD_DISABLE},
    {2U, EC_DIR_OUTPUT, 1U, gr10_rx_pdos.data(), EC_WD_ENABLE},
    {3U, EC_DIR_INPUT, 1U, gr10_tx_pdos.data(), EC_WD_DISABLE},
    {0xFFU, EC_DIR_INVALID, 0U, nullptr, EC_WD_DEFAULT},
}};

void configure_sm_watchdog(ec_slave_config_t* sc, uint16_t watchdog_ms) noexcept {
  if (sc == nullptr || watchdog_ms == 0) {
    return;
  }
  // ESC watchdog base tick = 40 ns; divider = 2498 => ~100 us per interval.
  constexpr uint16_t kDivider100Us = 2498U;
  const uint32_t intervals = static_cast<uint32_t>(watchdog_ms) * 10U;
  const uint16_t clamped_intervals = (intervals > 65535U) ? 65535U : static_cast<uint16_t>(intervals);
  ecrt_slave_config_watchdog(sc, kDivider100Us, clamped_intervals);
}

}  // namespace
#endif

bool IghMaster::init(std::size_t num_drives) {
  shutdown();
  if (!is_valid_igh_config(config_, num_drives)) {
    std::cerr << "[ERROR] IghMaster::init: invalid EtherCAT configuration for num_drives="
              << num_drives << ".\n";
    return false;
  }
  num_drives_ = num_drives;

#if defined(RCS_ENABLE_IGH) && defined(__linux__)
  master_ = ecrt_request_master(config_.master_index);
  if (master_ == nullptr) {
    std::cerr << "[ERROR] IghMaster::init: ecrt_request_master(" << config_.master_index
              << ") failed (check /dev/EtherCAT" << config_.master_index
              << " and ethercat.service).\n";
    return false;
  }

  domain_ = ecrt_master_create_domain(master_);
  if (domain_ == nullptr) {
    std::cerr << "[ERROR] IghMaster::init: ecrt_master_create_domain() failed.\n";
    shutdown();
    return false;
  }

  std::vector<ec_pdo_entry_reg_t> regs;
  regs.reserve(128);

  auto push_reg = [&](const EthercatSlaveBinding& b, uint16_t idx, uint8_t sub,
                      unsigned int* offset_ptr) {
    regs.push_back(
        ec_pdo_entry_reg_t{b.alias, b.position, b.vendor_id, b.product_code, idx, sub, offset_ptr, nullptr});
  };

  auto log_slave_err = [](const char* role, std::size_t idx, const EthercatSlaveBinding& b,
                          const char* step) {
    std::cerr << "[ERROR] IghMaster::init: " << step << " failed for " << role << "[" << idx
              << "] (alias=" << b.alias << ", pos=" << b.position << ", vid=0x" << std::hex
              << b.vendor_id << ", pid=0x" << b.product_code << std::dec << ").\n";
  };

  // 1. Arm Panasonic A6B drives.
  for (std::size_t i = 0; i < num_drives_; ++i) {
    const auto& b = config_.arm_slaves[i];
    ec_slave_config_t* sc =
        ecrt_master_slave_config(master_, b.alias, b.position, b.vendor_id, b.product_code);
    if (sc == nullptr) {
      log_slave_err("arm_joint", i, b, "ecrt_master_slave_config");
      shutdown();
      return false;
    }
    if (ecrt_slave_config_pdos(sc, EC_END, panasonic_syncs.data()) != 0) {
      log_slave_err("arm_joint", i, b, "ecrt_slave_config_pdos");
      shutdown();
      return false;
    }
    // Match TwinCAT ArmDrive::SetMotorsParams(): ProfileDec (0x6084) = max for rapid QuickStop.
    if (ecrt_slave_config_sdo32(sc, 0x6084U, 0x00U, 0xFFFFFFFFU) != 0) {
      log_slave_err("arm_joint", i, b, "ecrt_slave_config_sdo32(0x6084)");
      shutdown();
      return false;
    }
    if (config_.dc_sync_enable) {
      ecrt_slave_config_dc(sc, profiles::kDcAssignActivateSync0, config_.cycle_time_ns,
                           config_.dc_sync0_shift_ns, 0U, 0);
    }
    configure_sm_watchdog(sc, config_.sm_watchdog_ms);
    arm_sc_[i] = sc;

    auto& off = arm_offsets_[i];
    off.has_max_motor_speed = true;
    off.has_target_vel = true;
    off.has_error_code = true;
    off.has_actual_vel = true;

    push_reg(b, 0x6040U, 0x00U, &off.control_word);
    push_reg(b, 0x6060U, 0x00U, &off.op_mode);
    push_reg(b, 0x6071U, 0x00U, &off.target_torque);
    push_reg(b, 0x607AU, 0x00U, &off.target_pos);
    push_reg(b, 0x6080U, 0x00U, &off.max_motor_speed);
    push_reg(b, 0x60FFU, 0x00U, &off.target_vel);

    push_reg(b, 0x603FU, 0x00U, &off.error_code);
    push_reg(b, 0x6041U, 0x00U, &off.status_word);
    push_reg(b, 0x6061U, 0x00U, &off.op_mode_display);
    push_reg(b, 0x6064U, 0x00U, &off.actual_pos);
    push_reg(b, 0x606CU, 0x00U, &off.actual_vel);
    push_reg(b, 0x6077U, 0x00U, &off.actual_torque);
  }

  // 2. Gripper ZeroErr dual-jaw drives (ZHUA1, ZHUA2).
  if (config_.enable_gripper) {
    for (std::size_t i = 0; i < kNumGripperJaws; ++i) {
      const auto& b = config_.gripper_slaves[i];
      ec_slave_config_t* sc =
          ecrt_master_slave_config(master_, b.alias, b.position, b.vendor_id, b.product_code);
      if (sc == nullptr) {
        log_slave_err("gripper", i, b, "ecrt_master_slave_config");
        shutdown();
        return false;
      }
      if (ecrt_slave_config_pdos(sc, EC_END, zero_err_syncs.data()) != 0) {
        log_slave_err("gripper", i, b, "ecrt_slave_config_pdos");
        shutdown();
        return false;
      }
      if (config_.dc_sync_enable) {
        ecrt_slave_config_dc(sc, profiles::kDcAssignActivateSync0, config_.cycle_time_ns,
                             config_.dc_sync0_shift_ns, 0U, 0);
      }
      configure_sm_watchdog(sc, config_.sm_watchdog_ms);
      gripper_sc_[i] = sc;

      auto& off = gripper_offsets_[i];
      off.has_max_motor_speed = false;
      off.has_target_vel = false;
      off.has_error_code = false;
      off.has_actual_vel = false;

      push_reg(b, 0x607AU, 0x00U, &off.target_pos);
      push_reg(b, 0x6040U, 0x00U, &off.control_word);
      push_reg(b, 0x6060U, 0x00U, &off.op_mode);
      push_reg(b, 0x6071U, 0x00U, &off.target_torque);

      push_reg(b, 0x6064U, 0x00U, &off.actual_pos);
      push_reg(b, 0x6077U, 0x00U, &off.actual_torque);
      push_reg(b, 0x6041U, 0x00U, &off.status_word);
      push_reg(b, 0x6061U, 0x00U, &off.op_mode_display);
    }
  }

  // 3. KunWeiTech 6-axis FT sensor.
  if (config_.enable_ft) {
    const auto& b = config_.ft_slave;
    ft_sc_ = ecrt_master_slave_config(master_, b.alias, b.position, b.vendor_id, b.product_code);
    if (ft_sc_ == nullptr) {
      log_slave_err("ft_sensor", 0, b, "ecrt_master_slave_config");
      shutdown();
      return false;
    }
    if (ecrt_slave_config_pdos(ft_sc_, EC_END, kun_wei_ft_syncs.data()) != 0) {
      log_slave_err("ft_sensor", 0, b, "ecrt_slave_config_pdos");
      shutdown();
      return false;
    }
    for (std::size_t ch = 0; ch < kFtChannels; ++ch) {
      push_reg(b, 0x6020U, static_cast<uint8_t>(ch + 1U), &ft_in_offsets_[ch]);
    }
  }

  // 4. EV0808A2-V3.1 8-channel UL ADC.
  if (config_.enable_ul) {
    const auto& b = config_.ul_slave;
    ul_sc_ = ecrt_master_slave_config(master_, b.alias, b.position, b.vendor_id, b.product_code);
    if (ul_sc_ == nullptr) {
      log_slave_err("ul_sensor", 0, b, "ecrt_master_slave_config");
      shutdown();
      return false;
    }
    if (ecrt_slave_config_pdos(ul_sc_, EC_END, ev0808_syncs.data()) != 0) {
      log_slave_err("ul_sensor", 0, b, "ecrt_slave_config_pdos");
      shutdown();
      return false;
    }
    for (std::size_t ch = 0; ch < kUlChannels; ++ch) {
      push_reg(b, 0x6020U, static_cast<uint8_t>(ch + 1U), &ul_in_offsets_[ch]);
    }
  }

  // 5. Digital IO module (brake + indicator lamp).
  if (config_.io_model != IoSlaveModel::None) {
    const auto& b = config_.io_slave;
    io_sc_ = ecrt_master_slave_config(master_, b.alias, b.position, b.vendor_id, b.product_code);
    if (io_sc_ == nullptr) {
      log_slave_err("digital_io", 0, b, "ecrt_master_slave_config");
      shutdown();
      return false;
    }
    if (config_.io_model == IoSlaveModel::Ex1616dn) {
      if (ecrt_slave_config_pdos(io_sc_, EC_END, ex1616_syncs.data()) != 0) {
        log_slave_err("digital_io", 0, b, "ecrt_slave_config_pdos");
        shutdown();
        return false;
      }
      push_reg(b, 0x6000U, 0x01U, &io_in_lo_offset_);
      push_reg(b, 0x7000U, 0x01U, &io_out_lo_offset_);
    } else if (config_.io_model == IoSlaveModel::Gr101616etne) {
      if (ecrt_slave_config_pdos(io_sc_, EC_END, gr10_syncs.data()) != 0) {
        log_slave_err("digital_io", 0, b, "ecrt_slave_config_pdos");
        shutdown();
        return false;
      }
      push_reg(b, 0x6000U, 0x01U, &io_in_lo_offset_);
      push_reg(b, 0x6000U, 0x02U, &io_in_hi_offset_);
      push_reg(b, 0x6200U, 0x01U, &io_out_lo_offset_);
      push_reg(b, 0x6200U, 0x02U, &io_out_hi_offset_);
    }
    configure_sm_watchdog(io_sc_, config_.sm_watchdog_ms);
  }

  // Terminate PDO registration table.
  regs.push_back(ec_pdo_entry_reg_t{});
  if (ecrt_domain_reg_pdo_entry_list(domain_, regs.data()) != 0) {
    std::cerr << "[ERROR] IghMaster::init: ecrt_domain_reg_pdo_entry_list() failed "
                 "(verify slave alias/position/vendor_id/product_code and PDO mappings).\n";
    shutdown();
    return false;
  }

  if (config_.dc_sync_enable) {
    if (arm_sc_[0] != nullptr) {
      (void)ecrt_master_select_reference_clock(master_, arm_sc_[0]);
    }
    // IgH requires an initial application time before ecrt_master_activate() for DC start times.
    ecrt_master_application_time(master_, monotonic_now_ns());
  }

  if (ecrt_master_activate(master_) != 0) {
    std::cerr << "[ERROR] IghMaster::init: ecrt_master_activate() failed.\n";
    shutdown();
    return false;
  }

  domain_pd_ = ecrt_domain_data(domain_);
  if (domain_pd_ == nullptr) {
    std::cerr << "[ERROR] IghMaster::init: ecrt_domain_data() returned null.\n";
    shutdown();
    return false;
  }

  // Operational becomes true only after cycle_receive() observes EC_WC_COMPLETE and all slaves in OP.
  operational_ = false;
  fieldbus_status_ = FieldbusStatusPod{};
  dc_sync_counter_ = 0;
  return true;
#else
  operational_ = false;
  return false;
#endif
}

void IghMaster::shutdown() noexcept {
  operational_ = false;
  fieldbus_status_ = FieldbusStatusPod{};
#if defined(RCS_ENABLE_IGH) && defined(__linux__)
  if (master_ != nullptr) {
    ecrt_release_master(master_);
    master_ = nullptr;
  }
  domain_ = nullptr;
  domain_pd_ = nullptr;
  arm_sc_.fill(nullptr);
  gripper_sc_.fill(nullptr);
  ft_sc_ = nullptr;
  ul_sc_ = nullptr;
  io_sc_ = nullptr;
#endif
}

// [RT]
bool IghMaster::cycle_receive() noexcept {
#if defined(RCS_ENABLE_IGH) && defined(__linux__)
  if (master_ == nullptr || domain_ == nullptr || domain_pd_ == nullptr) {
    operational_ = false;
    return false;
  }

  // Latch application time at the start of each RT cycle (right after wakeup) so DC SYNC0
  // phase is unaffected by variable control/planning compute time later in the cycle.
  if (config_.dc_sync_enable) {
    ecrt_master_application_time(master_, monotonic_now_ns());
  }

  ecrt_master_receive(master_);
  ecrt_domain_process(domain_);

  ec_domain_state_t ds{};
  ecrt_domain_state(domain_, &ds);
  ec_master_state_t ms{};
  ecrt_master_state(master_, &ms);
  fieldbus_status_.link_up = (ms.link_up != 0U);
  fieldbus_status_.slaves_responding = ms.slaves_responding;
  fieldbus_status_.al_states = static_cast<uint8_t>(ms.al_states & 0xFFU);
  fieldbus_status_.wc_state = static_cast<uint8_t>(ds.wc_state);
  fieldbus_status_.working_counter = ds.working_counter;

  const bool wc_ok = (ds.wc_state == EC_WC_COMPLETE) && (ms.link_up != 0U);
  bool all_slaves_op = wc_ok;

  for (std::size_t i = 0; i < num_drives_; ++i) {
    ec_slave_config_state_t scs{};
    ecrt_slave_config_state(arm_sc_[i], &scs);
    auto& in = inputs_[i];
    const auto& off = arm_offsets_[i];
    in.online = wc_ok && (scs.online != 0U) && (scs.operational != 0U);
    all_slaves_op = all_slaves_op && in.online;
    // Only overwrite PDO values when the domain working counter is valid and this slave is online;
    // preserving last-known actual_pos_pulses prevents zero-position jumps on transient drop-outs.
    if (wc_ok && scs.online != 0U) {
      in.status_word = EC_READ_U16(domain_pd_ + off.status_word);
      in.op_mode_display = EC_READ_S8(domain_pd_ + off.op_mode_display);
      in.actual_pos_pulses = EC_READ_S32(domain_pd_ + off.actual_pos);
      in.actual_vel_pulses_s = off.has_actual_vel ? EC_READ_S32(domain_pd_ + off.actual_vel) : 0;
      in.actual_torque_permil = EC_READ_S16(domain_pd_ + off.actual_torque);
      in.error_code = off.has_error_code ? EC_READ_U16(domain_pd_ + off.error_code) : 0U;
    }
  }

  if (config_.enable_gripper) {
    for (std::size_t i = 0; i < kNumGripperJaws; ++i) {
      ec_slave_config_state_t scs{};
      ecrt_slave_config_state(gripper_sc_[i], &scs);
      auto& in = gripper_inputs_[i];
      const auto& off = gripper_offsets_[i];
      in.online = wc_ok && (scs.online != 0U) && (scs.operational != 0U);
      all_slaves_op = all_slaves_op && in.online;
      if (wc_ok && scs.online != 0U) {
        in.status_word = EC_READ_U16(domain_pd_ + off.status_word);
        in.op_mode_display = EC_READ_S8(domain_pd_ + off.op_mode_display);
        in.actual_pos_pulses = EC_READ_S32(domain_pd_ + off.actual_pos);
        in.actual_vel_pulses_s = 0;
        in.actual_torque_permil = EC_READ_S16(domain_pd_ + off.actual_torque);
        in.error_code = 0U;
      }
    }
  }

  if (config_.enable_ft && ft_sc_ != nullptr) {
    ec_slave_config_state_t scs{};
    ecrt_slave_config_state(ft_sc_, &scs);
    ft_raw_.valid = wc_ok && (scs.online != 0U) && (scs.operational != 0U);
    all_slaves_op = all_slaves_op && ft_raw_.valid;
    for (std::size_t ch = 0; ch < kFtChannels; ++ch) {
      ft_raw_.raw_channels[ch] = EC_READ_S32(domain_pd_ + ft_in_offsets_[ch]);
    }
  }

  if (config_.enable_ul && ul_sc_ != nullptr) {
    ec_slave_config_state_t scs{};
    ecrt_slave_config_state(ul_sc_, &scs);
    ul_raw_.valid = wc_ok && (scs.online != 0U) && (scs.operational != 0U);
    all_slaves_op = all_slaves_op && ul_raw_.valid;
    for (std::size_t ch = 0; ch < kUlChannels; ++ch) {
      ul_raw_.raw_adc[ch] = EC_READ_S16(domain_pd_ + ul_in_offsets_[ch]);
    }
  }

  if (config_.io_model != IoSlaveModel::None && io_sc_ != nullptr) {
    ec_slave_config_state_t scs{};
    ecrt_slave_config_state(io_sc_, &scs);
    io_raw_.valid = wc_ok && (scs.online != 0U) && (scs.operational != 0U);
    all_slaves_op = all_slaves_op && io_raw_.valid;
    if (config_.io_model == IoSlaveModel::Ex1616dn) {
      io_raw_.digital_inputs = EC_READ_U16(domain_pd_ + io_in_lo_offset_);
    } else if (config_.io_model == IoSlaveModel::Gr101616etne) {
      const uint8_t lo = EC_READ_U8(domain_pd_ + io_in_lo_offset_);
      const uint8_t hi = EC_READ_U8(domain_pd_ + io_in_hi_offset_);
      io_raw_.digital_inputs = static_cast<uint16_t>(lo) | (static_cast<uint16_t>(hi) << 8U);
    }
  }

  operational_ = all_slaves_op;
  return operational_;
#else
  return operational_;
#endif
}

// [RT]
void IghMaster::cycle_send() noexcept {
#if defined(RCS_ENABLE_IGH) && defined(__linux__)
  if (master_ == nullptr || domain_ == nullptr || domain_pd_ == nullptr) {
    return;
  }

  for (std::size_t i = 0; i < num_drives_; ++i) {
    const auto& out = outputs_[i];
    const auto& off = arm_offsets_[i];
    EC_WRITE_U16(domain_pd_ + off.control_word, out.control_word);
    EC_WRITE_S8(domain_pd_ + off.op_mode, out.op_mode);
    EC_WRITE_S16(domain_pd_ + off.target_torque, out.target_torque_permil);
    EC_WRITE_S32(domain_pd_ + off.target_pos, out.target_pos_pulses);
    if (off.has_max_motor_speed) {
      EC_WRITE_U32(domain_pd_ + off.max_motor_speed, out.max_motor_speed_rpm);
    }
    if (off.has_target_vel) {
      EC_WRITE_S32(domain_pd_ + off.target_vel, out.target_vel_pulses_s);
    }
  }

  if (config_.enable_gripper) {
    for (std::size_t i = 0; i < kNumGripperJaws; ++i) {
      const auto& out = gripper_outputs_[i];
      const auto& off = gripper_offsets_[i];
      EC_WRITE_S32(domain_pd_ + off.target_pos, out.target_pos_pulses);
      EC_WRITE_U16(domain_pd_ + off.control_word, out.control_word);
      EC_WRITE_S8(domain_pd_ + off.op_mode, out.op_mode);
      EC_WRITE_S16(domain_pd_ + off.target_torque, out.target_torque_permil);
    }
  }

  if (config_.io_model == IoSlaveModel::Ex1616dn && io_sc_ != nullptr) {
    EC_WRITE_U16(domain_pd_ + io_out_lo_offset_, io_out_bits_);
  } else if (config_.io_model == IoSlaveModel::Gr101616etne && io_sc_ != nullptr) {
    EC_WRITE_U8(domain_pd_ + io_out_lo_offset_, static_cast<uint8_t>(io_out_bits_ & 0x00FFU));
    EC_WRITE_U8(domain_pd_ + io_out_hi_offset_, static_cast<uint8_t>((io_out_bits_ >> 8U) & 0x00FFU));
  }

  if (config_.dc_sync_enable) {
    if ((dc_sync_counter_++ & 0x01U) == 0U) {
#if defined(EC_HAVE_SYNC_TO)
      ecrt_master_sync_reference_clock_to(master_, monotonic_now_ns());
#else
      ecrt_master_sync_reference_clock(master_);
#endif
    }
    ecrt_master_sync_slave_clocks(master_);
  }

  ecrt_domain_queue(domain_);
  ecrt_master_send(master_);
#endif
}

}  // namespace rcs::hal
