#pragma once

#include <cstddef>

#include "hardware/drive_io.hpp"

namespace rcs::hal {

// Hardware-independent EtherCAT master interface implemented by IgHMaster (Linux RT)
// and SimMaster (--sim offline simulation).
class EthercatMaster {
 public:
  virtual ~EthercatMaster() = default;

  virtual bool init(std::size_t num_drives) = 0;
  virtual void shutdown() noexcept = 0;

  // [RT] Receive Rx/Tx PDO snapshot from the fieldbus at the start of each 1 ms cycle.
  virtual bool cycle_receive() noexcept = 0;

  // [RT] Commit updated RxPDO outputs to the fieldbus at the end of each 1 ms cycle.
  virtual void cycle_send() noexcept = 0;

  // [RT]
  virtual const DriveInput& drive_input(std::size_t index) const noexcept = 0;

  // [RT]
  virtual DriveOutput& drive_output(std::size_t index) noexcept = 0;

  // [RT]
  virtual const DriveInput& gripper_input(std::size_t index) const noexcept = 0;

  // [RT]
  virtual DriveOutput& gripper_output(std::size_t index) noexcept = 0;

  // [RT]
  virtual const FtRawPdo& ft_raw() const noexcept = 0;

  // [RT]
  virtual const UlRawPdo& ul_raw() const noexcept = 0;

  // [RT]
  virtual const IoRawPdo& io_raw() const noexcept = 0;

  // [RT]
  virtual uint16_t& io_output_bits() noexcept = 0;

  // [RT]
  virtual bool is_operational() const noexcept = 0;

  // [RT]
  virtual FieldbusStatusPod fieldbus_status() const noexcept { return FieldbusStatusPod{}; }

  virtual std::size_t num_drives() const noexcept = 0;

  virtual std::size_t num_gripper_drives() const noexcept = 0;
};

}  // namespace rcs::hal
