#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "core/types.hpp"
#include "hardware/drive_io.hpp"

namespace rcs::sensor {

// Published on topic "state/ft". Wrench expressed in sensor frame (N, Nm).
struct FtStatePod {
  MsgHeaderPod header{};
  std::array<double, kFtChannels> wrench_sensor_si{};  // [Fx, Fy, Fz (N), Mx, My, Mz (Nm)]
};

// Published on topic "state/ul". Distances in meters [d1..d8].
struct UlStatePod {
  MsgHeaderPod header{};
  std::array<double, kUlChannels> distances_m{};
};

class SensorHub {
 public:
  // Default calibrations matching TwinCAT Arm/Sensor.cpp hardware:
  //   FT: raw milli-units -> N / Nm (scale = 0.001, offset = 0.0)
  //   UL: 15-bit ADC -> meters: d_m = 0.001 * (raw_adc / 32768.0 * 240.0 + 10.0)
  static constexpr double kDefaultFtScale = 0.001;
  static constexpr double kDefaultUlScale = 0.001 * 240.0 / 32768.0;
  static constexpr double kDefaultUlOffset = -10.0 * 32768.0 / 240.0;

  SensorHub() noexcept {
    ft_scale_.fill(kDefaultFtScale);
    ft_offset_.fill(0.0);
    ul_scale_.fill(kDefaultUlScale);
    ul_offset_.fill(kDefaultUlOffset);
  }

  void set_ft_calibration(std::size_t ch, double scale, double offset) noexcept {
    if (ch < kFtChannels && std::isfinite(scale) && std::isfinite(offset)) {
      ft_scale_[ch] = scale;
      ft_offset_[ch] = offset;
    }
  }

  void set_ul_calibration(std::size_t ch, double scale, double offset) noexcept {
    if (ch < kUlChannels && std::isfinite(scale) && std::isfinite(offset)) {
      ul_scale_[ch] = scale;
      ul_offset_[ch] = offset;
    }
  }

  // [RT] Convert raw EtherCAT PDOs to validated SI sensor snapshots.
  void update(uint64_t now_ns,
              ClockDomain clock_domain,
              const hal::FtRawPdo& ft_raw,
              const hal::UlRawPdo& ul_raw) noexcept {
    ft_state_.header.seq = ++ft_seq_;
    ft_state_.header.stamp_ns = now_ns;
    ft_state_.header.clock_domain = clock_domain;
    bool ft_valid = ft_raw.valid;
    for (std::size_t i = 0; i < kFtChannels; ++i) {
      const double val = (static_cast<double>(ft_raw.raw_channels[i]) - ft_offset_[i]) * ft_scale_[i];
      if (!std::isfinite(val)) {
        ft_valid = false;
        ft_state_.wrench_sensor_si[i] = 0.0;
      } else {
        ft_state_.wrench_sensor_si[i] = val;
      }
    }
    ft_state_.header.valid = ft_valid;

    ul_state_.header.seq = ++ul_seq_;
    ul_state_.header.stamp_ns = now_ns;
    ul_state_.header.clock_domain = clock_domain;
    bool ul_valid = ul_raw.valid;
    for (std::size_t i = 0; i < kUlChannels; ++i) {
      const double val = (static_cast<double>(ul_raw.raw_adc[i]) - ul_offset_[i]) * ul_scale_[i];
      if (!std::isfinite(val)) {
        ul_valid = false;
        ul_state_.distances_m[i] = 0.0;
      } else {
        ul_state_.distances_m[i] = val;
      }
    }
    ul_state_.header.valid = ul_valid;
  }

  // [RT]
  const FtStatePod& ft_state() const noexcept { return ft_state_; }

  // [RT]
  const UlStatePod& ul_state() const noexcept { return ul_state_; }

 private:
  std::array<double, kFtChannels> ft_scale_{};
  std::array<double, kFtChannels> ft_offset_{};
  std::array<double, kUlChannels> ul_scale_{};
  std::array<double, kUlChannels> ul_offset_{};
  uint64_t ft_seq_ = 0;
  uint64_t ul_seq_ = 0;
  FtStatePod ft_state_{};
  UlStatePod ul_state_{};
};

}  // namespace rcs::sensor
