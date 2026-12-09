#pragma once

#include <cmath>
#include <cstdint>

#include "core/types.hpp"

namespace rcs::arm {

// Pure POD output representing both IO_16 hardware bitmask and logical RGB/buzzer signals.
// Bit 0 (0x0001) of IO_16 is reserved for hardware brake release and never modified by ArmIndicator.
struct IndicatorOutputPod {
  uint16_t io_16_bits = 0;
  bool red = false;
  bool green = false;
  bool yellow = false;
  bool blink = false;
  bool buzzer = false;
};

// External status indicator (RGB lamp + buzzer) ported from TwinCAT CArmIndicator.
class ArmIndicator {
 public:
  static constexpr uint16_t kBitBrake = 0x0001U;   // Reserved for ArmController brake release
  static constexpr uint16_t kBitRed = 0x0008U;
  static constexpr uint16_t kBitGreen = 0x0010U;
  static constexpr uint16_t kBitOrange = 0x0020U;
  static constexpr uint16_t kBitBuzzer = 0x0040U;
  static constexpr uint16_t kMaskOwned = kBitRed | kBitGreen | kBitOrange | kBitBuzzer;

  void init(double blink_frequency_hz = 1.0, double cycle_time_s = kCycleTimeS) noexcept {
    cycle_time_s_ = (std::isfinite(cycle_time_s) && cycle_time_s > 1e-6) ? cycle_time_s : kCycleTimeS;
    mode_ = Mode::Off;
    blink_counter_ = 0;
    set_blink_frequency_hz(blink_frequency_hz);
    output_ = IndicatorOutputPod{};
  }

  // [RT]
  void set_blink_frequency_hz(double hz) noexcept {
    const double safe_hz = (std::isfinite(hz) && hz >= 1e-9) ? hz : 1.0;
    const double half_period_s = 0.5 / safe_hz;
    double ticks = half_period_s / cycle_time_s_;
    if (ticks < 1.0) {
      ticks = 1.0;
    } else if (ticks > 4294967295.0) {
      ticks = 4294967295.0;
    }
    blink_half_period_ticks_ = static_cast<uint32_t>(std::llround(ticks));
    blink_counter_ = 0;
  }

  // [RT] Update lamp and buzzer pattern from current ArmState and active motion flag.
  void update(ArmState state, bool motion_active) noexcept {
    const Mode next_mode = state_to_mode(state);
    if (next_mode != mode_) {
      mode_ = next_mode;
      blink_counter_ = 0;
    }

    uint16_t bits = 0;
    switch (mode_) {
      case Mode::Red:
        bits = kBitRed;
        break;
      case Mode::Green:
        bits = kBitGreen;
        break;
      case Mode::Orange:
        bits = kBitOrange;
        break;
      case Mode::Blink:
        if (motion_active) {
          const uint32_t h = (blink_half_period_ticks_ < 1U) ? 1U : blink_half_period_ticks_;
          const bool on = ((blink_counter_ / h) & 1U) == 0U;
          bits = on ? kMaskOwned : 0U;
        } else {
          bits = kBitGreen;
        }
        break;
      case Mode::Off:
      default:
        bits = 0;
        break;
    }

    output_.io_16_bits = static_cast<uint16_t>(bits & kMaskOwned);
    output_.red = (bits & kBitRed) != 0U;
    output_.green = (bits & kBitGreen) != 0U;
    output_.yellow = (bits & kBitOrange) != 0U;
    output_.buzzer = (bits & kBitBuzzer) != 0U;
    output_.blink = (mode_ == Mode::Blink);
    ++blink_counter_;
  }

  // [RT] Merge indicator bits into IO_16 word without disturbing bit 0 (brake) or other bits.
  void apply_to_io16(uint16_t& io_16) const noexcept {
    io_16 = static_cast<uint16_t>((io_16 & ~kMaskOwned) | (output_.io_16_bits & kMaskOwned));
  }

  // [RT]
  const IndicatorOutputPod& output() const noexcept { return output_; }

 private:
  enum class Mode : uint8_t {
    Off = 0,
    Red = 1,
    Green = 2,
    Orange = 3,
    Blink = 4,
  };

  static constexpr Mode state_to_mode(ArmState state) noexcept {
    switch (state) {
      case ArmState::Error:
        return Mode::Red;
      case ArmState::Idle:
        return Mode::Green;
      case ArmState::Moving:
        return Mode::Blink;
      case ArmState::Disabled:
      case ArmState::EnableWait:
      case ArmState::Paused:
      default:
        return Mode::Orange;
    }
  }

  double cycle_time_s_ = kCycleTimeS;
  Mode mode_ = Mode::Off;
  uint32_t blink_counter_ = 0;
  uint32_t blink_half_period_ticks_ = 500;
  IndicatorOutputPod output_{};
};

}  // namespace rcs::arm
