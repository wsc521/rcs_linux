#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace rcs::hal::profiles {

// Hardware-independent PDO entry descriptor mirroring ec_pdo_entry_info_t.
struct PdoEntryDesc {
  uint16_t index = 0;
  uint8_t subindex = 0;
  uint8_t bit_length = 0;
};

// Vendor & Product IDs extracted from TwinCAT RCS_LOW.tsproj.
inline constexpr uint32_t kVendorPanasonic = 0x0000066FU;
inline constexpr uint32_t kProductPanasonicMcdln35be = 0x60380007U;  // P1, J4
inline constexpr uint32_t kProductPanasonicMddln55be = 0x60380009U;  // J1, J2, J3
inline constexpr uint32_t kProductPanasonicMbdln25be = 0x60380006U;  // J5, J6

inline constexpr uint32_t kVendorZeroErr = 0x5A65726FU;              // "Zero"
inline constexpr uint32_t kProductZeroErrDriver = 0x00029252U;       // ZHUA1, ZHUA2

inline constexpr uint32_t kVendorKunWeiTech = 0x00000EA3U;
inline constexpr uint32_t kProductKunWeiTechFt = 0x000C7011U;        // 6-axis FT sensor

inline constexpr uint32_t kVendorEvIo = 0x00000D37U;
inline constexpr uint32_t kProductEv0808a2 = 0x00080804U;            // 8ch 16-bit AI/AO (UL)
inline constexpr uint32_t kProductEx1616dn = 0x0C710004U;            // 16-bit DI/DO

inline constexpr uint32_t kVendorInovanceGr10 = 0x00100000U;
inline constexpr uint32_t kProductGr101616etne = 0x10F40912U;       // 16-bit DI/DO

// Standard DC SYNC0 activation word (0x0300 = SYNC0 enabled).
inline constexpr uint16_t kDcAssignActivateSync0 = 0x0300U;
inline constexpr uint32_t kDefaultCycleTimeNs = 1'000'000U;
inline constexpr int32_t kDefaultSync0ShiftNs = 250'000;

// ---------------------------------------------------------------------------
// Panasonic A6B Servo Drive (MCDLN35BE / MDDLN55BE / MBDLN25BE)
// Uses RxPDO 0x1601 (includes 0x6080 MaxMotorSpeed) and TxPDO 0x1A01 (pos/vel/torque).
// ---------------------------------------------------------------------------
inline constexpr uint16_t kPanasonicRxPdoIndex = 0x1601U;
inline constexpr uint16_t kPanasonicTxPdoIndex = 0x1A01U;

inline constexpr std::array<PdoEntryDesc, 7> kPanasonicRxPdoEntries = {{
    {0x6040U, 0x00U, 16U},  // Controlword
    {0x6060U, 0x00U, 8U},   // Modes of operation
    {0x6071U, 0x00U, 16U},  // Target torque
    {0x607AU, 0x00U, 32U},  // Target position
    {0x6080U, 0x00U, 32U},  // Max motor speed (RPM)
    {0x60B8U, 0x00U, 16U},  // Touch probe function
    {0x60FFU, 0x00U, 32U},  // Target velocity
}};

inline constexpr std::array<PdoEntryDesc, 9> kPanasonicTxPdoEntries = {{
    {0x603FU, 0x00U, 16U},  // Error code
    {0x6041U, 0x00U, 16U},  // Statusword
    {0x6061U, 0x00U, 8U},   // Modes of operation display
    {0x6064U, 0x00U, 32U},  // Position actual value
    {0x606CU, 0x00U, 32U},  // Velocity actual value
    {0x6077U, 0x00U, 16U},  // Torque actual value
    {0x60B9U, 0x00U, 16U},  // Touch probe status
    {0x60BAU, 0x00U, 32U},  // Touch probe pos1 pos value
    {0x60FDU, 0x00U, 32U},  // Digital inputs
}};

// ---------------------------------------------------------------------------
// ZeroErr Driver (Gripper ZHUA1 / ZHUA2)
// Matches RCS_LOW.tsproj active SM2=0x1600 and SM3=0x1A04 mappings.
// ---------------------------------------------------------------------------
inline constexpr uint16_t kZeroErrRxPdoIndex = 0x1600U;
inline constexpr uint16_t kZeroErrTxPdoIndex = 0x1A04U;

inline constexpr std::array<PdoEntryDesc, 5> kZeroErrRxPdoEntries = {{
    {0x607AU, 0x00U, 32U},  // Target position
    {0x6040U, 0x00U, 16U},  // Control word
    {0x6060U, 0x00U, 8U},   // Modes of operation
    {0x6071U, 0x00U, 16U},  // Target torque
    {0x0000U, 0x00U, 8U},   // Padding byte
}};

inline constexpr std::array<PdoEntryDesc, 6> kZeroErrTxPdoEntries = {{
    {0x6064U, 0x00U, 32U},  // Position actual value
    {0x60F4U, 0x00U, 32U},  // Following error actual value
    {0x6077U, 0x00U, 16U},  // Torque actual value
    {0x6041U, 0x00U, 16U},  // Status word
    {0x6061U, 0x00U, 8U},   // Mode of operation display
    {0x0000U, 0x00U, 8U},   // Padding byte
}};

// ---------------------------------------------------------------------------
// KunWeiTech 6-Axis FT Sensor
// ---------------------------------------------------------------------------
inline constexpr uint16_t kKunWeiFtRxPdoIndex = 0x1601U;
inline constexpr uint16_t kKunWeiFtTxPdoIndex = 0x1A02U;

inline constexpr std::array<PdoEntryDesc, 1> kKunWeiFtRxPdoEntries = {{
    {0x7010U, 0x01U, 32U},  // LED control
}};

inline constexpr std::array<PdoEntryDesc, 6> kKunWeiFtTxPdoEntries = {{
    {0x6020U, 0x01U, 32U},  // FloatFx (DINT raw)
    {0x6020U, 0x02U, 32U},  // FloatFy (DINT raw)
    {0x6020U, 0x03U, 32U},  // FloatFz (DINT raw)
    {0x6020U, 0x04U, 32U},  // FloatMx (DINT raw)
    {0x6020U, 0x05U, 32U},  // FloatMy (DINT raw)
    {0x6020U, 0x06U, 32U},  // FloatMz (DINT raw)
}};

// ---------------------------------------------------------------------------
// EV0808A2-V3.1 8-Channel 16-Bit ADC (Ultrasonic Distance Sensors)
// ---------------------------------------------------------------------------
inline constexpr uint16_t kEv0808RxPdoIndex = 0x1601U;
inline constexpr uint16_t kEv0808TxPdoIndex = 0x1A00U;

inline constexpr std::array<PdoEntryDesc, 8> kEv0808RxPdoEntries = {{
    {0x7020U, 0x01U, 16U},
    {0x7020U, 0x02U, 16U},
    {0x7020U, 0x03U, 16U},
    {0x7020U, 0x04U, 16U},
    {0x7020U, 0x05U, 16U},
    {0x7020U, 0x06U, 16U},
    {0x7020U, 0x07U, 16U},
    {0x7020U, 0x08U, 16U},
}};

inline constexpr std::array<PdoEntryDesc, 8> kEv0808TxPdoEntries = {{
    {0x6020U, 0x01U, 16U},
    {0x6020U, 0x02U, 16U},
    {0x6020U, 0x03U, 16U},
    {0x6020U, 0x04U, 16U},
    {0x6020U, 0x05U, 16U},
    {0x6020U, 0x06U, 16U},
    {0x6020U, 0x07U, 16U},
    {0x6020U, 0x08U, 16U},
}};

// ---------------------------------------------------------------------------
// Digital IO Modules: EX1616DN (16-bit word) and GR10_1616ETNE (2 x 8-bit)
// ---------------------------------------------------------------------------
inline constexpr uint16_t kEx1616RxPdoIndex = 0x1600U;
inline constexpr uint16_t kEx1616TxPdoIndex = 0x1A00U;

inline constexpr std::array<PdoEntryDesc, 1> kEx1616RxPdoEntries = {{
    {0x7000U, 0x01U, 16U},  // Digital16 OUT
}};

inline constexpr std::array<PdoEntryDesc, 1> kEx1616TxPdoEntries = {{
    {0x6000U, 0x01U, 16U},  // Digital16 IN
}};

inline constexpr uint16_t kGr10RxPdoIndex = 0x1700U;
inline constexpr uint16_t kGr10TxPdoIndex = 0x1B00U;

inline constexpr std::array<PdoEntryDesc, 2> kGr10RxPdoEntries = {{
    {0x6200U, 0x01U, 8U},   // Digital output 00..07
    {0x6200U, 0x02U, 8U},   // Digital output 10..17
}};

inline constexpr std::array<PdoEntryDesc, 2> kGr10TxPdoEntries = {{
    {0x6000U, 0x01U, 8U},   // Digital input 00..07
    {0x6000U, 0x02U, 8U},   // Digital input 10..17
}};

template <std::size_t N>
constexpr std::size_t pdo_total_bits(const std::array<PdoEntryDesc, N>& entries) noexcept {
  std::size_t bits = 0;
  for (const auto& e : entries) {
    bits += e.bit_length;
  }
  return bits;
}

}  // namespace rcs::hal::profiles
