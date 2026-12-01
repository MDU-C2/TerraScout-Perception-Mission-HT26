#pragma once

#include <array>

#include "bms_interface.hpp"
#include "config.h"

// Command packet: 0xA5 | signed int32 linear velocity (mm/s, little-endian) |
// signed int32 angular velocity (mrad/s, little-endian) | XOR of preceding bytes.
//
// Telemetry packet: 0x5A | mode | motor-valid mask | four signed int32 ERPM |
// four motor fault bytes | BMS available | BMS fresh | voltage mV | current mA |
// temperature C | charge percent | cycle count | health percent | twelve cell
// voltages mV | design capacity mAh | remaining capacity mAh | fault flags |
// XOR of all preceding bytes. Multi-byte values are little-endian.
inline constexpr size_t NUC_TELEMETRY_PACKET_SIZE = 72;

struct NucTelemetry
{
  uint8_t mode = 0;  // 0 disabled, 1 manual, 2 autonomous
  uint8_t motor_valid_mask = 0;
  std::array<int32_t, 4> motor_erpm{};
  std::array<uint8_t, 4> motor_errors{};
  bool bms_available = false;
  bool bms_fresh = false;
  BmsInterface::BatteryStatus battery{};
};

uint8_t nuc_checksum(const uint8_t * packet);
std::array<uint8_t, NUC_TELEMETRY_PACKET_SIZE> nuc_encode_telemetry(
  const NucTelemetry & telemetry);
