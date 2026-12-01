#include "nuc_protocol.hpp"

namespace {

void append_u16(
  std::array<uint8_t, NUC_TELEMETRY_PACKET_SIZE> & packet, size_t & offset,
  uint16_t value)
{
  packet[offset++] = static_cast<uint8_t>(value);
  packet[offset++] = static_cast<uint8_t>(value >> 8);
}

void append_u32(
  std::array<uint8_t, NUC_TELEMETRY_PACKET_SIZE> & packet, size_t & offset,
  uint32_t value)
{
  for (unsigned shift = 0; shift < 32; shift += 8)
    packet[offset++] = static_cast<uint8_t>(value >> shift);
}

}  // namespace

uint8_t nuc_checksum(const uint8_t * packet)
{
  uint8_t checksum = 0;
  for (size_t i = 0; i < config::NUC_PACKET_SIZE - 1; ++i) {
    checksum ^= packet[i];
  }
  return checksum;
}

std::array<uint8_t, NUC_TELEMETRY_PACKET_SIZE> nuc_encode_telemetry(
  const NucTelemetry & telemetry)
{
  std::array<uint8_t, NUC_TELEMETRY_PACKET_SIZE> packet{};
  size_t offset = 0;
  packet[offset++] = 0x5A;
  packet[offset++] = telemetry.mode;
  packet[offset++] = telemetry.motor_valid_mask;
  for (const int32_t erpm : telemetry.motor_erpm)
    append_u32(packet, offset, static_cast<uint32_t>(erpm));
  for (const uint8_t error : telemetry.motor_errors)
    packet[offset++] = error;
  packet[offset++] = telemetry.bms_available ? 1 : 0;
  packet[offset++] = telemetry.bms_fresh ? 1 : 0;
  append_u16(packet, offset, telemetry.battery.pack_voltage_mv);
  append_u32(packet, offset, static_cast<uint32_t>(telemetry.battery.current_ma));
  append_u16(packet, offset, static_cast<uint16_t>(telemetry.battery.temperature_c));
  append_u16(packet, offset, telemetry.battery.charge_pct);
  append_u16(packet, offset, telemetry.battery.cycle_count);
  append_u16(packet, offset, static_cast<uint16_t>(telemetry.battery.health_pct));
  for (const uint16_t cell_mv : telemetry.battery.cell_voltages_mv)
    append_u16(packet, offset, cell_mv);
  append_u16(packet, offset, telemetry.battery.design_capacity_mah);
  append_u16(packet, offset, telemetry.battery.remaining_capacity_mah);
  append_u32(packet, offset, telemetry.battery.fault_flags);
  packet[offset] = 0;
  for (size_t i = 0; i < offset; ++i)
    packet[offset] ^= packet[i];
  return packet;
}
