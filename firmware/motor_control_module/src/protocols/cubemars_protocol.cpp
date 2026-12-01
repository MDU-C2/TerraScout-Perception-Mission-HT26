#include "cubemars_protocol.hpp"

namespace cubemars {
namespace {
int16_t read_signed16(const uint8_t *data)
{
    const int32_t raw = (uint16_t(data[0]) << 8) | data[1];
    return static_cast<int16_t>(raw >= 0x8000 ? raw - 0x10000 : raw);
}
}

Can::Frame encode_erpm(uint8_t motor_id, int32_t erpm)
{
    Can::Frame frame{};
    frame.id = (SET_ERPM_COMMAND << 8) | motor_id;
    frame.extended = true;
    frame.dlc = 4;
    const uint32_t raw = static_cast<uint32_t>(erpm);
    frame.data[0] = static_cast<uint8_t>(raw >> 24);
    frame.data[1] = static_cast<uint8_t>(raw >> 16);
    frame.data[2] = static_cast<uint8_t>(raw >> 8);
    frame.data[3] = static_cast<uint8_t>(raw);
    return frame;
}

uint32_t telemetry_can_id(uint8_t motor_id)
{
    return (STATUS_COMMAND << 8) | motor_id;
}

bool decode_telemetry(const Can::Frame &frame, Telemetry &output)
{
    if (!frame.extended || frame.rtr || frame.dlc != STATUS_DLC ||
        (frame.id >> 8) != STATUS_COMMAND) return false;

    Telemetry decoded;
    decoded.motor_id = static_cast<uint8_t>(frame.id);
    decoded.position_deg = read_signed16(frame.data) * 0.1f;
    decoded.motor_erpm = int32_t(read_signed16(frame.data + 2)) * 10;
    decoded.iq_current_a = read_signed16(frame.data + 4) * 0.01f;
    decoded.driver_temperature_c = static_cast<int8_t>(
        frame.data[6] >= 0x80 ? int(frame.data[6]) - 0x100 : frame.data[6]);
    decoded.error_code = frame.data[7];
    output = decoded;
    return true;
}

const char *describe_error(uint8_t error_code)
{
    switch (error_code) {
        case 0: return "no fault";
        case 1: return "motor over-temperature";
        case 2: return "over-current";
        case 3: return "over-voltage";
        case 4: return "under-voltage";
        case 5: return "encoder fault";
        case 6: return "MOSFET over-temperature";
        case 7: return "motor stall";
        default: return "unknown servo fault code";
    }
}

} // namespace cubemars
