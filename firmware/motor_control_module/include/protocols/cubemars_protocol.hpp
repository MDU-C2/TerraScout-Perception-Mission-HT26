#pragma once

#include "can.hpp"

namespace cubemars {

// Servo-mode protocol constants, independent of the board and motor installation.
inline constexpr uint32_t SET_ERPM_COMMAND = 3;
inline constexpr uint32_t STATUS_COMMAND = 0x29;
inline constexpr uint8_t STATUS_DLC = 8;

struct Telemetry {
    uint8_t motor_id = 0;
    float position_deg = 0.0f;
    int32_t motor_erpm = 0;
    float iq_current_a = 0.0f;
    int8_t driver_temperature_c = 0;
    uint8_t error_code = 0; // A code, not a bitmask; unknown values are preserved.
};

// Signed electrical motor RPM. No gearbox conversion, inversion, speed limiting
// or CAN transmission is performed here; those belong to the output layer.
Can::Frame encode_erpm(uint8_t motor_id, int32_t erpm);
uint32_t telemetry_can_id(uint8_t motor_id);

// Validate extended data-frame type, function ID and exact length, then decode
// big-endian servo feedback. On rejection, output is unchanged. Does not decide
// which motor IDs belong to the vehicle or timestamp/refresh an existing sample.
bool decode_telemetry(const Can::Frame &frame, Telemetry &output);
const char *describe_error(uint8_t error_code);

} // namespace cubemars
