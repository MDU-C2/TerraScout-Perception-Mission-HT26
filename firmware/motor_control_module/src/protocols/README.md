# Device and host protocols

| Module | Responsibility | Transport |
|---|---|---|
| `cubemars_protocol` | Encode ERPM commands; validate/decode servo telemetry and describe fault codes | CAN |
| `nuc_protocol` | Define the existing NUC packet convention and XOR checksum | UART |
| `bms_interface` | Assemble Tattu transfers; check framing/CRC; decode measurements and faults; track sample freshness | CAN |

Headers are in `include/protocols/`. `cubemars::encode_erpm()` names the electrical unit
explicitly; its byte layout is unchanged from the former `encode_rpm()`.

The NUC packet remains `A5`, two little-endian signed int32 ERPM values, then
XOR of the preceding nine bytes. Values use physical motor signs: forward is
negative on the left and positive on the right. Packet reading/decoding still
lives in `apps/vehicle_main.cpp`; this module is not yet a full stream parser.
CubeMars telemetry is decoded here; application motor-ID membership, sample
age and stop decisions remain in the vehicle application.

BmsInterface is the only battery decoder. It implements a Tattu-specific 12S
layout, not generic DroneCAN BatteryInfo. `Fresh` means recently accepted data;
it does not mean a safe battery. Warning/stop decisions belong to the vehicle
application. Hardware verification and configured CAN ID/sequence still matter.

See [BMS details](../../docs/BMS.md) and
[manufacturer references](../../docs/datasheets/README.md). Protocol constants
belong with the protocol; board wiring and operating limits live in config.h.

## CubeMars API and units

`cubemars::encode_erpm(id, erpm)` builds an extended speed frame (command 3)
with four big-endian bytes. `telemetry_can_id(id)` returns the servo status ID.
`decode_telemetry(frame, output)` accepts only extended non-RTR status frames
(function 0x29, DLC 8). Failure leaves output unchanged.

The returned Telemetry has the sender motor ID, position in degrees (signed
16-bit raw times 0.1), internal motor ERPM (signed raw times 10), Iq current in
amperes (signed raw times 0.01), signed driver temperature and the raw fault
code. Unknown fault codes are preserved. `describe_error(code)` supplies text.
These fields follow PDF pages 34-35 of the included V3 driver manual.

The codec does not apply gearing, installation signs, speed limits, freshness,
plausibility policy or transmission. See `control/drive_control.cpp` for output
conversion and the application for feedback supervision. MIT feedback and
optional 0x2A extended-position frames are outside this codec's current scope.
