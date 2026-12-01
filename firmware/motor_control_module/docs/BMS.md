# Battery CAN integration

## Run the dedicated USB monitor

From the firmware project directory (`firmware/motor_control_module`), use PlatformIO's `bms-monitor` environment:

```sh
~/.platformio/penv/bin/pio device list
~/.platformio/penv/bin/pio run -e bms-monitor -t upload --upload-port YOUR_PORT
~/.platformio/penv/bin/pio device monitor --port YOUR_PORT --baud 115200
```

Replace YOUR_PORT with the attached ESP32 port (for example a `/dev/cu.*` path
on macOS). Exit the monitor with Ctrl+C before uploading again.
This replaces the flashed application with the battery test; normal vehicle
control is not running during this test.
The test uses 1 Mbit/s, ID `0x01109216`, TX GPIO10 and RX GPIO11 for the
separate battery transceiver. Connect GPIO10 to the transceiver TXD input and
GPIO11 to its RXD output. Use GPIO labels, not header position numbers. Motor CAN uses TX GPIO7/RX GPIO6 and radio SBUS
uses GPIO22. These monitor pins are set by `BMS_MONITOR_*_PIN` in
platformio.ini; they do not enable battery monitoring in the driving application.

GPIO11 (RX) and GPIO10 (TX) are exposed on the Waveshare ESP32-C6-DEV-KIT-N8
headers and do not conflict with the motor CAN or SBUS assignments. They avoid the ESP32-C6 strapping
pins (GPIO4, GPIO5, GPIO8, GPIO9 and GPIO15), native USB pins (GPIO12/13),
radio input (GPIO22) and the onboard RGB LED (GPIO8).
See the [Espressif pin documentation](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32c6/esp32-c6-devkitm-1/user_guide.html)
and [Waveshare schematic](https://files.waveshare.com/wiki/ESP32-C6-DEV-KIT-N8/ESP32-C6-DEV-KIT-N8-Schematic.pdf).
Power down motor power and ESP32 USB before changing wiring. Keep transceiver
ground connected to the ESP32 ground and use ESP32-compatible logic levels.
It receives/logs frames and decodes status; it never calls CAN send(). Normal
CAN reception can still acknowledge traffic; this is not listen-only mode.

Output includes raw timestamped frames, Updated/CRC OK, CrcMismatch or Rejected,
cell voltages, and Missing/Fresh/Stale once per second. Save the raw frames if
CRC or sequence checks fail. A CRC match checks the implemented coverage only;
compare readings with the battery app. A successful firmware build does not establish battery hardware compatibility.

`bms_interface.hpp/.cpp` is the single firmware BMS decoder. The duplicate
`bms.hpp/.cpp` implementation has been removed; both the battery task and
standalone monitor use `BmsInterface`.

Reuse `can.hpp` and `can.cpp`; do not copy the driver for the battery.
`BmsInterface` references a caller-owned `Can` instance, exposes raw frames,
and assembles the documented Tattu 12S format (48 payload bytes plus 2 CRC bytes).
It decodes measurements but does not implement battery safety policy or standard
DroneCAN BatteryInfo. Hardware compatibility remains unverified.

## Combined driving and battery monitor

Upload `drive-monitor` to run the normal driving loop and a separate battery CAN
task. This build uses motor TX GPIO7/RX GPIO6, receiver GPIO22, and battery TX
GPIO10/RX GPIO11 at 1 Mbit/s. The installed ESP32-C6 SDK supports two on-chip
TWAI controllers. Keep the two physical CAN buses separate with their respective
transceivers and termination.

From `firmware/motor_control_module`:

```sh
~/.platformio/penv/bin/pio run -e drive-monitor -t upload
~/.platformio/penv/bin/pio device monitor --port /dev/cu.usbmodem11401 -b 115200 --filter log2file
```

Exit the monitor with Ctrl+C before uploading. Port names may change after USB
reconnection; use `pio device list` if needed. This build can drive the motors:
start with SB OFF and neutral sticks, support the wheels and use a small command.

The summary prints once per second: DRIVE mode, reason, radio and motor feedback;
BATTERY freshness, voltage, charge, temperature, current and fault mask; and CELLS
minimum/maximum, difference and sample age. Stale readings are labelled LAST
VALID VALUES. Missing data shows no measurements. State, fault, bus-off and
CRC/rejection changes are logged as events. Raw battery frames and routine full
SBUS channel dumps are suppressed in this build; the standalone monitors retain
their detailed output.

**OBSERVE ONLY:** Battery faults, initialization failure and missing/stale battery
data do not add a driving interlock in this build. The existing radio timeout,
300 ms connection-stop ramp, SB OFF, motor-fault handling and rearming remain
active. Battery protection requires a separate policy decision and validation.
The default `esp32-c6-devkitm-1` build still leaves battery monitoring disabled.

Compare current with the battery app while driving slowly forward and backward;
record both magnitude and sign. Validate both CAN buses together on hardware
before treating this combined configuration as established.

## Decoding and verification

Call `processFrame(frame, now_us)` for each received frame, using one monotonic
microsecond clock. `latest()` retains the last completed sample even if a later
transfer fails; failures never refresh its timestamp. Check `state(now_us)`.
One instance handles one configured CAN ID. Access from one task or protect
all operations, including the returned status pointer, externally.

The convenience constructor uses observed ID `0x01109216`, incrementing frame sequence,
100 ms total assembly timeout and 1 s stale timeout. These are provisional
software settings, not verified hardware configuration. Use `Config` to change
them. `Sequence::ConstantTransferId` is available for that distinct convention;
it is not detected automatically. Incrementing mode requires start sequence 0.
Both modes require a
zero initial toggle, alternating toggle, start/end markers and exactly 50 bytes.

Completed samples return `Updated` only after CRC matches. A mismatch returns
`CrcMismatch` without updating the sample. CRC-16 uses initial value 0xFFFF,
polynomial 0x1021 and the 48 application bytes, excluding prefix and tails,
matching the implementation shown in William's decoder photos. Real recorded
traffic must still confirm this coverage; synthetic tests do not establish it.
`Fresh` means a recently accepted packet, not a healthy battery or permission
to drive. Measurements and all fault bits are preserved for the state machine.
`hasFault(Fault::CellUndervoltage)` and `hasAnyFault()` inspect the flags.

The layout follows the Tattu specification and prior project decoder. The
incrementing sequence and payload-only CRC follow William's photographed
implementation. This module implements those operations alongside freshness;
do not additionally decode the same frames in a second decoder.

For separate physical buses, the intended application wiring is:

```cpp
Can motor_can;
Can battery_can;
BmsInterface bms(battery_can);

// After verifying controller availability, board pins, wiring and bitrates:
// ESP_ERROR_CHECK(motor_can.begin(motor_tx, motor_rx, motor_bitrate));
// ESP_ERROR_CHECK(battery_can.begin(battery_tx, battery_rx, battery_bitrate));

Can::Frame frame;
const esp_err_t result = bms.receive(frame); // nonblocking
if (result == ESP_OK) {
    const auto decoded = bms.processFrame(frame, esp_timer_get_time());
    if (decoded == BmsInterface::Result::CrcMismatch) {
        // Log the failure; the previous sample was not refreshed.
    }
}

// Do this every control iteration, including when no new frames arrive.
const auto state = bms.state(esp_timer_get_time());
if (state == BmsInterface::State::Fresh) {
    const auto *status = bms.latest();
    const bool low_cell = status->hasFault(BmsInterface::Fault::CellUndervoltage);
    // Feed status and low_cell into the vehicle state machine.
} else {
    // Report Missing/Stale to the vehicle state machine.
}
```

Each bus needs its own available CAN controller and external transceiver.
No pins, bitrate, second controller or new task are activated by this module.
Initialize and stop the buses from application code. Keep one receive consumer
per bus; do not attach this receiver to a motor bus already consumed elsewhere.
For a shared bus, use one dispatcher instead of competing receive consumers.

The explicit CMake source lists include `protocols/bms_interface.cpp`. Normal driving now has
an optional separate-bus battery task, disabled in the default build. The
`drive-monitor` build enables it on TX GPIO10/RX GPIO11 for observation only. See
[DRIVING.md](DRIVING.md) for driving behavior. Combined hardware verification
is still required.

When the normal driving firmware has the battery task enabled, its latest
decoded sample and freshness/fault state are included in the 72-byte UART
telemetry packet described in [DRIVING.md](DRIVING.md). The ROS bridge publishes
the measurements as `sensor_msgs/msg/BatteryState` and health/fault flags in
`diagnostic_msgs/msg/DiagnosticArray`. With the default disabled battery CAN
configuration, the bridge correctly reports the BMS as unavailable.

Run software tests without ESP-IDF or battery hardware:

```sh
python3 test/run_bms_host.py
```

These compile the actual BMS source using a stub CAN transport. They check
synthetic packet decoding, CRC corruption, sequence and toggle errors, timeouts,
invalid lengths, remote frames, freshness boundaries, fault bits and recovery.
