# Firmware host tests

These scripts compile the real C++ modules against small ESP-IDF/CAN stubs.
Run from the firmware project directory with Python 3 and a C++17 compiler:

```sh
python3 test/run_cubemars_host.py
python3 test/run_can_host.py
python3 test/run_drive_host.py
python3 test/run_bms_host.py
```

Set `CXX` if a different compiler is needed. Temporary build products are created
outside the repository and removed after the tests.

| Script | Coverage |
|---|---|
| `run_cubemars_host.py` | Signed command encoding, telemetry units/signs, rejected frames, and fault descriptions |
| `run_can_host.py` | Persistent TX ownership, full queues, out-of-order callbacks, input validation, lost-callback recovery, teardown failure and restart retry |
| `run_drive_host.py` | ERPM encoding/clamping, input freshness, neutral/mixing, ramping, rearming, application syntax and actual control-loop timeout stops (RC/NUC return, SB OFF, motor fault, TX failure), plus the combined observation build with missing/stale/faulted battery samples |
| `run_bms_host.py` | Synthetic Tattu fields, CRC, sequence/toggle/length rejection, timeouts, faults, freshness, and recovery |

The BMS fixture uses an independent CRC reference and known decoded values.
Synthetic traffic cannot establish the battery's real protocol configuration.
Mocks do not validate interrupt scheduling, electrical wiring, actual CAN ACKs,
radio quality, braking distance or motor watchdogs. Build all firmware targets
and perform the relevant hardware checks after changing module boundaries.

These are standalone host scripts, not PlatformIO `pio test` environments.
