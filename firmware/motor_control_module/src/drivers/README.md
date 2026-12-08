# Hardware communication drivers

| Driver | Responsibility |
|---|---|
| `can.cpp` | ESP-IDF TWAI lifecycle, queued TX with persistent frame slots, ISR completion ownership, RX queue, and diagnostics |
| `usb_serial_jtag.cpp` | Native USB Serial/JTAG byte transport for NUC commands and telemetry |
| `sbus.cpp` | SBUS receiver UART setup, inversion, framing, channel extraction, and receiver flags |

Headers are in `include/drivers/`. SBUS intentionally stays with CAN and UART:
it is a receiver driver that also decodes its protocol. A separate SBUS decoder
is optional future work, not required by the folder names.

CAN does not interpret battery or motor measurements. A successful `send()`
means accepted by the driver, not confirmed motor execution. TX slots stay
owned until the exact frame completion callback. Inspect TX DIAG/BUS DIAG for
persistent timeouts; do not recycle a frame still referenced by the driver.

The NUC binary protocol uses the native USB Serial/JTAG transport. The firmware
suppresses runtime ESP logging on that port so log text cannot corrupt packets.
SBUS configures its own UART for 100000/8E2 with inverted RX.
