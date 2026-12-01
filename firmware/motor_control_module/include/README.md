# Firmware headers

Header folders mirror module source folders:

- `drivers/`: hardware communication APIs, including the SBUS receiver.
- `protocols/`: CubeMars, NUC and battery message interfaces.
- `control/`: driving helpers and shared command/input types.
- `config.h`: current board wiring, receiver mapping, limits and timeouts.

CMake exposes these include directories. Existing short includes such as
`#include "can.hpp"` remain supported. Update source lists and host-test copy
paths when moving or adding a module. Keep names unique across these folders.
Configuration remains together for this cleanup; splitting board and vehicle
settings is a separate future change.
