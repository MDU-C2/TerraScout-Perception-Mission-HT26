# Firmware implementation

- [apps](apps/README.md): exactly one application entry point per build.
- [drivers](drivers/README.md): CAN, UART and SBUS receiver hardware access.
- [protocols](protocols/README.md): CubeMars, NUC and Tattu message handling.
- [control](control/README.md): mixing, ramping, freshness, gates and motor output.

`CMakeLists.txt` contains explicit target source lists. Public headers mirror
these module folders under `../include/`. See the [project README](../README.md)
for commands and the [architecture guide](../docs/README.md) for boundaries.
