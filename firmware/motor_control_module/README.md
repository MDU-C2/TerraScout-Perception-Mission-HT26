# TerraScout vehicle firmware

ESP-IDF / PlatformIO firmware for the ESP32-C6 vehicle controller. The project
contains normal motor control, two standalone diagnostic applications, and a
combined driving/battery observation build.
The directory name remains `motor_control_module` to preserve existing commands.

## Start here

- [Driving and receiver tests](docs/DRIVING.md)
- [Battery interface and verification](docs/BMS.md)
- [Architecture and current boundaries](docs/README.md)
- [Manufacturer documents and provenance](docs/datasheets/README.md)
- [Host tests](test/README.md)

## Build and upload

Run these commands from this directory. Upload only one application at a time;
each upload replaces the program on the ESP32.

```sh
~/.platformio/penv/bin/pio run -e esp32-c6-devkitm-1
~/.platformio/penv/bin/pio run -e esp32-c6-devkitm-1 -t upload
~/.platformio/penv/bin/pio device monitor -b 115200
```

Exit the monitor with Control+C before uploading. Keep SB disabled at startup.
The normal vehicle application uses native USB Serial/JTAG for its binary NUC
link, so runtime firmware logs are suppressed on that port. Diagnostic builds
continue to use it for logs.

| Environment | Application | Motor commands |
|---|---|---|
| `esp32-c6-devkitm-1` | Normal vehicle control | Yes |
| `rc-monitor` | Receiver channels and radio status | No |
| `bms-monitor` | Raw battery CAN traffic and decoded battery status | No |
| `drive-monitor` | Vehicle control and readable battery observation (no battery interlock) | Yes |

Replace the environment in the upload command to select a diagnostic app.
Normal CAN reception may acknowledge frames; the BMS monitor is not listen-only.

## Layout

| Folder | Contents |
|---|---|
| [src/apps](src/apps/README.md) | Entry points and FreeRTOS task coordination |
| [src/drivers](src/drivers/README.md) | CAN, UART, and SBUS receiver drivers |
| [src/protocols](src/protocols/README.md) | CubeMars, NUC, and Tattu protocol handling |
| [src/control](src/control/README.md) | Manual mixing, acceleration, enable gate, and motor output |
| [include](include/README.md) | Matching public headers and shared configuration |
| [test](test/README.md) | Hardware-independent host checks |
| [docs](docs/README.md) | Operation, architecture, and manufacturer references |

`src/CMakeLists.txt` explicitly lists sources for each environment. Keep one
`app_main` per target. `.pio/` and generated diagnostic sdkconfig files stay out
of Git. `sdkconfig.defaults` and the tracked normal sdkconfig are intentional.

## Current configuration and limitations

`include/config.h` is the source of truth for pins, motor IDs, ERPM limits,
receiver deadband, and timeouts. Speed is electrical RPM, not wheel RPM.
Normal driving keeps battery CAN disabled. `drive-monitor` enables the separate
battery bus on TX GPIO10/RX GPIO11 in observation-only mode, with battery
protection disabled explicitly. See [BMS.md](docs/BMS.md) for combined test commands.

Known investigations remain: intermittent CAN TX timeouts; hardware validation
of isolated-frame-loss filtering and sustained-loss stopping; battery sequence/CRC
verification with real captures; and
the 4 MB versus 2 MB build configuration warning. Folder cleanup fixes none of
these. Verify motor watchdogs and real stopping behaviour before ground tests.
