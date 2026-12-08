# Select exactly one application entry point for each firmware environment.
if(RC_MONITOR_BUILD)
    set(app_sources drivers/sbus.cpp apps/rc_monitor.cpp)
elseif(BMS_MONITOR_BUILD)
    set(app_sources drivers/can.cpp protocols/bms_interface.cpp apps/bms_monitor.cpp)
else()
    set(app_sources
        apps/vehicle_main.cpp
        drivers/can.cpp
        drivers/usb_serial_jtag.cpp
        drivers/sbus.cpp
        protocols/cubemars_protocol.cpp
        control/drive_control.cpp
        protocols/nuc_protocol.cpp
        protocols/bms_interface.cpp
    )
endif()

idf_component_register(SRCS ${app_sources}
<<<<<<< HEAD
    # Module headers live in their responsibility folders; shared config is at the root.
    INCLUDE_DIRS "../include/drivers" "../include/protocols"
                 "../include/control" "../include")
=======
    INCLUDE_DIRS "../include" "../include/drivers"
                 "../include/protocols" "../include/control"
    REQUIRES esp_driver_usb_serial_jtag)
>>>>>>> c8439b5 (Edit ESP32 to communicate over USB interface instead of UART pins)
