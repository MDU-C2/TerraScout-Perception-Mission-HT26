#include "usb_serial_jtag.hpp"

#include <limits>

#include "driver/usb_serial_jtag.h"
#include "esp_err.h"

UsbSerialJtag::UsbSerialJtag()
{
    usb_serial_jtag_driver_config_t config{};
    config.tx_buffer_size = 1024;
    config.rx_buffer_size = 1024;
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&config));
}

UsbSerialJtag::~UsbSerialJtag()
{
    ESP_ERROR_CHECK(usb_serial_jtag_driver_uninstall());
}

int UsbSerialJtag::send(const uint8_t *data, size_t len)
{
    if (data == nullptr || len == 0 || len > static_cast<size_t>(std::numeric_limits<int>::max())) {
        return -1;
    }
    return usb_serial_jtag_write_bytes(data, len, pdMS_TO_TICKS(20));
}

int UsbSerialJtag::receive_exact(uint8_t *buf, size_t len, TickType_t timeout)
{
    if (buf == nullptr || len == 0 || len > std::numeric_limits<uint32_t>::max() ||
        len > static_cast<size_t>(std::numeric_limits<int>::max())) {
        return -1;
    }

    const TickType_t started = xTaskGetTickCount();
    size_t received = 0;
    while (received < len) {
        const TickType_t elapsed = xTaskGetTickCount() - started;
        if (elapsed >= timeout) {
            break;
        }
        const int count = usb_serial_jtag_read_bytes(
            buf + received, static_cast<uint32_t>(len - received), timeout - elapsed);
        if (count <= 0) {
            break;
        }
        received += static_cast<size_t>(count);
    }
    return static_cast<int>(received);
}
