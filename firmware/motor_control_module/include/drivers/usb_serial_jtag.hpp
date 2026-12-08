#pragma once

#include <cstddef>
#include <cstdint>

#include "freertos/FreeRTOS.h"

class UsbSerialJtag {
public:
    UsbSerialJtag();
    ~UsbSerialJtag();

    UsbSerialJtag(const UsbSerialJtag &) = delete;
    UsbSerialJtag &operator=(const UsbSerialJtag &) = delete;

    int send(const uint8_t *data, size_t len);
    int receive_exact(uint8_t *buf, size_t len, TickType_t timeout);
};
