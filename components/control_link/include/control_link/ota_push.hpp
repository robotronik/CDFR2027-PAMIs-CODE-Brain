#pragma once

#include <stdint.h>

enum ota_result_t {
    OTA_SAME,
    OTA_UPDATED,
    OTA_ROLLED_BACK,
    OTA_FAILED,
};

// "same" "updated" "rolled-back" "failed", the names used in the report
const char* otaResultName(ota_result_t result);

// The SPI link and the image in flash, behind an interface so the host tests can simulate the Control
struct OtaPort {
        // false = the Control didn't raise handshake within ~100 ms; nothing was exchanged
        virtual bool exchange(const uint8_t* tx, uint8_t* rx) = 0;
        virtual void readImage(uint32_t offset, uint8_t* bytes, int len) = 0;
        virtual uint32_t nowMs() = 0;
};

// Pushes the image to the Control over SPI and waits for it to boot it. crc = CRC32 of the whole image
ota_result_t pushImage(OtaPort& port, uint32_t size, uint32_t crc);
