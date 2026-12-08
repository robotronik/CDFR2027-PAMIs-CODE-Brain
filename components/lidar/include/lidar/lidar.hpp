#pragma once

#include <cstdint>

#include "driver/gpio.h"

struct LidarPins {
        gpio_num_t tx;
        gpio_num_t rx;
};

// See RPLidar protocol documentation
enum class LidarCommand : uint8_t {
    STOP = 0x25,
    RESET = 0x40,
    SCAN = 0x20,
    EXPRESS_SCAN = 0x82, // unused
    FORCE_SCAN = 0x21,
    GET_INFO = 0x50,
    GET_HEALTH = 0x52,
    GET_SAMPLERATE = 0x59,
    GET_LIDAR_CONF = 0x84,
};

// Lidar sends little endian data
struct __attribute__((packed)) Request {
        uint8_t start = 0xA5; // always; do not change
        LidarCommand command;
};
static_assert(sizeof(Request) == 2);

struct __attribute__((packed)) ResponseDescriptor {
        uint8_t start; // 0xA5
        uint8_t check; // 0x5A
        uint32_t sizeAndMode; // size 29:0 mode 30:31
        uint8_t type;
};
static_assert(sizeof(ResponseDescriptor) == 7);

struct __attribute__((packed)) ResponseDataNode {
        uint8_t syncAndQuality; // 8:2 quality 1:0 s/!s
        uint16_t angle;
        uint16_t distance;
};
static_assert(sizeof(ResponseDataNode) == 5);

struct __attribute__((packed)) HealthResponse {
        uint8_t status; // 0 good, 1 warning, 2 error
        uint16_t errorCode;
};
static_assert(sizeof(HealthResponse) == 3);

struct __attribute__((packed)) InfoResponse {
        uint8_t model; // 7:4 major (4 = C1), 3:0 minor
        uint16_t firmware; // 15:8 major, 7:0 minor
        uint8_t hardware;
        uint8_t serial[16];
};
static_assert(sizeof(InfoResponse) == 20);

struct LidarPoint {
        float angle;    // degrees, clockwise seen from above
        float distance; // mm, 0 = no measurement
        bool newScan;   // first point of a new rotation
};

// Checks the lidar is a healthy C1, then starts a scan. False if anything fails.
bool initLidar(const LidarPins& pins);

// Blocks until the next scan point, resyncing on misaligned data. False on timeout.
bool readPoint(LidarPoint& point);
