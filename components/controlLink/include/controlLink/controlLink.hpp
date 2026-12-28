#pragma once

#include <stdint.h>

#include "controlLink/otaPush.hpp"
#include "driver/gpio.h"
#include "esp_partition.h"
#include "pami/Pami.hpp"

struct ControlLinkPins {
        gpio_num_t sclk;
        gpio_num_t mosi;
        gpio_num_t miso;
        gpio_num_t cs;
        gpio_num_t handshake;
};

// SPI master link to the ControlBoard.
// Each reply's pose goes to pami.pose, and a ControlBoard restart sets pami.controlRestarted.
bool startControlLink(Pami& pami, const ControlLinkPins& pins);

// Commands are queued and sent on the next exchange; they return false if the queue is full.
bool sendStop();
// x, y in mm, theta in rad (counter-clockwise)
bool sendTargetPose(const Pose& target);
// Overwrites the ControlBoard's pose; every pose after it is in this frame
bool sendPose(const Pose& pose);
// id < 4, angleDeg <= 180, or the ControlBoard answers Status::BadArgument
bool sendServo(uint8_t id, uint8_t angleDeg);

// Pushes the image to the Control and waits for it to boot it. Blocks for the whole push and holds the bus,
// so queued commands and Nops wait until it ends
OtaResult pushControlImage(const esp_partition_t* image, uint32_t size, uint32_t crc);
