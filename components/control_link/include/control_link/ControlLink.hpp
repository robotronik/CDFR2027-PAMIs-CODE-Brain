#pragma once

#include <stdint.h>

#include "control_link/ota_push.hpp"
#include "control_link/protocol.hpp"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_partition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

struct control_link_pins_t {
        gpio_num_t sclk;
        gpio_num_t mosi;
        gpio_num_t miso;
        gpio_num_t cs;
        gpio_num_t handshake;
};

// SPI master link to the ControlBoard. Must outlive its task, so keep it static.
// Commands are queued and sent on the next exchange; they return false if the queue is full.
class ControlLink {
    public:
        bool start(const control_link_pins_t& pins);

        bool stop();
        // x, y in mm, theta in rad (counter-clockwise)
        bool setTargetPos(float x, float y, float theta);
        // id < 4, angleDeg <= 180, or the ControlBoard answers STATUS_BAD_ARGUMENT
        bool setServo(uint8_t id, uint8_t angleDeg);
        // Latest pose, status and flags from the ControlBoard; false before the first reply
        bool getLastReply(reply_t* reply);
        // Pushes the image to the Control and waits for it to boot it. Blocks for the whole push and holds the bus,
        // so queued commands and Nops wait until it ends
        ota_result_t pushImage(const esp_partition_t* image, uint32_t size, uint32_t crc);

    private:
        static void taskEntry(void* self);
        static void onHandshake(void* self);
        void run();
        void waitForControlBoard();
        bool handshakeReady(); // waits up to HANDSHAKE_TIMEOUT_MS
        bool transmit();       // txFrame out, rxFrame in
        void handleReply(uint8_t seq, bool first);
        struct SpiOtaPort;

        control_link_pins_t pins;
        spi_device_handle_t device = nullptr;
        SemaphoreHandle_t ready = nullptr;
        QueueHandle_t commands = nullptr;
        QueueHandle_t lastReply = nullptr;
        SemaphoreHandle_t bus = nullptr; // held by run() per exchange and by pushImage for a whole push
        WORD_ALIGNED_ATTR uint8_t txFrame[FRAME_LEN];
        WORD_ALIGNED_ATTR uint8_t rxFrame[FRAME_LEN];
};
