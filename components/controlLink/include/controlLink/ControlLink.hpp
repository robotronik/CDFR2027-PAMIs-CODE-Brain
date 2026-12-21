#pragma once

#include <stdint.h>

#include "controlLink/otaPush.hpp"
#include "controlLink/protocol.hpp"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_partition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "pami/Pami.hpp"

struct ControlLinkPins {
        gpio_num_t sclk;
        gpio_num_t mosi;
        gpio_num_t miso;
        gpio_num_t cs;
        gpio_num_t handshake;
};

// SPI master link to the ControlBoard. Must outlive its task, so keep it static.
// Commands are queued and sent on the next exchange; they return false if the queue is full.
// Each reply's pose goes to pami.pose, and a ControlBoard restart sets pami.controlRestarted.
class ControlLink {
    public:
        explicit ControlLink(Pami& pami) : pami(pami) {}
        bool start(const ControlLinkPins& pins);

        bool stop();
        // x, y in mm, theta in rad (counter-clockwise)
        bool setTargetPose(float x, float y, float theta);
        // Overwrites the ControlBoard's pose; every pose after it is in this frame
        bool setPose(float x, float y, float theta);
        // id < 4, angleDeg <= 180, or the ControlBoard answers Status::BadArgument
        bool setServo(uint8_t id, uint8_t angleDeg);
        // Pushes the image to the Control and waits for it to boot it. Blocks for the whole push and holds the bus,
        // so queued commands and Nops wait until it ends
        OtaResult pushImage(const esp_partition_t* image, uint32_t size, uint32_t crc);

    private:
        static void taskEntry(void* self);
        static void onHandshake(void* self);
        static void onTransferDone(spi_transaction_t* transaction);
        bool initSpi();
        bool initHandshake();
        void run();
        void waitForControlBoard();
        bool waitForHandshake(); // up to HANDSHAKE_TIMEOUT_MS
        bool transmit();       // txFrame out, rxFrame in
        void handleReply(uint8_t seq, bool first);
        struct SpiOtaPort;

        Pami& pami;
        ControlLinkPins pins;
        spi_device_handle_t device = nullptr;
        SemaphoreHandle_t ready = nullptr;
        QueueHandle_t commands = nullptr;
        SemaphoreHandle_t bus = nullptr; // held by run() per exchange and by pushImage for a whole push
        uint8_t lastFlags = 0;
        WORD_ALIGNED_ATTR uint8_t txFrame[FRAME_LEN];
        WORD_ALIGNED_ATTR uint8_t rxFrame[FRAME_LEN];
};
