#include "controlLink/controlLink.hpp"

#include <string.h>

#include "controlLink/protocol.hpp"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char* TAG = "controlLink";

// The ControlBoard reads the OTOS every 10 ms, and stops the motors after 500 ms without a valid frame
constexpr int EXCHANGE_PERIOD_MS = 10;
constexpr int HANDSHAKE_TIMEOUT_MS = 100;
constexpr int COMMAND_QUEUE_DEPTH = 8;
constexpr int PUSH_BUS_TIMEOUT_MS = 2000;
constexpr int STACK_BYTES = 4096;
constexpr int PRIORITY = 5;
constexpr int CORE = 0;

struct Command {
        Opcode opcode;
        Pose pose;
        uint8_t servoId;
        uint8_t angleDeg;
};

static Pami* pami;
static gpio_num_t handshakePin;
static spi_device_handle_t device = nullptr;
static SemaphoreHandle_t ready = nullptr; // given when the ControlBoard raises the handshake line
static QueueHandle_t commands = nullptr;
static SemaphoreHandle_t bus = nullptr; // held per exchange, and by pushControlImage for a whole push
WORD_ALIGNED_ATTR static uint8_t txFrame[FRAME_LEN];
WORD_ALIGNED_ATTR static uint8_t rxFrame[FRAME_LEN];

static void IRAM_ATTR onHandshake(void*) {
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(ready, &woken);
    portYIELD_FROM_ISR(woken);
}

// During a transfer, noise from the SPI lines looks like the handshake line rising. It is forgotten here, before the
// ControlBoard raises the line for real: else the next frame would leave before it is ready, and be lost
static void IRAM_ATTR onTransferDone(spi_transaction_t*) {
    xSemaphoreTakeFromISR(ready, nullptr);
}

static bool initSpi(const ControlLinkPins& pins) {
    spi_bus_config_t busConfig = {};
    busConfig.mosi_io_num = pins.mosi;
    busConfig.miso_io_num = pins.miso;
    busConfig.sclk_io_num = pins.sclk;
    busConfig.quadwp_io_num = -1;
    busConfig.quadhd_io_num = -1;
    busConfig.max_transfer_sz = FRAME_LEN;
    esp_err_t err = spi_bus_initialize(SPI2_HOST, &busConfig, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize failed: %s", esp_err_to_name(err));
        return false;
    }

    spi_device_interface_config_t deviceConfig = {};
    deviceConfig.mode = 0;
    deviceConfig.clock_speed_hz = 1000000; // conservative for the first wiring test
    deviceConfig.spics_io_num = pins.cs;
    deviceConfig.queue_size = 1;
    deviceConfig.post_cb = onTransferDone;
    err = spi_bus_add_device(SPI2_HOST, &deviceConfig, &device);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

static bool initHandshake() {
    gpio_config_t handshakeConfig = {};
    handshakeConfig.pin_bit_mask = 1ULL << handshakePin;
    handshakeConfig.mode = GPIO_MODE_INPUT;
    // Keeps the line low (not ready) when no ControlBoard is plugged in
    handshakeConfig.pull_down_en = GPIO_PULLDOWN_ENABLE;
    handshakeConfig.intr_type = GPIO_INTR_POSEDGE;
    esp_err_t err = gpio_config(&handshakeConfig);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_config failed: %s", esp_err_to_name(err));
        return false;
    }
    err = gpio_install_isr_service(0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_install_isr_service failed: %s", esp_err_to_name(err));
        return false;
    }
    err = gpio_isr_handler_add(handshakePin, onHandshake, nullptr);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_isr_handler_add failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

static bool queueCommand(const Command& command) {
    if (commands == nullptr) {
        ESP_LOGE(TAG, "command sent before startControlLink()");
        return false;
    }
    if (xQueueSend(commands, &command, 0) != pdTRUE) {
        ESP_LOGW(TAG, "command queue full, command dropped");
        return false;
    }
    return true;
}

bool sendStop() {
    Command command = {};
    command.opcode = Opcode::Stop;
    return queueCommand(command);
}

bool sendTargetPose(const Pose& target) {
    Command command = {};
    command.opcode = Opcode::TargetPose;
    command.pose = target;
    return queueCommand(command);
}

bool sendPose(const Pose& pose) {
    Command command = {};
    command.opcode = Opcode::SetPose;
    command.pose = pose;
    return queueCommand(command);
}

bool sendServo(uint8_t id, uint8_t angleDeg) {
    Command command = {};
    command.opcode = Opcode::SetServo;
    command.servoId = id;
    command.angleDeg = angleDeg;
    return queueCommand(command);
}

static bool waitForHandshake() {
    // Already high: the slave armed before our ISR existed (e.g. both boards booting)
    return xSemaphoreTake(ready, pdMS_TO_TICKS(HANDSHAKE_TIMEOUT_MS)) == pdTRUE || gpio_get_level(handshakePin) == 1;
}

static void waitForControlBoard() {
    while (!waitForHandshake()) {
        ESP_LOGW(TAG, "ControlBoard not ready");
    }
}

static void encodeCommand(uint8_t* frame, uint8_t seq, const Command& command) {
    switch (command.opcode) {
        case Opcode::Stop:
            encodeStop(frame, seq);
            break;
        case Opcode::TargetPose:
            encodeTargetPose(frame, seq, command.pose.x, command.pose.y, command.pose.theta);
            break;
        case Opcode::SetPose:
            encodeSetPose(frame, seq, command.pose.x, command.pose.y, command.pose.theta);
            break;
        case Opcode::SetServo:
            encodeSetServo(frame, seq, command.servoId, command.angleDeg);
            break;
        default:
            encodeNop(frame, seq);
            break;
    }
}

// Checks the reply in rxFrame and publishes it. seq: the request just sent; first: no earlier request to answer
static void handleReply(uint8_t seq, bool first) {
    static uint8_t lastFlags = 0;
    Reply reply;
    if (!decodeReply(rxFrame, &reply)) {
        ESP_LOGW(TAG, "bad reply (magic 0x%02x)", rxFrame[0]);
        return;
    }
    if (!first) {
        // Replies run one exchange behind: they echo the previous request's seq
        if (reply.seq != (uint8_t)(seq - 1)) {
            ESP_LOGW(TAG, "reply seq %u, expected %u", reply.seq, (uint8_t)(seq - 1));
        }
        // shortcut: a rejected command is only logged, not retried; add retries if commands get lost
        if (reply.status != Status::Ack) {
            ESP_LOGW(TAG, "ControlBoard rejected seq %u: status %u", reply.seq, static_cast<unsigned>(reply.status));
        }
    }
    // Without odometry the ControlBoard sends 0, 0, 0
    if (!(reply.flags & FLAG_ODOMETRY_NOT_READY)) {
        pami->pose.set({reply.x, reply.y, reply.theta});
    }
    if (reply.flags & FLAG_RESTARTED) {
        xQueueReset(commands); // the old moves would fill its inbox, which it doesn't read while the OTOS starts
        pami->controlRestarted = true;
    }
    if (reply.flags != lastFlags) {
        ESP_LOGW(TAG, "flags:%s%s%s%s",
                 (reply.flags & FLAG_RESTARTED) ? " RESTARTED" : "",
                 (reply.flags & FLAG_ODOMETRY_NOT_READY) ? " ODOMETRY_NOT_READY" : "",
                 (reply.flags & FLAG_BATTERY_LOW) ? " BATTERY_LOW" : "",
                 reply.flags == 0 ? " none" : "");
        lastFlags = reply.flags;
    }
    ESP_LOGD(TAG, "status %u x %.1f mm y %.1f mm theta %.3f rad", static_cast<unsigned>(reply.status), reply.x, reply.y,
             reply.theta);
}

// txFrame out, rxFrame in
static bool transmit() {
    spi_transaction_t transaction = {};
    transaction.length = FRAME_LEN * 8;
    transaction.tx_buffer = txFrame;
    transaction.rx_buffer = rxFrame;
    esp_err_t err = spi_device_transmit(device, &transaction);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_device_transmit failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

static void controlLinkTask(void*) {
    uint8_t seq = 0;
    bool first = true;
    while (true) {
        Command command = {};
        // No command in time: send a Nop anyway, the ControlBoard stops without frames
        if (xQueueReceive(commands, &command, pdMS_TO_TICKS(EXCHANGE_PERIOD_MS)) != pdTRUE) {
            command.opcode = Opcode::Nop;
        }

        // Held until the reply is read, so pushControlImage never interleaves with the exchange
        xSemaphoreTake(bus, portMAX_DELAY);
        waitForControlBoard();
        encodeCommand(txFrame, seq, command);
        if (transmit()) {
            handleReply(seq, first);
            first = false;
            seq++;
        }
        xSemaphoreGive(bus);
    }
}

// Runs the push state machine over the real SPI; the caller holds the bus
struct SpiOtaPort : OtaPort {
        explicit SpiOtaPort(const esp_partition_t* image) : image(image) {}

        bool exchange(const uint8_t* tx, uint8_t* rx) override {
            if (!waitForHandshake()) {
                return false;
            }
            memcpy(txFrame, tx, FRAME_LEN); // the caller's buffers may not be DMA-capable
            if (!transmit()) {
                return false;
            }
            memcpy(rx, rxFrame, FRAME_LEN);
            return true;
        }

        void readImage(uint32_t offset, uint8_t* bytes, int len) override {
            esp_err_t err = esp_partition_read(image, offset, bytes, len);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "esp_partition_read failed: %s", esp_err_to_name(err));
            }
        }

        uint32_t nowMs() override {
            return (uint32_t)(esp_timer_get_time() / 1000);
        }

    private:
        const esp_partition_t* image;
};

OtaResult pushControlImage(const esp_partition_t* image, uint32_t size, uint32_t crc) {
    // The task can hold the bus forever while the Control is unplugged, so give up rather than hang the OTA task
    if (bus == nullptr || xSemaphoreTake(bus, pdMS_TO_TICKS(PUSH_BUS_TIMEOUT_MS)) != pdTRUE) {
        ESP_LOGE(TAG, "pushControlImage: bus not available");
        return OtaResult::Failed;
    }
    SpiOtaPort port(image);
    OtaResult result = pushImage(port, size, crc);
    pami->controlRestarted = true; // the push read the only reply with FLAG_RESTARTED
    xSemaphoreGive(bus);
    return result;
}

bool startControlLink(Pami& sharedPami, const ControlLinkPins& pins) {
    pami = &sharedPami;
    handshakePin = pins.handshake;
    if (!initSpi(pins)) {
        return false;
    }

    ready = xSemaphoreCreateBinary();
    commands = xQueueCreate(COMMAND_QUEUE_DEPTH, sizeof(Command));
    bus = xSemaphoreCreateMutex();
    if (bus == nullptr || ready == nullptr || commands == nullptr) {
        ESP_LOGE(TAG, "out of memory");
        return false;
    }

    if (!initHandshake()) {
        return false;
    }
    if (xTaskCreatePinnedToCore(controlLinkTask, "controlLink", STACK_BYTES, nullptr, PRIORITY, nullptr, CORE) != pdPASS) {
        ESP_LOGE(TAG, "cannot create task");
        return false;
    }
    return true;
}
