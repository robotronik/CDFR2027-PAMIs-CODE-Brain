#include "lidar/lidar.hpp"

#include <cstring>

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "lidar";

static constexpr uart_port_t UART_PORT = UART_NUM_2;
static constexpr TickType_t TIMEOUT = pdMS_TO_TICKS(3000); // the first point comes 2.1 s after SCAN (motor spin-up)

// Response types, from the descriptor's last byte
static constexpr uint8_t INFO_TYPE = 0x04;
static constexpr uint8_t HEALTH_TYPE = 0x06;
static constexpr uint8_t SCAN_TYPE = 0x81;

static constexpr uint8_t HEALTH_ERROR = 2;
static constexpr uint8_t C1_MAJOR_MODEL = 4;

static void initUart(const LidarPins& pins) {
    const int uartBufferSize = (1024 * 2);
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, uartBufferSize, uartBufferSize, 0, nullptr, 0));

    uart_config_t uart_config = {
        .baud_rate = 460800, // RPLidar C1
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .source_clk = UART_SCLK_DEFAULT,
        .flags = {},
    };
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT, pins.tx, pins.rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

static inline bool writeRequest(LidarCommand command) {
    Request request;
    request.command = command;
    return uart_write_bytes(UART_PORT, &request, sizeof(request)) == sizeof(request);
}

static bool readBytes(void* out, size_t len) {
    if (uart_read_bytes(UART_PORT, out, len, TIMEOUT) != (int)len) {
        ESP_LOGE(TAG, "no answer");
        return false;
    }
    return true;
}

static bool sendCommand(LidarCommand command, uint8_t type, void* out, uint32_t size) {
    if (!writeRequest(command)) {
        ESP_LOGE(TAG, "could not send command 0x%02x", (unsigned)command);
        return false;
    }
    ResponseDescriptor descriptor;
    if (!readBytes(&descriptor, sizeof(descriptor))) {
        return false;
    }
    uint32_t dataSize = descriptor.sizeAndMode & 0x3FFFFFFF;
    if (descriptor.start != 0xA5 || descriptor.check != 0x5A || descriptor.type != type || dataSize != size) {
        ESP_LOGE(TAG, "bad descriptor for command 0x%02x", (unsigned)command);
        return false;
    }
    return out == nullptr || readBytes(out, size);
}

static bool checkHealth() {
    HealthResponse health;
    if (!sendCommand(LidarCommand::GET_HEALTH, HEALTH_TYPE, &health, sizeof(health))) {
        return false;
    }
    if (health.status == HEALTH_ERROR) {
        ESP_LOGE(TAG, "health error, code 0x%04x", health.errorCode);
        return false;
    }
    if (health.status != 0) {
        ESP_LOGW(TAG, "health warning, code 0x%04x", health.errorCode);
    }
    return true;
}

static bool checkModel() {
    InfoResponse info;
    if (!sendCommand(LidarCommand::GET_INFO, INFO_TYPE, &info, sizeof(info))) {
        return false;
    }
    ESP_LOGI(TAG, "model %u.%u, firmware %u.%02u, hardware %u", info.model >> 4, info.model & 0xF,
             info.firmware >> 8, info.firmware & 0xFF, info.hardware);
    if (info.model >> 4 != C1_MAJOR_MODEL) {
        ESP_LOGE(TAG, "not a C1");
        return false;
    }
    return true;
}

// call in startLidar
bool initLidar(const LidarPins& pins) {
    initUart(pins);

    // ensure no scan is in progress
    writeRequest(LidarCommand::STOP);
    vTaskDelay(pdMS_TO_TICKS(10));
    uart_flush_input(UART_PORT);

    if (!checkHealth()) {
        return false;
    }
    if (!checkModel()) {
        return false;
    }
    return sendCommand(LidarCommand::SCAN, SCAN_TYPE, nullptr, sizeof(ResponseDataNode));
}

bool readPoint(LidarPoint& point) {
    ResponseDataNode node;
    uint8_t* bytes = (uint8_t*)&node;
    if (!readBytes(bytes, sizeof(node))) {
        return false;
    }
    // Misaligned in the stream: drop the oldest byte and read one more
    while (!decodeNode(node, point)) {
        memmove(bytes, bytes + 1, sizeof(node) - 1);
        if (!readBytes(bytes + sizeof(node) - 1, 1)) {
            return false;
        }
    }
    return true;
}
