#include "lidar/lidar.hpp"

#include <cstring>

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "lidar";

static constexpr uart_port_t uart_num = UART_NUM_2;
static constexpr TickType_t TIMEOUT = pdMS_TO_TICKS(2000); // Slamtec SDK default

// Response types, from the descriptor's last byte
static constexpr uint8_t INFO_TYPE = 0x04;
static constexpr uint8_t HEALTH_TYPE = 0x06;
static constexpr uint8_t SCAN_TYPE = 0x81;

static constexpr uint8_t HEALTH_ERROR = 2;
static constexpr uint8_t C1_MAJOR_MODEL = 4;

static void initUart(const LidarPins& pins) {
    const int uart_buffer_size = (1024 * 2);
    ESP_ERROR_CHECK(uart_driver_install(uart_num, uart_buffer_size, uart_buffer_size, 0, nullptr, 0));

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
    ESP_ERROR_CHECK(uart_param_config(uart_num, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(uart_num, pins.tx, pins.rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

static bool writeRequest(LidarCommand command) {
    Request request;
    request.command = command;
    return uart_write_bytes(uart_num, &request, sizeof(request)) == sizeof(request);
}

static bool readBytes(void* out, size_t len) {
    if (uart_read_bytes(uart_num, out, len, TIMEOUT) != (int)len) {
        ESP_LOGE(TAG, "no answer");
        return false;
    }
    return true;
}

static bool request(LidarCommand command, uint8_t type, void* out, uint32_t size) {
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

// call in startLidar
bool initLidar(const LidarPins& pins) {
    initUart(pins);

    // ensure no scan is in progress
    writeRequest(LidarCommand::STOP);
    vTaskDelay(pdMS_TO_TICKS(10));
    uart_flush_input(uart_num);

    HealthResponse health;
    if (!request(LidarCommand::GET_HEALTH, HEALTH_TYPE, &health, sizeof(health))) {
        return false;
    }
    if (health.status == HEALTH_ERROR) {
        ESP_LOGE(TAG, "health error, code 0x%04x", health.errorCode);
        return false;
    }
    if (health.status != 0) {
        ESP_LOGW(TAG, "health warning, code 0x%04x", health.errorCode);
    }

    InfoResponse info;
    if (!request(LidarCommand::GET_INFO, INFO_TYPE, &info, sizeof(info))) {
        return false;
    }
    ESP_LOGI(TAG, "model %u.%u, firmware %u.%02u, hardware %u", info.model >> 4, info.model & 0xF,
             info.firmware >> 8, info.firmware & 0xFF, info.hardware);
    if (info.model >> 4 != C1_MAJOR_MODEL) {
        ESP_LOGE(TAG, "not a C1");
        return false;
    }

    return request(LidarCommand::SCAN, SCAN_TYPE, nullptr, sizeof(ResponseDataNode));
}

// Checks the node's sync and check bits, then converts it. False if the node is misaligned.
static bool decodeData(const ResponseDataNode& node, LidarPoint& point) {
    bool start = node.syncAndQuality & 0x1;
    bool inverseStart = node.syncAndQuality & 0x2;
    bool check = node.angle & 0x1;
    if (start == inverseStart || !check) {
        return false;
    }
    point.angle = (node.angle >> 1) / 64.0f;
    point.distance = node.distance / 4.0f;
    point.newScan = start;
    return true;
}

bool readPoint(LidarPoint& point) {
    ResponseDataNode node;
    uint8_t* bytes = (uint8_t*)&node;
    if (!readBytes(bytes, sizeof(node))) {
        return false;
    }
    // Misaligned in the stream: drop the oldest byte and read one more
    while (!decodeData(node, point)) {
        memmove(bytes, bytes + 1, sizeof(node) - 1);
        if (!readBytes(bytes + sizeof(node) - 1, 1)) {
            return false;
        }
    }
    return true;
}
