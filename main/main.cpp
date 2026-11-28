#include "board.hpp"
#include "esp_log.h"
#include "hello/hello.hpp"
#include "ota/ota.hpp"

static const char* TAG = "main";

extern "C" void app_main(void) {
    ESP_LOGI(TAG, "BrainBoard starting");

    if (!startHello()) {
        ESP_LOGE(TAG, "hello failed to start");
    }

    static ControlLink controlLink;
    if (!controlLink.start(CONTROL_LINK_PINS)) {
        ESP_LOGE(TAG, "control link failed to start");
    }

    if (!startOta(controlLink)) {
        ESP_LOGE(TAG, "ota failed to start");
    }
}
