#include "board.hpp"
#include "esp_log.h"
#include "hello/hello.hpp"
#include "nvs_flash.h"
#include "ota/ota.hpp"
#include "wifi/wifi.hpp"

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

    // NVS holds the Wi-Fi calibration and the last Control image OTA pushed
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_flash_init failed: %s", esp_err_to_name(err));
    }

    if (!wifiStart()) {
        ESP_LOGW(TAG, "Wi-Fi off");
    }

    if (!startOta(controlLink)) {
        ESP_LOGE(TAG, "ota failed to start");
    }
}
