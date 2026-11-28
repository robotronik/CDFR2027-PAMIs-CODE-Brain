#include "ota/ota.hpp"

#include <string.h>

#include "esp_app_desc.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_https_ota.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

static const char* TAG = "ota";

static const int BEGIN_TRIES = 10;
static const int BEGIN_RETRY_MS = 1000;

static bool sameImage(const esp_app_desc_t& a, const esp_app_desc_t& b) {
    return memcmp(a.app_elf_sha256, b.app_elf_sha256, sizeof(a.app_elf_sha256)) == 0;
}

// Wi-Fi up and connecting; the first esp_https_ota_begin retries cover the time until the IP is ready
static bool wifiStart() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK || esp_netif_init() != ESP_OK) {
        return false;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return false;
    }
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&init) != ESP_OK) {
        return false;
    }
    wifi_config_t config = {};
    strlcpy((char*)config.sta.ssid, CONFIG_OTA_WIFI_SSID, sizeof(config.sta.ssid));
    strlcpy((char*)config.sta.password, CONFIG_OTA_WIFI_PASSWORD, sizeof(config.sta.password));
    return esp_wifi_set_mode(WIFI_MODE_STA) == ESP_OK && esp_wifi_set_config(WIFI_IF_STA, &config) == ESP_OK &&
           esp_wifi_start() == ESP_OK && esp_wifi_connect() == ESP_OK;
}

static void wifiOff() {
    esp_wifi_disconnect();
    esp_wifi_stop();
    esp_wifi_deinit();
    ESP_LOGI(TAG, "Wi-Fi off");
}

// nullptr when the server stays unreachable
static esp_https_ota_handle_t beginDownload() {
    esp_http_client_config_t http = {};
    http.url = CONFIG_OTA_SERVER_URL "/brain.bin";
    esp_https_ota_config_t config = {};
    config.http_config = &http;
    for (int i = 0; i < BEGIN_TRIES; i++) {
        esp_https_ota_handle_t handle = nullptr;
        if (esp_https_ota_begin(&config, &handle) == ESP_OK) {
            return handle;
        }
        vTaskDelay(pdMS_TO_TICKS(BEGIN_RETRY_MS));
    }
    return nullptr;
}

// Downloads the image if it differs from the running one. Restarts after a full download.
static ota_result_t updateBrain(esp_https_ota_handle_t handle, bool validated) {
    ota_result_t result = OTA_FAILED;
    esp_app_desc_t offered;
    esp_app_desc_t invalid;
    const esp_partition_t* lastInvalid = esp_ota_get_last_invalid_partition();
    if (validated) {
        result = OTA_UPDATED;
    } else if (esp_https_ota_get_img_desc(handle, &offered) != ESP_OK) {
        // result stays failed
    } else if (sameImage(offered, *esp_app_get_description())) {
        result = OTA_SAME;
    } else if (lastInvalid != nullptr && esp_ota_get_partition_description(lastInvalid, &invalid) == ESP_OK &&
               sameImage(offered, invalid)) {
        result = OTA_ROLLED_BACK;
    } else {
        esp_err_t err = ESP_OK;
        do {
            err = esp_https_ota_perform(handle);
        } while (err == ESP_ERR_HTTPS_OTA_IN_PROGRESS);
        if (err == ESP_OK && esp_https_ota_finish(handle) == ESP_OK) {
            ESP_LOGI(TAG, "new image downloaded, restarting");
            esp_restart();
        }
        ESP_LOGE(TAG, "download failed: %s", esp_err_to_name(err));
        if (err != ESP_OK) {
            esp_https_ota_abort(handle);
        }
        return OTA_FAILED;
    }
    esp_https_ota_abort(handle);
    return result;
}

static void report(ota_result_t brain, ota_result_t control) {
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    char url[160];
    snprintf(url, sizeof(url), "%s/report?id=%02x%02x%02x%02x%02x%02x&brain=%s&control=%s", CONFIG_OTA_SERVER_URL,
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], otaResultName(brain), otaResultName(control));
    esp_http_client_config_t http = {};
    http.url = url;
    esp_http_client_handle_t client = esp_http_client_init(&http);
    if (client == nullptr) {
        return;
    }
    esp_err_t err = esp_http_client_perform(client); // status code ignored on purpose
    ESP_LOGI(TAG, "report %s: %s", url, esp_err_to_name(err));
    esp_http_client_cleanup(client);
}

static void otaTask(void*) {
    // The trial image is validated before anything else, so an unreachable server never causes a rollback
    bool validated = false;
    esp_ota_img_states_t state;
    if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK &&
        state == ESP_OTA_IMG_PENDING_VERIFY) {
        esp_ota_mark_app_valid_cancel_rollback();
        validated = true;
        ESP_LOGI(TAG, "new image marked valid");
    }
    if (strlen(CONFIG_OTA_WIFI_SSID) == 0) {
        ESP_LOGI(TAG, "OTA off");
        vTaskDelete(nullptr);
    }

    if (wifiStart()) {
        esp_https_ota_handle_t handle = beginDownload();
        if (handle != nullptr) {
            ota_result_t brain = updateBrain(handle, validated);
            ota_result_t control = OTA_FAILED; // the Control push comes later
            report(brain, control);
        }
    }
    wifiOff();
    vTaskDelete(nullptr);
}

bool startOta(ControlLink& link) {
    if (xTaskCreate(otaTask, "ota", 8192, &link, 1, nullptr) != pdPASS) {
        ESP_LOGE(TAG, "cannot create task");
        return false;
    }
    return true;
}
