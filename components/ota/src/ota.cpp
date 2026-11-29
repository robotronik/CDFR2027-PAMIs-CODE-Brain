#include "ota/ota.hpp"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_https_ota.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_rom_crc.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char* TAG = "ota";

static const int BEGIN_TRIES = 10;
static const int BEGIN_RETRY_MS = 1000;

static bool sameImage(const esp_app_desc_t& a, const esp_app_desc_t& b) {
    return memcmp(a.app_elf_sha256, b.app_elf_sha256, sizeof(a.app_elf_sha256)) == 0;
}

// A failed association (it happens) is retried until wifiOff; beginDownload's tries bound the wait
static void onDisconnected(void*, esp_event_base_t, int32_t, void*) {
    esp_wifi_connect();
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
    if (esp_wifi_init(&init) != ESP_OK ||
        esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, onDisconnected, nullptr) != ESP_OK) {
        return false;
    }
    wifi_config_t config = {};
    strlcpy((char*)config.sta.ssid, CONFIG_OTA_WIFI_SSID, sizeof(config.sta.ssid));
    strlcpy((char*)config.sta.password, CONFIG_OTA_WIFI_PASSWORD, sizeof(config.sta.password));
    // credentials stay in RAM, not rewritten to flash at every boot
    return esp_wifi_set_storage(WIFI_STORAGE_RAM) == ESP_OK && esp_wifi_set_mode(WIFI_MODE_STA) == ESP_OK && esp_wifi_set_config(WIFI_IF_STA, &config) == ESP_OK &&
           esp_wifi_start() == ESP_OK && esp_wifi_connect() == ESP_OK;
}

static void wifiOff() {
    esp_event_handler_unregister(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, onDisconnected); // or disconnect reconnects
    esp_wifi_disconnect();
    esp_wifi_stop();
    esp_wifi_deinit();
    ESP_LOGI(TAG, "Wi-Fi off");
}

// nullptr when the server stays unreachable
static esp_https_ota_handle_t beginDownload() {
    esp_http_client_config_t http = {};
    http.url = CONFIG_OTA_SERVER_URL "/brain.bin";
    http.timeout_ms = 1000; // per connect/read, so a dead server costs ~1 s a try, but a slow transfer is not cut
    esp_https_ota_config_t config = {};
    config.http_config = &http;
    for (int i = 0; i < BEGIN_TRIES; i++) {
        // Without an IP the DNS lookup alone can take several seconds, so wait for the IP instead
        esp_netif_ip_info_t ip = {};
        esp_netif_get_ip_info(esp_netif_get_handle_from_ifkey("WIFI_STA_DEF"), &ip);
        esp_https_ota_handle_t handle = nullptr;
        if (ip.ip.addr != 0 && esp_https_ota_begin(&config, &handle) == ESP_OK) {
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
        if (err == ESP_OK) {
            err = esp_https_ota_finish(handle); // frees the handle, even on error
            if (err == ESP_OK) {
                ESP_LOGI(TAG, "new image downloaded, restarting");
                esp_restart();
            }
            ESP_LOGE(TAG, "finish failed: %s", esp_err_to_name(err));
        } else {
            ESP_LOGE(TAG, "download failed: %s", esp_err_to_name(err));
            esp_https_ota_abort(handle);
        }
        return OTA_FAILED;
    }
    esp_https_ota_abort(handle);
    return result;
}

// CRC32 and size of the served control.bin, from the "<crc> <size>" line ota-serve.sh writes to control.crc
static bool fetchControlId(uint32_t* crc, uint32_t* size) {
    esp_http_client_config_t http = {};
    http.url = CONFIG_OTA_SERVER_URL "/control.crc";
    esp_http_client_handle_t client = esp_http_client_init(&http);
    if (client == nullptr) {
        return false;
    }
    char text[32] = {};
    bool ok = esp_http_client_open(client, 0) == ESP_OK && esp_http_client_fetch_headers(client) > 0 &&
              esp_http_client_get_status_code(client) == 200 &&
              esp_http_client_read(client, text, sizeof(text) - 1) > 0 &&
              sscanf(text, "%" SCNu32 " %" SCNu32, crc, size) == 2;
    esp_http_client_cleanup(client);
    return ok;
}

// Downloads control.bin into the control partition. False unless it has the size and CRC from control.crc.
static bool downloadControl(const esp_partition_t* part, uint32_t size, uint32_t crc) {
    if (size == 0 || size > part->size) { // checked before any erase
        ESP_LOGE(TAG, "control.bin refused: size %lu", (unsigned long)size);
        return false;
    }
    esp_http_client_config_t http = {};
    http.url = CONFIG_OTA_SERVER_URL "/control.bin";
    esp_http_client_handle_t client = esp_http_client_init(&http);
    if (client == nullptr) {
        return false;
    }
    bool ok = esp_http_client_open(client, 0) == ESP_OK && esp_http_client_fetch_headers(client) == size &&
              esp_http_client_get_status_code(client) == 200 &&
              esp_partition_erase_range(part, 0, (size + part->erase_size - 1) / part->erase_size * part->erase_size) ==
                  ESP_OK;
    uint32_t got = 0;
    uint32_t done = 0;
    uint8_t buf[1024];
    while (ok && done < size) {
        int n = esp_http_client_read(client, (char*)buf, sizeof(buf));
        ok = n > 0 && done + n <= size && esp_partition_write(part, done, buf, n) == ESP_OK;
        if (ok) {
            got = esp_rom_crc32_le(got, buf, n);
            done += n;
        }
    }
    esp_http_client_cleanup(client);
    if (!ok || got != crc) {
        ESP_LOGE(TAG, "control.bin download failed at %lu of %lu", (unsigned long)done, (unsigned long)size);
        return false;
    }
    return true;
}

// Pushes the served Control image unless it is the one already pushed (CRC and size kept in NVS)
static ota_result_t updateControl(ControlLink& link) {
    const esp_partition_t* part =
        esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)0x40, "control");
    uint32_t crc = 0;
    uint32_t size = 0;
    if (part == nullptr || !fetchControlId(&crc, &size)) {
        ESP_LOGE(TAG, "no control partition or no control.crc");
        return OTA_FAILED;
    }
    nvs_handle_t nvs;
    uint32_t oldCrc = 0;
    uint32_t oldSize = 0;
    bool open = nvs_open("ota", NVS_READWRITE, &nvs) == ESP_OK;
    bool known =
        open && nvs_get_u32(nvs, "ctl_crc", &oldCrc) == ESP_OK && nvs_get_u32(nvs, "ctl_size", &oldSize) == ESP_OK;
    ota_result_t result = OTA_SAME;
    if (!known || oldCrc != crc || oldSize != size) {
        result = downloadControl(part, size, crc) ? link.pushImage(part, size, crc) : OTA_FAILED;
        if (open && result != OTA_FAILED &&
            (nvs_set_u32(nvs, "ctl_crc", crc) != ESP_OK || nvs_set_u32(nvs, "ctl_size", size) != ESP_OK ||
             nvs_commit(nvs) != ESP_OK)) {
            ESP_LOGE(TAG, "cannot save the control image CRC");
        }
    }
    if (open) {
        nvs_close(nvs);
    }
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

static void otaTask(void* arg) {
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
            ota_result_t control = updateControl(*(ControlLink*)arg);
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
