#include "ota/ota.hpp"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include <atomic>
#include <optional>

#include "controlLink/controlLink.hpp"
#include "esp_app_desc.h"
#include "esp_http_client.h"
#include "esp_https_ota.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_rom_crc.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "wifi/wifi.hpp"

static const char* TAG = "ota";

static constexpr int BEGIN_TIMEOUT_MS = 10000; // a last try can take 8 s more: 7 to look the name up, 1 to connect
static constexpr int BEGIN_RETRY_MS = 1000;
static constexpr int STACK_BYTES = 8192;
static constexpr int PRIORITY = 1;
static constexpr int CORE = 0;

static std::atomic<bool> finished{false};

static inline bool isSameImage(const esp_app_desc_t& a, const esp_app_desc_t& b) {
    return memcmp(a.app_elf_sha256, b.app_elf_sha256, sizeof(a.app_elf_sha256)) == 0;
}

// Returns nullptr when the server stays unreachable
static esp_https_ota_handle_t beginDownload() {
    esp_http_client_config_t http = {};
    http.url = CONFIG_OTA_SERVER_URL "/brain.bin";
    http.keep_alive_enable = true; // without it, a laptop that falls asleep in mid-download blocks us forever
    http.timeout_ms = 1000; // per connect/read, so a dead server costs ~1 s a try, but a slow transfer is not cut
    esp_https_ota_config_t config = {};
    config.http_config = &http;
    int64_t startUs = esp_timer_get_time();
    while (esp_timer_get_time() - startUs < BEGIN_TIMEOUT_MS * 1000LL) {
        // Without an IP the DNS lookup alone can take several seconds, so wait for the IP instead
        esp_https_ota_handle_t handle = nullptr;
        if (wifiHasIp() && esp_https_ota_begin(&config, &handle) == ESP_OK) {
            return handle;
        }
        vTaskDelay(pdMS_TO_TICKS(BEGIN_RETRY_MS));
    }
    return nullptr;
}

// True if the bootloader already rolled back from this image
static bool wasRolledBack(const esp_app_desc_t& image) {
    const esp_partition_t* invalidPart = esp_ota_get_last_invalid_partition();
    esp_app_desc_t invalid;
    if (invalidPart == nullptr || esp_ota_get_partition_description(invalidPart, &invalid) != ESP_OK) {
        return false;
    }
    return isSameImage(image, invalid);
}

// Empty if the served image is new and should be installed
static std::optional<OtaResult> whySkipped(esp_https_ota_handle_t handle, bool validated) {
    if (validated) { // this boot is the update
        return OtaResult::Updated;
    }
    esp_app_desc_t offered;
    if (esp_https_ota_get_img_desc(handle, &offered) != ESP_OK) {
        return OtaResult::Failed;
    }
    if (isSameImage(offered, *esp_app_get_description())) {
        return OtaResult::Same;
    }
    if (wasRolledBack(offered)) {
        return OtaResult::RolledBack;
    }
    return std::nullopt;
}

// Installs the served image if it is new, then restarts. Always consumes the handle.
static OtaResult updateBrain(esp_https_ota_handle_t handle, bool validated) {
    std::optional<OtaResult> skipped = whySkipped(handle, validated);
    if (skipped) {
        esp_https_ota_abort(handle);
        return *skipped;
    }

    esp_err_t err = esp_https_ota_perform(handle);
    while (err == ESP_ERR_HTTPS_OTA_IN_PROGRESS) {
        err = esp_https_ota_perform(handle);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "download failed: %s", esp_err_to_name(err));
        esp_https_ota_abort(handle);
        return OtaResult::Failed;
    }
    err = esp_https_ota_finish(handle); // frees the handle, even on error
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "finish failed: %s", esp_err_to_name(err));
        return OtaResult::Failed;
    }
    ESP_LOGI(TAG, "new image downloaded, restarting");
    esp_restart();
}

// Opens a GET request. Returns nullptr unless the server answers 200; *length is the Content-Length.
static esp_http_client_handle_t httpGet(const char* url, int64_t* length) {
    esp_http_client_config_t http = {};
    http.url = url;
    esp_http_client_handle_t client = esp_http_client_init(&http);
    if (client == nullptr) {
        return nullptr;
    }
    if (esp_http_client_open(client, 0) != ESP_OK) {
        ESP_LOGE(TAG, "cannot reach %s", url);
        esp_http_client_cleanup(client);
        return nullptr;
    }
    *length = esp_http_client_fetch_headers(client);
    int status = esp_http_client_get_status_code(client);
    if (status != 200) {
        ESP_LOGE(TAG, "%s: HTTP %d", url, status);
        esp_http_client_cleanup(client);
        return nullptr;
    }
    return client;
}

// Reads control.crc, the "<crc> <size>" line ota-serve.sh writes for control.bin
static bool fetchControlId(uint32_t* crc, uint32_t* size) {
    int64_t length = 0;
    esp_http_client_handle_t client = httpGet(CONFIG_OTA_SERVER_URL "/control.crc", &length);
    if (client == nullptr) {
        return false;
    }
    char text[32] = {};
    int n = esp_http_client_read(client, text, sizeof(text) - 1);
    esp_http_client_cleanup(client);
    return n > 0 && sscanf(text, "%" SCNu32 " %" SCNu32, crc, size) == 2;
}

// Writes the HTTP body (size bytes) into part. *crc is the CRC32 of what was written.
static bool copyToFlash(esp_http_client_handle_t client, const esp_partition_t* part, uint32_t size, uint32_t* crc) {
    uint32_t eraseSize = (size + part->erase_size - 1) / part->erase_size * part->erase_size;
    if (esp_partition_erase_range(part, 0, eraseSize) != ESP_OK) {
        return false;
    }
    *crc = 0;
    uint32_t done = 0;
    uint8_t buf[1024];
    while (done < size) {
        int n = esp_http_client_read(client, (char*)buf, sizeof(buf));
        if (n <= 0 || done + n > size) {
            return false;
        }
        if (esp_partition_write(part, done, buf, n) != ESP_OK) {
            return false;
        }
        *crc = esp_rom_crc32_le(*crc, buf, n);
        done += n;
    }
    return true;
}

// Downloads control.bin into the control partition. False unless it has the expected size and CRC.
static bool downloadControl(const esp_partition_t* part, uint32_t size, uint32_t crc) {
    if (size == 0 || size > part->size) {
        ESP_LOGE(TAG, "control.bin refused: size %" PRIu32, size);
        return false;
    }
    int64_t length = 0;
    esp_http_client_handle_t client = httpGet(CONFIG_OTA_SERVER_URL "/control.bin", &length);
    if (client == nullptr) {
        return false;
    }
    uint32_t written = 0;
    bool ok = length == size && copyToFlash(client, part, size, &written);
    esp_http_client_cleanup(client);
    if (!ok || written != crc) {
        ESP_LOGE(TAG, "control.bin download failed");
        return false;
    }
    return true;
}

// The CRC and size of the last image pushed to the Control are kept in NVS, so it is not pushed again every boot
static bool alreadyPushed(uint32_t crc, uint32_t size) {
    nvs_handle_t nvs;
    if (nvs_open("ota", NVS_READONLY, &nvs) != ESP_OK) {
        return false;
    }
    uint32_t oldCrc = 0;
    uint32_t oldSize = 0;
    esp_err_t err = nvs_get_u32(nvs, "ctl_crc", &oldCrc);
    if (err == ESP_OK) {
        err = nvs_get_u32(nvs, "ctl_size", &oldSize);
    }
    nvs_close(nvs);
    return err == ESP_OK && oldCrc == crc && oldSize == size;
}

static void savePushed(uint32_t crc, uint32_t size) {
    nvs_handle_t nvs;
    esp_err_t err = nvs_open("ota", NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "cannot save the control image CRC: %s", esp_err_to_name(err));
        return;
    }
    err = nvs_set_u32(nvs, "ctl_crc", crc);
    if (err == ESP_OK) {
        err = nvs_set_u32(nvs, "ctl_size", size);
    }
    if (err == ESP_OK) {
        err = nvs_commit(nvs);
    }
    nvs_close(nvs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "cannot save the control image CRC: %s", esp_err_to_name(err));
    }
}

static OtaResult updateControl() {
    const esp_partition_t* part =
        esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "control");
    if (part == nullptr) {
        ESP_LOGE(TAG, "no control partition");
        return OtaResult::Failed;
    }
    uint32_t crc = 0;
    uint32_t size = 0;
    if (!fetchControlId(&crc, &size)) {
        ESP_LOGE(TAG, "cannot read control.crc");
        return OtaResult::Failed;
    }
    if (alreadyPushed(crc, size)) {
        return OtaResult::Same;
    }
    if (!downloadControl(part, size, crc)) {
        return OtaResult::Failed;
    }
    OtaResult result = pushControlImage(part, size, crc);
    if (result != OtaResult::Failed) {
        savePushed(crc, size);
    }
    return result;
}

static void report(OtaResult brain, OtaResult control) {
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

static bool markImageValid() {
    esp_ota_img_states_t state;
    if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) != ESP_OK) {
        return false;
    }
    if (state != ESP_OTA_IMG_PENDING_VERIFY) {
        return false;
    }
    esp_ota_mark_app_valid_cancel_rollback();
    ESP_LOGI(TAG, "new image marked valid");
    return true;
}

static void runOta() {
    // Before anything else, so an unreachable server never causes a rollback
    bool validated = markImageValid();
    if (strlen(CONFIG_WIFI_SSID) == 0) {
        ESP_LOGI(TAG, "OTA off");
        return;
    }

    esp_https_ota_handle_t handle = beginDownload();
    if (handle == nullptr) {
        ESP_LOGW(TAG, "no server, OTA skipped");
        return;
    }
    OtaResult brain = updateBrain(handle, validated);
    OtaResult control = updateControl();
    report(brain, control);
}

static void otaTask(void*) {
    runOta();
    finished = true;
    vTaskDelete(nullptr);
}

bool startOta() {
    if (xTaskCreatePinnedToCore(otaTask, "ota", STACK_BYTES, nullptr, PRIORITY, nullptr, CORE) != pdPASS) {
        ESP_LOGE(TAG, "cannot create task");
        finished = true; // no OTA must not block the match
        return false;
    }
    return true;
}

bool otaFinished() {
    return finished;
}
