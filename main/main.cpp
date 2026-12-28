#include "board.hpp"
#include "esp_log.h"
#include "esp_mac.h"
#include "lidar/lidarTask.hpp"
#include "logic/Attacker.hpp"
#include "logic/Defender.hpp"
#include "logic/identity.hpp"
#include "logic/LogicTask.hpp"
#include "mastLink/mastLink.hpp"
#include "nvs_flash.h"
#include "ota/ota.hpp"
#include "pathfinding/pathfinding.hpp"
#include "wifi/wifi.hpp"

static const char* TAG = "main";

// Debug: false = not started. To turn off Wi-Fi and OTA, empty WIFI_SSID in menuconfig
static constexpr bool DEBUG_ENABLE_CONTROL_LINK = true; // if false, set DEBUG_ENABLE_LOGIC to false too
static constexpr bool DEBUG_ENABLE_MAST_LINK = true; // if false, the match never starts
static constexpr bool DEBUG_ENABLE_LIDAR = true; // if false, no obstacle avoidance
static constexpr bool DEBUG_ENABLE_PATHFINDING = true;
static constexpr bool DEBUG_ENABLE_LOGIC = true;

// NVS holds the Wi-Fi calibration and the last Control image OTA pushed
static void initNvs() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_flash_init failed: %s", esp_err_to_name(err));
    }
}

extern "C" void app_main(void) {
    ESP_LOGI(TAG, "BrainBoard starting");
    if (!DEBUG_ENABLE_CONTROL_LINK || !DEBUG_ENABLE_MAST_LINK || !DEBUG_ENABLE_LIDAR ||
        !DEBUG_ENABLE_PATHFINDING || !DEBUG_ENABLE_LOGIC) {
        ESP_LOGW(TAG, "debug: some tasks are disabled in main.cpp");
    }

    static Pami pami;
    static ControlLink controlLink(pami);
    if (DEBUG_ENABLE_CONTROL_LINK && !controlLink.start(CONTROL_LINK_PINS)) {
        ESP_LOGE(TAG, "control link failed to start");
    }

    initNvs();
    if (!wifiStart()) {
        ESP_LOGW(TAG, "Wi-Fi off");
    }

    if (!startOta(controlLink)) {
        ESP_LOGE(TAG, "ota failed to start");
    }
    if (DEBUG_ENABLE_LIDAR && !startLidar(pami, LIDAR_PINS)) {
        ESP_LOGE(TAG, "lidar failed to start");
    }
    if (DEBUG_ENABLE_PATHFINDING && !startPathfinding(pami)) {
        ESP_LOGE(TAG, "pathfinding failed to start");
    }

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    const PamiConfig* config = findConfig(mac);
    if (config == nullptr) {
        // Without the logic nothing commands the ControlBoard, so the PAMI stays still
        ESP_LOGE(TAG, "unknown MAC %02x%02x%02x%02x%02x%02x: add it to PAMI_CONFIGS, PAMI stays still", mac[0], mac[1],
                 mac[2], mac[3], mac[4], mac[5]);
        return;
    }
    ESP_LOGI(TAG, "PAMI %d, %s", config->id, roleName(config->role));
    if (DEBUG_ENABLE_MAST_LINK && !startMastLink(pami, config->id)) {
        ESP_LOGE(TAG, "mast link failed to start");
    }

    static Attacker attacker;
    static Defender defender;
    Role& role = config->role == RoleId::Attacker ? static_cast<Role&>(attacker) : defender;
    static LogicTask logicTask(pami, controlLink, role, *config);
    if (DEBUG_ENABLE_LOGIC && !logicTask.start()) {
        ESP_LOGE(TAG, "logic failed to start");
    }
}
