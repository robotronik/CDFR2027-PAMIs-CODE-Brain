#include "wifi/wifi.hpp"

#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"

static const char* TAG = "wifi";

// A failed association or a dropped link (it happens) is retried, forever
static void onDisconnected(void*, esp_event_base_t, int32_t, void*) {
    esp_wifi_connect();
}

bool wifiStart() {
    if (strlen(CONFIG_WIFI_SSID) == 0) {
        ESP_LOGI(TAG, "no SSID set");
        return false;
    }
    if (esp_netif_init() != ESP_OK) {
        return false;
    }
    esp_err_t err = esp_event_loop_create_default();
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
    strlcpy((char*)config.sta.ssid, CONFIG_WIFI_SSID, sizeof(config.sta.ssid));
    strlcpy((char*)config.sta.password, CONFIG_WIFI_PASSWORD, sizeof(config.sta.password));
    // credentials stay in RAM, not rewritten to flash at every boot
    return esp_wifi_set_storage(WIFI_STORAGE_RAM) == ESP_OK && esp_wifi_set_mode(WIFI_MODE_STA) == ESP_OK &&
           esp_wifi_set_config(WIFI_IF_STA, &config) == ESP_OK && esp_wifi_start() == ESP_OK &&
           esp_wifi_connect() == ESP_OK;
}

bool wifiHasIp() {
    esp_netif_ip_info_t ip = {};
    esp_netif_t* netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    return netif != nullptr && esp_netif_get_ip_info(netif, &ip) == ESP_OK && ip.ip.addr != 0;
}
