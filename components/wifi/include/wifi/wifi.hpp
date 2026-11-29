#pragma once

// Joins CONFIG_WIFI_SSID as a station and stays on (OTA, then the vision mast during a match), reconnecting
// whenever it drops. Needs nvs_flash_init first.
// False if the SSID is empty or Wi-Fi can't start.
bool wifiStart();
// True once the station has an IP
bool wifiHasIp();
