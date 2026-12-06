#pragma once

#include <stdint.h>

#include "pami/Pami.hpp"

// No IDF includes: the host tests build this

enum role_t {
    ROLE_DIAGONAL_ATTACKER,
    ROLE_CENTER_ATTACKER,
    ROLE_DEFENDER,
};

const char* roleName(role_t role);

// The same brain.bin runs on the 4 PAMIs: each one finds its config from its MAC at boot
struct config_t {
        uint8_t mac[6]; // esp_read_mac(ESP_MAC_WIFI_STA), as in the OTA report
        int id;         // 1 to 4
        role_t role;
        pose_t start; // TODO: for which team color, once the symmetry axis is known
        // TODO: named servo actions (servo id + angle), with the role FSMs
};

constexpr int CONFIG_COUNT = 4;
extern const config_t CONFIGS[CONFIG_COUNT];

// nullptr if the MAC is not in CONFIGS
const config_t* findConfig(const uint8_t* mac);
