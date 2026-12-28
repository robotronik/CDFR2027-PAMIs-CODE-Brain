#pragma once

#include <stdint.h>

#include "pami/Pami.hpp"

// No IDF includes: the host tests build this

enum class RoleId {
    Attacker,
    Defender,
};

const char* roleName(RoleId role);

// The same brain.bin runs on the 4 PAMIs: each one finds its config from its MAC at boot
struct PamiConfig {
        uint8_t mac[6]; // esp_read_mac(ESP_MAC_WIFI_STA), as in the OTA report
        int id;         // 1 to 4
        RoleId role;
        // Table frame: mm from the table center, x across the 2000 mm width, y along the 3000 mm length, rad CCW
        // For the blue team
        Pose start;
        Pose post; // attacker: the middle of its moat, theta along it. Defender: where it waits
};

constexpr int PAMI_COUNT = 4;
extern const PamiConfig PAMI_CONFIGS[PAMI_COUNT];

// nullptr if the MAC is not in PAMI_CONFIGS
const PamiConfig* findConfig(const uint8_t* mac);

// The table is mirrored across y = 0: blue starts at positive y, yellow at negative y
Pose teamPose(const Pose& bluePose, Team team);
