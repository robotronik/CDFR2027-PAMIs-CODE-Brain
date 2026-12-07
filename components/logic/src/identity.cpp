#include "logic/identity.hpp"

#include <string.h>

// shortcut: placeholder MACs and start poses; fill them from the OTA server's reports (id=<mac>)
const Config CONFIGS[CONFIG_COUNT] = {
    {{0, 0, 0, 0, 0, 1}, 1, RoleId::Attacker, {0, 0, 0}},
    {{0, 0, 0, 0, 0, 2}, 2, RoleId::Attacker, {0, 0, 0}},
    {{0, 0, 0, 0, 0, 3}, 3, RoleId::Attacker, {0, 0, 0}},
    {{0, 0, 0, 0, 0, 4}, 4, RoleId::Defender, {0, 0, 0}},
};

const char* roleName(RoleId role) {
    switch (role) {
        case RoleId::Attacker:
            return "attacker";
        case RoleId::Defender:
            return "defender";
    }
    return "?";
}

const Config* findConfig(const uint8_t* mac) {
    for (const Config& config : CONFIGS) {
        if (memcmp(config.mac, mac, sizeof(config.mac)) == 0) {
            return &config;
        }
    }
    return nullptr;
}
