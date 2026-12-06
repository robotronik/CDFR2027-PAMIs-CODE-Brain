#include "logic/identity.hpp"

#include <string.h>

// shortcut: placeholder MACs and start poses; fill them from the OTA server's reports (id=<mac>)
const config_t CONFIGS[CONFIG_COUNT] = {
    {{0, 0, 0, 0, 0, 1}, 1, ROLE_DIAGONAL_ATTACKER, {0, 0, 0}},
    {{0, 0, 0, 0, 0, 2}, 2, ROLE_DIAGONAL_ATTACKER, {0, 0, 0}},
    {{0, 0, 0, 0, 0, 3}, 3, ROLE_CENTER_ATTACKER, {0, 0, 0}},
    {{0, 0, 0, 0, 0, 4}, 4, ROLE_DEFENDER, {0, 0, 0}},
};

const char* roleName(role_t role) {
    switch (role) {
    case ROLE_DIAGONAL_ATTACKER:
        return "diagonal attacker";
    case ROLE_CENTER_ATTACKER:
        return "center attacker";
    case ROLE_DEFENDER:
        return "defender";
    }
    return "?";
}

const config_t* findConfig(const uint8_t* mac) {
    for (const config_t& config : CONFIGS) {
        if (memcmp(config.mac, mac, sizeof(config.mac)) == 0) {
            return &config;
        }
    }
    return nullptr;
}
