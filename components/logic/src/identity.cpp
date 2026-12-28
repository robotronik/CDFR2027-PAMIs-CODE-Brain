#include "logic/identity.hpp"

#include <string.h>

// TODO: replace placeholders (get real values)
const PamiConfig PAMI_CONFIGS[PAMI_COUNT] = {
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

const PamiConfig* findConfig(const uint8_t* mac) {
    for (const PamiConfig& config : PAMI_CONFIGS) {
        if (memcmp(config.mac, mac, sizeof(config.mac)) == 0) {
            return &config;
        }
    }
    return nullptr;
}

Pose startPose(const PamiConfig& config, Team team) {
    Pose pose = config.start;
    if (team == Team::Yellow) {
        pose.y = -pose.y;
        pose.theta = -pose.theta;
    }
    return pose;
}
