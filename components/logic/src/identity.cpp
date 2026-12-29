#include "logic/identity.hpp"

#include <math.h>
#include <string.h>

// TODO: get the real MACs, and measure the start poses. The posts come from plan G.1 of the rules
const PamiConfig PAMI_CONFIGS[PAMI_COUNT] = {
    {{0, 0, 0, 0, 0, 1}, 1, RoleId::Attacker, {-775, 1400, 0}, {0, -450, 0}},
    {{0, 0, 0, 0, 0, 2}, 2, RoleId::Attacker, {-925, 1400, 0}, {-571, -679, (float)M_PI_4}},
    {{0, 0, 0, 0, 0, 3}, 3, RoleId::Attacker, {925, 1400, 0}, {571, -679, -(float)M_PI_4}},
    {{0, 0, 0, 0, 0, 4}, 4, RoleId::Defender, {775, 1400, 0}, {0, 250, 0}},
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

Pose teamPose(const Pose& bluePose, Team team) {
    Pose pose = bluePose;
    if (team == Team::Yellow) {
        pose.y = -pose.y;
        pose.theta = -pose.theta;
    }
    return pose;
}
