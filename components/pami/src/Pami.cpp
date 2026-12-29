#include "pami/Pami.hpp"

#include <cmath>

// The mast is the most accurate, but it can't see the opposing PAMIs. The lidar only serves to find them, and for the
// emergency stop
std::vector<Robot> robotsFromMast(TableState& table) {
    std::vector<Robot> robots;
    for (auto* list : {&table.allies.pamis, &table.allies.mainRobots, &table.opponents.mainRobots}) {
        std::vector<Robot> listed;
        if (list->get(&listed, MAX_AGE)) {
            robots.insert(robots.end(), listed.begin(), listed.end());
        }
    }
    return robots;
}

std::vector<Robot> knownRobots(TableState& table) {
    std::vector<Robot> robots = robotsFromMast(table);
    std::vector<Robot> opposingPamis;
    if (table.opponents.pamis.get(&opposingPamis, MAX_AGE)) {
        robots.insert(robots.end(), opposingPamis.begin(), opposingPamis.end());
    }
    return robots;
}

// The PAMIs the defender may attack. None without the mast: the lidar can't tell them from ours
std::vector<Robot> opposingPamis(TableState& table) {
    // Older, ours have driven away from where the mast saw them, and would be taken for opposing ones
    static constexpr std::chrono::milliseconds MAX_ALLY_AGE{200};
    std::vector<Robot> allies;
    bool knowsWhereOursAre = table.allies.pamis.get(&allies, MAX_ALLY_AGE);
    std::vector<Robot> pamis;
    if (!knowsWhereOursAre || !table.opponents.pamis.get(&pamis, MAX_AGE)) {
        return {};
    }
    // The mast is late: the lidar sees a fast robot ahead of where the mast puts it
    static constexpr float LATE_DISTANCE = 200; // mm
    for (const Robot& robot : robotsFromMast(table)) {
        std::erase_if(pamis, [&](const Robot& pami) {
            float distance = std::hypot(pami.center.x - robot.center.x, pami.center.y - robot.center.y);
            return distance - robot.length / 2 < LATE_DISTANCE;
        });
    }
    return pamis;
}

// The defender goes right up to the PAMI it attacks: the path and the emergency stop must not treat it as an obstacle
void dropAttackedPami(std::vector<Robot>& robots, Pami& pami) {
    Point attackedPami;
    if (!pami.attackedPami.get(&attackedPami, MAX_AGE)) {
        return;
    }
    // A PAMI's diagonal is 247 mm. Longer, it is a main robot, maybe touching the PAMI: it must stay an obstacle
    static constexpr float MAX_PAMI_LENGTH = 250; // mm
    int closestIndex = -1; // none
    float closestDistance = PAMI_LENGTH;
    for (int i = 0; i < (int)robots.size(); i++) {
        float distance = std::hypot(robots[i].center.x - attackedPami.x, robots[i].center.y - attackedPami.y);
        if (robots[i].length < MAX_PAMI_LENGTH && distance < closestDistance) {
            closestIndex = i;
            closestDistance = distance;
        }
    }
    if (closestIndex >= 0) {
        robots.erase(robots.begin() + closestIndex);
    }
}
