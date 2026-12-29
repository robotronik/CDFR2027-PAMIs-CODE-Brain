#include "pami/Pami.hpp"

#include <cmath>

// The mast is the most accurate, but it can't see the opposing PAMIs. The lidar only serves to find them, and for the
// emergency stop
std::vector<Square> robotsFromMast(TableState& table) {
    std::vector<Square> robots;
    for (auto* list : {&table.allies.pamis, &table.allies.mainRobots, &table.opponents.mainRobots}) {
        std::vector<Square> squares;
        if (list->get(&squares, MAX_AGE)) {
            robots.insert(robots.end(), squares.begin(), squares.end());
        }
    }
    return robots;
}

std::vector<Square> knownRobots(TableState& table) {
    std::vector<Square> robots = robotsFromMast(table);
    std::vector<Square> opponents;
    if (table.opponents.pamis.get(&opponents, MAX_AGE)) {
        robots.insert(robots.end(), opponents.begin(), opponents.end());
    }
    return robots;
}

// The PAMIs the defender may attack. None without the mast: the lidar can't tell them from ours
std::vector<Square> opposingPamis(TableState& table) {
    // Older, ours have driven away from where the mast saw them, and would be taken for opposing ones
    static constexpr std::chrono::milliseconds MAX_ALLY_AGE{200};
    std::vector<Square> allies;
    std::vector<Square> pamis;
    if (!table.allies.pamis.get(&allies, MAX_ALLY_AGE) || !table.opponents.pamis.get(&pamis, MAX_AGE)) {
        return {};
    }
    // The mast is late: the lidar sees a fast robot ahead of where the mast puts it
    static constexpr float LATE_MM = 200;
    for (const Square& robot : robotsFromMast(table)) {
        std::erase_if(pamis, [&](const Square& pami) {
            float distance = std::hypot(pami.center.x - robot.center.x, pami.center.y - robot.center.y);
            return distance - robot.length / 2 < LATE_MM;
        });
    }
    return pamis;
}

// The defender goes right up to the PAMI it attacks: the path and the emergency stop must not treat it as an obstacle
void dropAttackedPami(std::vector<Square>& robots, Pami& pami) {
    std::optional<Point> attackedPami;
    if (!pami.attackedPami.get(&attackedPami, MAX_AGE) || !attackedPami) {
        return;
    }
    // A PAMI's diagonal is 247 mm. Longer, it is a main robot, maybe touching the PAMI: it must stay an obstacle
    static constexpr float MAX_LENGTH = 250;
    size_t closest = 0;
    float closestDistance = PAMI_LENGTH;
    for (size_t i = 0; i < robots.size(); i++) {
        float distance = std::hypot(robots[i].center.x - attackedPami->x, robots[i].center.y - attackedPami->y);
        if (robots[i].length < MAX_LENGTH && distance < closestDistance) {
            closest = i;
            closestDistance = distance;
        }
    }
    if (closestDistance < PAMI_LENGTH) {
        robots.erase(robots.begin() + closest);
    }
}
