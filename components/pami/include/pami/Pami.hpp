#pragma once

#include <stdint.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <optional>
#include <vector>

#include "pami/Shared.hpp"

// x, y in mm, theta in rad (counter-clockwise)
struct Pose {
        float x;
        float y;
        float theta;
};

// x, y in mm, table frame
struct Point {
        float x;
        float y;
};

// Something on the table. Each type adds its size
struct GameObject {
        Point center;
};

// All the lidar can tell: what it sees is taken for a square, at any angle
struct Square : GameObject {
        float length; // mm, what is seen of it
};

// A box of 320 x 110 x 110 mm: 110 x 110 on the table when it stands
struct Stone : GameObject {
        float theta;
        float length; // mm, along theta
        float width;  // mm
};

// The largest squares the rules allow, deployed: the mast sees where a robot is, not its size
constexpr float MAIN_ROBOT_LENGTH = 350.0f; // mm
constexpr float PAMI_LENGTH = 175.0f;       // mm

constexpr float TABLE_HALF_WIDTH = 1000.0f;  // x, mm
constexpr float TABLE_HALF_LENGTH = 1500.0f; // y, mm

struct TableState {
        struct {
                Shared<std::vector<Square>> pamis;      // mastLink
                Shared<std::vector<Square>> mainRobots; // mastLink
        } allies;
        struct {
                Shared<std::vector<Square>> pamis;      // lidar: what it sees that the mast doesn't know
                Shared<std::vector<Square>> mainRobots; // mastLink
        } opponents;
        Shared<std::vector<Stone>> stones;     // mastLink
        Shared<std::vector<Square>> obstacles; // lidar: all it sees but the stones, for the emergency stop
};

enum class Team : uint8_t {
    Blue = 1,
    Yellow = 2,
};

// Older data is treated as absent (ControlBoard unplugged, LIDAR silent, mast Wi-Fi down)
constexpr std::chrono::milliseconds MAX_AGE{500};

// The robots whose position comes from the mast. The lists it no longer updates are left out
inline std::vector<Square> robotsFromMast(TableState& table) {
    std::vector<Square> robots;
    for (auto* list : {&table.allies.pamis, &table.allies.mainRobots, &table.opponents.mainRobots}) {
        std::vector<Square> squares;
        if (list->get(&squares, MAX_AGE)) {
            robots.insert(robots.end(), squares.begin(), squares.end());
        }
    }
    return robots;
}

// All the robots but us
inline std::vector<Square> knownRobots(TableState& table) {
    std::vector<Square> robots = robotsFromMast(table);
    std::vector<Square> opponents;
    if (table.opponents.pamis.get(&opponents, MAX_AGE)) {
        robots.insert(robots.end(), opponents.begin(), opponents.end());
    }
    return robots;
}

// To attack one. Empty without the mast: ours would be among them
inline std::vector<Square> opposingPamis(TableState& table) {
    std::vector<Square> allies;
    std::vector<Square> pamis;
    if (!table.allies.pamis.get(&allies, MAX_AGE) || !table.opponents.pamis.get(&pamis, MAX_AGE)) {
        return {};
    }
    // The mast's positions are late: the lidar sees a part of a fast robot out of them
    static constexpr float LATE_MM = 200;
    for (const Square& robot : robotsFromMast(table)) {
        std::erase_if(pamis, [&](const Square& pami) {
            float distance = std::hypot(pami.center.x - robot.center.x, pami.center.y - robot.center.y);
            return distance - robot.length / 2 < LATE_MM;
        });
    }
    return pamis;
}

// State the tasks share. One writer per field; only the logic commands the ControlBoard.
struct Pami {
        Shared<Pose> pose;            // controlLink, from the last ControlBoard reply
        // Set by controlLink, cleared by the logic: FLAG_RESTARTED lasts one reply, the logic could miss it
        std::atomic<bool> controlRestarted{false};
        TableState table;
        Shared<Team> team;                                       // mastLink, written before startTime
        Shared<std::chrono::steady_clock::time_point> startTime; // mastLink, when the start cord was pulled
        // Set by the logic when it sends the start pose: pose is in the table frame about 2 SPI exchanges later
        std::atomic<bool> hasStarted{false};
        Shared<Pose> goal;              // logic
        Shared<std::optional<Point>> attacked; // logic: the PAMI the defender attacks
        Shared<std::vector<Pose>> path; // pathfinding. Its last point is the goal it was planned for
};

// The PAMI we attack is not an obstacle, but what is beside it is
inline void dropAttacked(std::vector<Square>& robots, Pami& pami) {
    std::optional<Point> attacked;
    if (!pami.attacked.get(&attacked, MAX_AGE) || !attacked) {
        return;
    }
    // Longer than a PAMI's diagonal, it is a main robot that touches it
    static constexpr float MAX_LENGTH = 250;
    size_t closest = 0;
    float closestDistance = PAMI_LENGTH;
    for (size_t i = 0; i < robots.size(); i++) {
        float distance = std::hypot(robots[i].center.x - attacked->x, robots[i].center.y - attacked->y);
        if (robots[i].length < MAX_LENGTH && distance < closestDistance) {
            closest = i;
            closestDistance = distance;
        }
    }
    if (closestDistance < PAMI_LENGTH) {
        robots.erase(robots.begin() + closest);
    }
}
