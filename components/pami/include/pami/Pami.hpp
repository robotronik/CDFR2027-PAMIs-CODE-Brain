#pragma once

#include <stdint.h>

#include <atomic>
#include <chrono>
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

// Something on the table. Each type defines its geometry
struct GameObject {
        Point center;
};

// Taken for a square. All the lidar sees but the stones is taken for a robot
struct Robot : GameObject {
        float length; // mm, what is seen of it
};

// A box of 320 x 110 x 110 mm: 110 x 110 on the table when it stands
struct Stone : GameObject {
        float theta;
        float length; // mm
        float width;  // mm
};

// The largest squares the rules allow, deployed (perimeters of 1400 and 700 mm): the mast doesn't give the sizes
constexpr float MAIN_ROBOT_LENGTH = 350.0f; // mm
constexpr float PAMI_LENGTH = 175.0f;       // mm
constexpr float OWN_RADIUS = 70.0f;         // mm, our PAMI up to the wheels

constexpr float TABLE_HALF_WIDTH = 1000.0f;  // x, mm
constexpr float TABLE_HALF_LENGTH = 1500.0f; // y, mm

struct TableState {
        struct {
                Shared<std::vector<Robot>> pamis;      // mastLink
                Shared<std::vector<Robot>> mainRobots; // mastLink
        } allies;
        struct {
                Shared<std::vector<Robot>> pamis;      // lidar: what it sees that the mast doesn't know
                Shared<std::vector<Robot>> mainRobots; // mastLink
        } opponents;
        Shared<std::vector<Stone>> stones;    // mastLink
        // lidar: every robot, where it is now. The emergency stop can't use the other lists: the mast's positions are late,
        // so a robot coming at us would be closer than we think
        Shared<std::vector<Robot>> currentLidarObstacles;
};

enum class Team : uint8_t {
    Blue = 1,
    Yellow = 2,
};

// Older data is treated as absent (ControlBoard unplugged, LIDAR silent, mast Wi-Fi down)
constexpr std::chrono::milliseconds MAX_AGE{500};

// State the tasks share. One writer per field; only the logic commands the ControlBoard.
struct Pami {
        Shared<Pose> pose;            // controlLink, from the last ControlBoard reply
        // The ControlBoard lost its pose, target and servo angles. Set by controlLink, cleared by the logic
        std::atomic<bool> controlRestarted{false};
        TableState table;
        Shared<Team> team;                                       // mastLink, written before startTime
        Shared<std::chrono::steady_clock::time_point> startTime; // mastLink, when the start cord was pulled
        // Set by the logic once pose is the start pose, in the table frame. False again while a new match starts
        std::atomic<bool> hasStarted{false};
        Shared<Pose> goal;              // logic
        Shared<Point> attackedPami;     // logic: the PAMI the defender attacks
        Shared<std::vector<Pose>> path; // pathfinding. Its last point is the goal it was planned for
};

std::vector<Robot> robotsFromMast(TableState& table);
std::vector<Robot> knownRobots(TableState& table);
std::vector<Robot> opposingPamis(TableState& table);
void dropAttackedPami(std::vector<Robot>& robots, Pami& pami);
