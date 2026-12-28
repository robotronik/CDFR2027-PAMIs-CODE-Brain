#pragma once

#include <stdint.h>

#include <atomic>
#include <chrono>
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
constexpr float OWN_RADIUS = 70.0f;         // mm, our PAMI up to the wheels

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

// State the tasks share. One writer per field; only the logic commands the ControlBoard.
struct Pami {
        Shared<Pose> pose;            // controlLink, from the last ControlBoard reply
        // Set by controlLink, cleared by the logic: FLAG_RESTARTED lasts one reply, the logic could miss it
        std::atomic<bool> controlRestarted{false};
        TableState table;
        Shared<Team> team;                                       // mastLink, written before startTime
        Shared<std::chrono::steady_clock::time_point> startTime; // mastLink, when the start cord was pulled
        // Set by the logic once pose is the start pose, in the table frame
        std::atomic<bool> hasStarted{false};
        Shared<Pose> goal;              // logic
        Shared<std::optional<Point>> attackedPami; // logic: the PAMI the defender attacks
        Shared<std::vector<Pose>> path; // pathfinding. Its last point is the goal it was planned for
};

// The robots whose position comes from the mast. The lists it no longer updates are left out
std::vector<Square> robotsFromMast(TableState& table);
// All the robots but us
std::vector<Square> knownRobots(TableState& table);
// The ones we may attack. Empty without the mast: we couldn't tell them from ours
std::vector<Square> opposingPamis(TableState& table);
// The PAMI we attack is not an obstacle, but what is beside it is
void dropAttackedPami(std::vector<Square>& robots, Pami& pami);
