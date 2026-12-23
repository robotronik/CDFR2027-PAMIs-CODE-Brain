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

constexpr float TABLE_HALF_WIDTH = 1000.0f;  // x, mm
constexpr float TABLE_HALF_LENGTH = 1500.0f; // y, mm

struct Trajectory {
        Pose goal; // the goal this trajectory answers
        std::vector<Pose> points;
};

struct TableState {
        Shared<std::vector<Point>> allies; // mastLink
        struct {
                Shared<std::vector<Point>> fromLidar; // lidar
                Shared<std::vector<Point>> fromMast;  // mastLink
        } opponents;
        Shared<std::vector<Point>> gameObjects; // mastLink
};

// Older data is treated as absent (ControlBoard unplugged, LIDAR silent, mast Wi-Fi down)
constexpr std::chrono::milliseconds MAX_AGE{500};

// State the tasks share. One writer per field; only the logic commands the ControlBoard.
struct Pami {
        Shared<Pose> pose;            // ControlLink, from the last ControlBoard reply
        // Set by ControlLink, cleared by the logic: FLAG_RESTARTED lasts one reply, the logic could miss it
        std::atomic<bool> controlRestarted{false};
        TableState table;
        Shared<Pose> goal;             // logic
        Shared<Trajectory> trajectory; // pathfinding
};
