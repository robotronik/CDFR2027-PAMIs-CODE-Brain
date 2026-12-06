#pragma once

#include <stdint.h>

#include <vector>

#include "pami/Shared.hpp"

// x, y in mm, theta in rad (counter-clockwise)
struct pose_t {
        float x;
        float y;
        float theta;
};

// x, y in mm, table frame
struct point_t {
        float x;
        float y;
};

struct trajectory_t {
        pose_t goal; // the goal this trajectory answers
        std::vector<pose_t> points;
};

// Each part has its own writer
struct TableState {
        Shared<std::vector<point_t>> allies; // MastTask
        struct {
                Shared<std::vector<point_t>> fromLidar; // LidarTask
                Shared<std::vector<point_t>> fromMast;  // MastTask
        } opponents;
        Shared<std::vector<point_t>> gameObjects; // MastTask
};

// State the tasks share. One writer per field; only the logic commands the ControlBoard.
struct Pami {
        Shared<pose_t> pose;          // ControlLink, from the last ControlBoard reply
        Shared<uint8_t> controlFlags; // ControlLink, FLAG_* of control_link/protocol.hpp
        TableState table;
        Shared<pose_t> goal;             // logic
        Shared<trajectory_t> trajectory; // PathfindingTask
};
