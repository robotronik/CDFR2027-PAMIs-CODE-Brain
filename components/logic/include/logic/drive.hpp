#pragma once

#include "pami/Pami.hpp"

struct move_t {
        bool stop;
        pose_t target;
};

constexpr move_t STOP = {true, {}};

bool samePose(const pose_t& a, const pose_t& b);

// Hands goal to the pathfinding task; STOP until its trajectory leads to goal
move_t driveTo(Pami& pami, const pose_t& goal);
