#pragma once

#include "pami/Pami.hpp"

struct Move {
        bool stop;
        Pose target;
};

constexpr Move STOP = {true, {}};

bool samePose(const Pose& a, const Pose& b);

// Hands goal to the pathfinding task; STOP until its trajectory leads to goal
Move driveTo(Pami& pami, const Pose& goal);
