#pragma once

#include "pami/Pami.hpp"

struct Move {
        bool stop;
        Pose target;
};

constexpr Move STOP = {true, {}};

bool samePose(const Pose& a, const Pose& b);

// STOP until the pathfinding has a trajectory to goal
Move driveTo(Pami& pami, const Pose& goal);
