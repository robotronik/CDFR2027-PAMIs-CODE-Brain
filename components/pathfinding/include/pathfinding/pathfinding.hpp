#pragma once

#include "pami/Pami.hpp"

// Starts the pathfinding task on core 1, lowest priority: reads pami.goal, writes pami.trajectory.
// It never commands the ControlBoard. pami must stay alive. Returns false if the task can't be created.
bool startPathfinding(Pami& pami);
