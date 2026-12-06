#pragma once

#include "pami/Pami.hpp"

// Starts the task that writes pami.trajectory toward pami.goal. It never commands the ControlBoard.
// pami must stay alive. Returns false if the task can't be created.
bool startPathfinding(Pami& pami);
