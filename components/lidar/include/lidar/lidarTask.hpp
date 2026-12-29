#pragma once

#include "lidar/lidar.hpp"
#include "pami/Pami.hpp"

// Starts the task that scans and writes pami.table.currentLidarObstacles and pami.table.opponents.pamis.
// pami must stay alive. Returns false if the task can't be created.
bool startLidar(Pami& pami, const LidarPins& pins);
