#pragma once

#include "lidar/lidar.hpp"
#include "pami/Pami.hpp"

// Starts the lidar scan, then the task that writes pami.table.obstacles and pami.table.opponents.pamis.
// pami must stay alive. Returns false if the lidar doesn't answer or the task can't be created.
bool startLidar(Pami& pami, const LidarPins& pins);
