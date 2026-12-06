#pragma once

#include "pami/Pami.hpp"

// Starts the LIDAR task on core 1: writes pami.table.opponents.fromLidar, in the table frame.
// pami must stay alive. Returns false if the task can't be created.
bool startLidar(Pami& pami);
