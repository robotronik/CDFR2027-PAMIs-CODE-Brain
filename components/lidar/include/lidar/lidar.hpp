#pragma once

#include "pami/Pami.hpp"

// Starts the task that writes pami.table.opponents.fromLidar.
// pami must stay alive. Returns false if the task can't be created.
bool startLidar(Pami& pami);
