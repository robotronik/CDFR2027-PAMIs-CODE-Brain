#pragma once

#include "pami/Pami.hpp"

// Starts the task that sends the pose to the vision mast and writes what it sees to pami.table.
// pami must stay alive. Returns false if the task can't be created.
bool startMastLink(Pami& pami);
