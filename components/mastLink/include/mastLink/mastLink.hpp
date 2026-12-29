#pragma once

#include "pami/Pami.hpp"

// Starts the task that sends the pose to the vision mast and writes what it answers to pami: team, start time and
// table. pami must stay alive. Returns false if the task can't be created.
bool startMastLink(Pami& pami, int pamiId);
