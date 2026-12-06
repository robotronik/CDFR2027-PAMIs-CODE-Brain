#pragma once

#include "pami/Pami.hpp"

// Starts the mast task on core 0: sends pami.pose to the vision mast over Wi-Fi, writes the allies,
// pami.table.opponents.fromMast and the game objects. pami must stay alive. Returns false if the task can't be created.
bool startMast(Pami& pami);
