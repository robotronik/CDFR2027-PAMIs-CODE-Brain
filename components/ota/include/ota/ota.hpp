#pragma once

#include "control_link/ControlLink.hpp"

// Starts the one-shot boot task: validates a trial image, updates the Brain and the Control, reports to the server.
// link must stay alive. Returns false if the task can't be created.
bool startOta(ControlLink& link);
// True once the boot task has ended (updated, skipped or failed). The match must not start before:
// a Control push holds the SPI bus.
bool otaFinished();
