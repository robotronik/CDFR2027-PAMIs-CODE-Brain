#pragma once

#include "control_link/ControlLink.hpp"

// Starts the one-shot OTA task: validates a trial image, then (if Wi-Fi is configured) updates the Brain and the
// Control and reports to the server. Wi-Fi is started by the caller (wifiStart) and left on.
// Keep link alive: the task uses it. Returns false if the task can't be created.
bool startOta(ControlLink& link);
