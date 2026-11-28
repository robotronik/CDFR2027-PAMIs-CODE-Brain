#pragma once

#include "control_link/ControlLink.hpp"

// Starts the one-shot OTA task: validates a trial image, then (if a Wi-Fi SSID is configured) updates the Brain,
// reports to the server and turns Wi-Fi off. Keep link alive: the task uses it. Returns false if the task can't be created.
bool startOta(ControlLink& link);
