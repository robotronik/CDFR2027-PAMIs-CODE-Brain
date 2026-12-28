#pragma once

#include "logic/Role.hpp"
#include "logic/identity.hpp"
#include "pami/Pami.hpp"

// The only task that commands the ControlBoard. role and config must outlive it, so keep them static
bool startLogic(Pami& pami, Role& role, const PamiConfig& config);
