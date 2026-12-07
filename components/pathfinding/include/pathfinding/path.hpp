#pragma once

#include "pami/Pami.hpp"

// No IDF includes: the host tests can build this

// A trajectory from pose to goal, table frame
Trajectory planPath(const Pose& pose, const Pose& goal);
