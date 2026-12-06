#pragma once

#include "pami/Pami.hpp"

// No IDF includes: the host tests can build this

// A trajectory from pose to goal, table frame
trajectory_t planPath(const pose_t& pose, const pose_t& goal);
