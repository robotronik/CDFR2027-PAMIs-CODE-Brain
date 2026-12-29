#pragma once

#include "pami/Pami.hpp"

// No IDF includes: the host tests build this

// The points to drive through, table frame. The last one is goal, or the closest we can get to it. Empty if we can't move.
// It avoids the robots and the stones. Until the mast gives the stones, it avoids the piles of the start of the match.
std::vector<Pose> planPath(const Pose& pose, const Pose& goal, const std::vector<Stone>& stones,
                           const std::vector<Square>& robots);
