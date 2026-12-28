#pragma once

#include "pami/Pami.hpp"

// No IDF includes: the host tests build this

// The points to drive through, table frame. The last one is goal; empty if there is no path.
// It avoids the robots and the stones. Without any stone, it avoids the piles of the start of the match.
std::vector<Pose> planPath(const Pose& pose, const Pose& goal, const std::vector<Stone>& stones,
                           const std::vector<Square>& robots);
