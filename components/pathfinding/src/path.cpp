#include "pathfinding/path.hpp"

// TODO: algorithm
// shortcut: a straight line that ignores the obstacles, to wire the chain; replace it once the algorithm is chosen
Trajectory planPath(const Pose& pose, const Pose& goal) {
    return {goal, {goal}};
}
