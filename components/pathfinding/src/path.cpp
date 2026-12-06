#include "pathfinding/path.hpp"

// shortcut: a straight line that ignores the obstacles, to wire the chain; replace it once the algorithm is chosen
trajectory_t planPath(const pose_t& pose, const pose_t& goal) {
    return {goal, {goal}};
}
