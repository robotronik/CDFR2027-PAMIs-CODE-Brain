#include "logic/drive.hpp"

bool samePose(const pose_t& a, const pose_t& b) {
    return a.x == b.x && a.y == b.y && a.theta == b.theta;
}

move_t driveTo(Pami& pami, const pose_t& goal) {
    pami.goal.set(goal);
    trajectory_t trajectory;
    if (!pami.trajectory.get(&trajectory, MAX_AGE) || !samePose(trajectory.goal, goal) || trajectory.points.empty()) {
        return STOP;
    }
    return {false, trajectory.points.front()};
}
