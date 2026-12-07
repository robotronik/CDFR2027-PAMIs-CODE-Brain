#include "logic/drive.hpp"

bool samePose(const Pose& a, const Pose& b) {
    return a.x == b.x && a.y == b.y && a.theta == b.theta;
}

Move driveTo(Pami& pami, const Pose& goal) {
    pami.goal.set(goal);
    Trajectory trajectory;
    if (!pami.trajectory.get(&trajectory, MAX_AGE) || !samePose(trajectory.goal, goal) || trajectory.points.empty()) {
        return STOP;
    }
    return {false, trajectory.points.front()};
}
