#include "logic/Role.hpp"

#include <algorithm>
#include <cmath>

constexpr float EXIT_MM = 220; // the stable is 200 mm deep
constexpr float EXIT_TOLERANCE_MM = 30;
// To the closest side of a robot. Closer, the pathfinding may not find a way to the spot
constexpr float SPOT_CLEARANCE_MM = 170;
// Another spot must be this much freer: else the lidar noise would make it go back and forth between two
constexpr float MIN_GAIN_MM = 100;

Goal Role::run(Phase phase, const RobotState& state) {
    switch (phase) {
        case Phase::Waiting:
            waiting(state);
            break;
        case Phase::Stable:
            stable(state);
            break;
        case Phase::Attack:
            attack(state);
            break;
        case Phase::Finished:
            finished(state);
            return {};
    }
    Goal out = goal;
    if (phase == Phase::Waiting) {
        out.pose.reset();
    }
    return out;
}

void Role::reset() {
    goal = {};
    hasLeft = false;
    spotOffset = 0;
}

bool Role::leaveStable(const RobotState& state) {
    if (hasLeft) {
        return true;
    }
    goal.pose = state.start;
    goal.pose->y -= std::copysign(EXIT_MM + EXIT_TOLERANCE_MM, state.start.y);
    if (state.pose) {
        float driven = std::fabs(state.start.y) - std::fabs(state.pose->y);
        hasLeft = driven > EXIT_MM;
    }
    // The outer PAMIs start so close to the border that the pathfinding finds no way out
    goal.isDirect = !hasLeft;
    return hasLeft;
}

static Pose shiftAlongTheta(const Pose& pose, float distance) {
    return {pose.x + distance * std::cos(pose.theta), pose.y + distance * std::sin(pose.theta), pose.theta};
}

static float clearanceAt(const Pose& spot, const std::vector<Robot>& robots) {
    float clearance = INFINITY;
    for (const Robot& robot : robots) {
        float distance = std::hypot(robot.center.x - spot.x, robot.center.y - spot.y);
        clearance = std::min(clearance, distance - robot.length / 2);
    }
    return clearance;
}

Pose Role::freeSpot(const RobotState& state, float sideStepMm) {
    float clearance = clearanceAt(shiftAlongTheta(state.post, spotOffset), state.robots);
    if (clearance < SPOT_CLEARANCE_MM) {
        float toBeat = clearance + MIN_GAIN_MM;
        for (float offset : {0.0f, sideStepMm, -sideStepMm}) {
            float newClearance = clearanceAt(shiftAlongTheta(state.post, offset), state.robots);
            if (newClearance > toBeat) {
                toBeat = newClearance;
                spotOffset = offset;
            }
        }
    }
    return shiftAlongTheta(state.post, spotOffset);
}
