#include "logic/Role.hpp"

#include <algorithm>
#include <cmath>

static constexpr float EXIT_MM = 250; // the stable is 200 mm deep
static constexpr float EXIT_TOLERANCE_MM = 30;
// To the closest side of a robot. Closer, the pathfinding may not find a way to the spot
static constexpr float SPOT_CLEARANCE_MM = 170;
// Another spot must be this much freer: else the lidar noise would make it go back and forth between two
static constexpr float MIN_GAIN_MM = 100;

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

bool Role::leaveStable(const RobotState& state) {
    if (hasLeft) {
        return true;
    }
    goal.pose = state.start;
    goal.pose->y -= std::copysign(EXIT_MM, state.start.y);
    if (state.pose) {
        float driven = std::fabs(state.start.y) - std::fabs(state.pose->y);
        hasLeft = driven > EXIT_MM - EXIT_TOLERANCE_MM;
    }
    // The outer PAMIs start so close to the border that the pathfinding finds no way out
    goal.isDirect = !hasLeft;
    return hasLeft;
}

static Pose spotAt(const Pose& post, float offset) {
    return {post.x + offset * std::cos(post.theta), post.y + offset * std::sin(post.theta), post.theta};
}

static float clearanceAt(const Pose& spot, const std::vector<Square>& robots) {
    float clearance = INFINITY;
    for (const Square& robot : robots) {
        float distance = std::hypot(robot.center.x - spot.x, robot.center.y - spot.y);
        clearance = std::min(clearance, distance - robot.length / 2);
    }
    return clearance;
}

Pose Role::freeSpot(const RobotState& state, float stepMm) {
    float clearance = clearanceAt(spotAt(state.post, spotOffset), state.robots);
    if (clearance < SPOT_CLEARANCE_MM) {
        float toBeat = clearance + MIN_GAIN_MM;
        for (float offset : {0.0f, stepMm, -stepMm}) {
            float newClearance = clearanceAt(spotAt(state.post, offset), state.robots);
            if (newClearance > toBeat) {
                toBeat = newClearance;
                spotOffset = offset;
            }
        }
    }
    return spotAt(state.post, spotOffset);
}
