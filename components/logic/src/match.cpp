#include "logic/match.hpp"

#include <algorithm>
#include <cmath>

Phase matchPhase(bool hasStarted, int64_t elapsedMs) {
    if (!hasStarted) {
        return Phase::Waiting;
    }
    if (elapsedMs < ATTACK_START_MS) {
        return Phase::Stable;
    }
    if (elapsedMs < STOP_MS) {
        return Phase::Attack;
    }
    return Phase::Finished;
}

const char* phaseName(Phase phase) {
    switch (phase) {
        case Phase::Waiting:
            return "waiting";
        case Phase::Stable:
            return "stable";
        case Phase::Attack:
            return "attack";
        case Phase::Finished:
            return "finished";
    }
    return "?";
}

bool mustStop(const Pose& pose, const Pose& target, const std::vector<Square>& obstacles, float stopDistanceMm) {
    float moveX = target.x - pose.x;
    float moveY = target.y - pose.y;
    for (const Square& obstacle : obstacles) {
        float dx = obstacle.center.x - pose.x;
        float dy = obstacle.center.y - pose.y;
        bool isClose = std::hypot(dx, dy) - obstacle.length / 2 < stopDistanceMm;
        bool isAhead = dx * moveX + dy * moveY > 0; // a zero move is never ahead
        if (isClose && isAhead) {
            return true;
        }
    }
    return false;
}

bool isLaneBlocked(const Pose& pose, const Pose& target, const std::vector<Square>& obstacles, float stopDistanceMm) {
    float moveX = target.x - pose.x;
    float moveY = target.y - pose.y;
    std::vector<Square> inLane;
    for (const Square& obstacle : obstacles) {
        float dx = obstacle.center.x - pose.x;
        float dy = obstacle.center.y - pose.y;
        float aside = std::fabs(dx * moveY - dy * moveX) / std::hypot(moveX, moveY);
        if (aside - obstacle.length / 2 < LANE_HALF_WIDTH_MM) {
            inLane.push_back(obstacle);
        }
    }
    // What is past the target isn't in the way
    float reach = std::hypot(moveX, moveY) + LANE_HALF_WIDTH_MM;
    return mustStop(pose, target, inLane, std::min(stopDistanceMm, reach));
}
