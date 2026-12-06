#include "logic/match.hpp"

phase_t matchPhase(bool started, int64_t elapsedMs) {
    if (!started) {
        return PHASE_WAITING;
    }
    if (elapsedMs < ATTACK_START_MS) {
        return PHASE_STABLE;
    }
    if (elapsedMs < STOP_MS) {
        return PHASE_ATTACK;
    }
    return PHASE_FINISHED;
}

bool mustStop(const pose_t& pose, const pose_t& target, const std::vector<point_t>& opponents, float stopDistanceMm) {
    float moveX = target.x - pose.x;
    float moveY = target.y - pose.y;
    for (const point_t& opponent : opponents) {
        float dx = opponent.x - pose.x;
        float dy = opponent.y - pose.y;
        bool close = dx * dx + dy * dy < stopDistanceMm * stopDistanceMm;
        bool ahead = dx * moveX + dy * moveY > 0; // a zero move is never ahead
        if (close && ahead) {
            return true;
        }
    }
    return false;
}
