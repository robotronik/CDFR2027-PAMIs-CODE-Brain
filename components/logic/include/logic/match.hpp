#pragma once

#include <stdint.h>

#include <vector>

#include "pami/Pami.hpp"

// No IDF includes: the host tests build this

enum phase_t {
    PHASE_WAITING,  // before the start: nothing moves
    PHASE_STABLE,   // 0 to 85 s: stay in the stable (écurie)
    PHASE_ATTACK,   // 85 to 99 s: leave, move, actuators
    PHASE_FINISHED, // 99 s and after: stop sent, no other command
};

// 2027 rules, from the start signal
constexpr int64_t ATTACK_START_MS = 85000;
// The hard stop at 100 s is a hardware timer; this is its software backup
constexpr int64_t STOP_MS = 99000;

// elapsedMs: time since the start signal, ignored while !started
phase_t matchPhase(bool started, int64_t elapsedMs);

// True if an opponent is within stopDistanceMm of pose and ahead of the move from pose to target
bool mustStop(const pose_t& pose, const pose_t& target, const std::vector<point_t>& opponents, float stopDistanceMm);
