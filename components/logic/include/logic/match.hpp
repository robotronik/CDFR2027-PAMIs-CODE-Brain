#pragma once

#include <stdint.h>

#include <vector>

#include "pami/Pami.hpp"

// No IDF includes: the host tests build this

enum class Phase {
    Waiting,  // before the start: no driving, servos allowed
    Stable,   // 0 to 85 s: stay in the stable
    Attack,   // 85 to 99 s: leave, move, actuators
    Finished, // 99 s and after: stop sent, no other command
};

// 2027 rules, from the start signal
constexpr int64_t ATTACK_START_MS = 85000;
// The hard stop at 100 s is a hardware timer; this is its software backup
constexpr int64_t STOP_MS = 99000;

// To the closest side. shortcut: placeholder distance, tune it on the table (open question)
constexpr float STOP_DISTANCE_MM = 300;
// On each side of the move: our 70 mm radius and 30 mm of lidar error
constexpr float LANE_HALF_WIDTH_MM = 100;

// elapsedMs: time since the start signal, ignored while !hasStarted
Phase matchPhase(bool hasStarted, int64_t elapsedMs);

const char* phaseName(Phase phase);

// True if an obstacle's closest side is within stopDistanceMm of pose, ahead of the move from pose to target
bool mustStop(const Pose& pose, const Pose& target, const std::vector<Square>& obstacles, float stopDistanceMm);

// Same, but only for those the move would touch
bool isLaneBlocked(const Pose& pose, const Pose& target, const std::vector<Square>& obstacles, float stopDistanceMm);
