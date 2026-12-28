#pragma once

#include "logic/Role.hpp"
#include "logic/match.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

// A point-like PAMI that drives straight to the goal its role gives, cycle by cycle

constexpr float PI = 3.14159265f;
constexpr float PAMI_RADIUS = 70;        // mm, ours
constexpr float SMALLEST_OPPONENT = 150; // mm, diameters
constexpr float BIGGEST_OPPONENT = 222;
constexpr float NOISE = 30; // mm

constexpr int CYCLE_MS = 20;
constexpr int CYCLES_PER_ROTATION = 5; // the lidar gives new positions every 100 ms
constexpr int CYCLES_PER_SECOND = 50;
constexpr int ATTACK_CYCLES = (STOP_MS - ATTACK_START_MS) / CYCLE_MS;
constexpr float STEP = 10; // mm per cycle: 0.5 m/s

constexpr Team TEAMS[] = {Team::Blue, Team::Yellow};

// Two PAMIs in a 300 mm stable: 10 mm between them, 5 mm to the borders
constexpr float NEIGHBOUR_OFFSET = 150;

// The moats of the opposing castle, for blue
static const Pose OPPOSING_MOATS[] = {{-571, -679, PI / 4}, {0, -450, 0}, {571, -679, -PI / 4}};

// Scenes are written for blue
inline Pose poseFor(Team team, const Pose& blue) {
    return team == Team::Blue ? blue : Pose{blue.x, -blue.y, -blue.theta};
}

inline Point pointFor(Team team, const Point& blue) {
    return team == Team::Blue ? blue : Point{blue.x, -blue.y};
}

// Between our body and the robot's, negative if they touch
inline float gap(const Pose& ours, const Square& robot) {
    float distance = std::hypot(robot.center.x - ours.x, robot.center.y - ours.y);
    return distance - robot.length / 2 - PAMI_RADIUS;
}

inline float distanceBetween(const Pose& a, const Pose& b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

inline Square noisy(const Square& robot) {
    static std::mt19937 generator(2027);
    std::uniform_real_distribution<float> angles(-PI, PI);
    std::uniform_real_distribution<float> errors(0, NOISE);
    float angle = angles(generator);
    float error = errors(generator);
    return {{{robot.center.x + error * std::cos(angle), robot.center.y + error * std::sin(angle)}}, robot.length};
}

inline Pose stepTowards(const Pose& pose, const Pose& goal) {
    float distance = distanceBetween(pose, goal);
    if (distance <= STEP) {
        return goal;
    }
    float ratio = STEP / distance;
    return {pose.x + (goal.x - pose.x) * ratio, pose.y + (goal.y - pose.y) * ratio, goal.theta};
}

struct Scene {
        Role& role;
        RobotState state;

        Scene(Role& role, const Pose& start, const Pose& post) : role(role) {
            state.start = start;
            state.pose = start;
            state.post = post;
        }

        void seeOpponents(const std::vector<Square>& opponents) {
            state.robots = opponents;
            state.opposingPamis = opponents;
        }

        Goal runCycle(Phase phase = Phase::Attack) {
            Goal goal = role.run(phase, state);
            if (goal.pose && state.pose) {
                state.pose = stepTowards(*state.pose, *goal.pose);
            }
            return goal;
        }

        Goal runCycles(int cycles) {
            Goal goal;
            for (int i = 0; i < cycles; i++) {
                goal = runCycle();
            }
            return goal;
        }
};
