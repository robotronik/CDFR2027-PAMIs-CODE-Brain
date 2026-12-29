#pragma once

#include <optional>
#include <stdint.h>

#include <vector>

#include "logic/match.hpp"
#include "pami/Pami.hpp"

constexpr int SERVO_COUNT = 4; // sendServo takes id < 4

struct RobotState {
        std::optional<Pose> pose; // empty if stale
        // From PAMI_CONFIGS, for our team
        Pose start;
        Pose post;
        std::vector<Robot> robots;        // all the others
        std::vector<Robot> opposingPamis; // empty without the mast
};

struct Goal {
        std::optional<Pose> pose;                   // empty: stay still
        std::optional<uint8_t> servos[SERVO_COUNT]; // empty: leave the servo alone
        std::optional<Point> attackedPami;              // the PAMI there is no longer avoided
        bool isDirect = false; // without the pathfinding: only the emergency stop watches, and it ignores the stones the mast sees
};

class Role {
    public:
        virtual ~Role() = default;
        // Rules: no move before the start, no command once finished
        Goal run(Phase phase, const RobotState& state);
        // Before a new match
        void reset();

    protected:
        virtual void waiting(const RobotState& state) {}
        virtual void stable(const RobotState& state) = 0;
        virtual void attack(const RobotState& state) = 0;
        virtual void finished(const RobotState& state) {}

        // Sets the goal straight ahead, the neighbour is 1 cm away. True once out
        bool leaveStable(const RobotState& state);
        // The post, or sideStepMm beside it along its theta if a robot is there
        Pose freeSpot(const RobotState& state, float sideStepMm);

        Goal goal; // kept across cycles

    private:
        bool hasLeft = false;
        float spotOffset = 0; // mm from the post
};
