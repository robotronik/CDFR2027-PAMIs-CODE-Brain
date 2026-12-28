#pragma once

#include <optional>
#include <stdint.h>

#include <vector>

#include "logic/match.hpp"
#include "pami/Pami.hpp"

constexpr int SERVO_COUNT = 4; // ControlLink::setServo takes id < 4

struct RobotState {
        std::optional<Pose> pose;                   // empty if stale
        std::optional<uint8_t> servos[SERVO_COUNT]; // last angle sent
        // From PAMI_CONFIGS, for our team
        Pose start;
        Pose post;
        std::vector<Square> robots;        // all the others
        std::vector<Square> opposingPamis; // empty without the mast
};

struct Goal {
        std::optional<Pose> pose;                   // empty: stay still
        std::optional<uint8_t> servos[SERVO_COUNT]; // empty: leave the servo alone
        std::optional<Point> attacked;              // the PAMI there is no longer avoided
        bool isDirect = false; // without the pathfinding: only the emergency stop watches
};

class Role {
    public:
        virtual ~Role() = default;
        // Rules: no move before the start, no command once finished
        Goal run(Phase phase, const RobotState& state);

    protected:
        virtual void waiting(const RobotState& state) {}
        virtual void stable(const RobotState& state) = 0;
        virtual void attack(const RobotState& state) = 0;
        virtual void finished(const RobotState& state) {}

        // True once out. Straight ahead first: in the stable, the neighbour is 1 cm away
        bool leaveStable(const RobotState& state);
        // The post, or stepMm beside it along its theta if a robot is there
        Pose freeSpot(const RobotState& state, float stepMm);

        Goal goal; // kept across cycles

    private:
        bool hasLeft = false;
        float spotOffset = 0; // mm from the post
};
