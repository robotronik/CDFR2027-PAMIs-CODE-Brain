#pragma once

#include <optional>
#include <stdint.h>

#include "logic/match.hpp"
#include "pami/Pami.hpp"

constexpr int SERVO_COUNT = 4; // ControlLink::setServo takes id < 4

struct RobotState {
        std::optional<Pose> pose;                   // empty if stale
        std::optional<uint8_t> servos[SERVO_COUNT]; // last angle sent
};

struct Goal {
        std::optional<Pose> pose;                   // empty: stay still
        std::optional<uint8_t> servos[SERVO_COUNT]; // empty: leave the servo alone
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

        Goal goal; // kept across cycles
};
