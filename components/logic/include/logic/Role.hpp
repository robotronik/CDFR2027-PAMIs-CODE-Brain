#pragma once

#include <optional>
#include <stdint.h>

#include "logic/match.hpp"
#include "pami/Pami.hpp"

// No IDF includes: the host tests build this

constexpr int SERVO_COUNT = 4; // ControlLink::setServo takes id < 4

// What the phases read
struct RobotState {
        std::optional<Pose> pose;                   // empty if stale
        std::optional<uint8_t> servos[SERVO_COUNT]; // last angle sent, empty until then
};

// What the phases write; it holds until a phase changes it
struct Goal {
        std::optional<Pose> pose;                   // empty: stay still
        std::optional<uint8_t> servos[SERVO_COUNT]; // empty: leave the servo alone
};

// One subclass per role, one method per match phase. Must outlive the logic task, so keep it static.
class Role {
    public:
        virtual ~Role() = default;
        // Whatever the phases write: no move before the start, no command at all once finished
        Goal run(Phase phase, const RobotState& state);

    protected:
        virtual void waiting(const RobotState& state) {}
        virtual void stable(const RobotState& state) = 0;
        virtual void attack(const RobotState& state) = 0;
        virtual void finished(const RobotState& state) {}

        Goal goal;
};
