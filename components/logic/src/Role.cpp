#include "logic/Role.hpp"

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
