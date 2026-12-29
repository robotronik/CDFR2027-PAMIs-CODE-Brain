#pragma once

#include "logic/Role.hpp"

// Goes to its moat and stays in it, on a spot where no robot is
class Attacker : public Role {
    protected:
        void stable(const RobotState& state) override;
        void attack(const RobotState& state) override;
};
