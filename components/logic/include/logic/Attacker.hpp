#pragma once

#include "logic/Role.hpp"

class Attacker : public Role {
    protected:
        void stable(const RobotState& state) override;
        void attack(const RobotState& state) override;
};
