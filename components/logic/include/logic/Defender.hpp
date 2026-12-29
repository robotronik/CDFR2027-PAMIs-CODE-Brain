#pragma once

#include "logic/Role.hpp"

// Waits at its post, then goes and holds its arm against an opposing PAMI that comes near it
class Defender : public Role {
    protected:
        void waiting(const RobotState& state) override;
        void stable(const RobotState& state) override;
        void attack(const RobotState& state) override;

    private:
        int lostCycles = 0; // since it last saw the PAMI it attacks
};
