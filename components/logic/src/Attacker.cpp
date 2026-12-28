#include "logic/Attacker.hpp"

// Past the end of the moat, a PAMI still covers 40 mm of it and leaves room for another in the middle
static constexpr float SPOT_STEP_MM = 230;

void Attacker::stable(const RobotState& state) {
}

void Attacker::attack(const RobotState& state) {
    if (leaveStable(state)) {
        goal.pose = freeSpot(state, SPOT_STEP_MM);
    }
}
