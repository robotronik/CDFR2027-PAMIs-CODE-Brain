#include "logic/Defender.hpp"

#include <cmath>

static constexpr int ARM_SERVO = 0; // connector SERVO_1
// TODO: measure the angles. Empty: the servo isn't powered
static constexpr std::optional<uint8_t> ARM_FOLDED;
static constexpr std::optional<uint8_t> ARM_DEPLOYED;
// TODO: a bit less than what the arm reaches past the body. The rules only let the arm touch
static constexpr float BODY_GAP_MM = 50;

// Reaches the middle of our two side moats, 710 mm from the post
static constexpr float GUARD_RADIUS_MM = 800;

// How far beside its post it waits when a robot is parked there. Enough for a main robot
static constexpr float SIDE_STEP_MM = 450;
static constexpr int LOST_CYCLES = 50; // 1 s: the lidar can lose it for a moment

static inline float distanceTo(const Pose& pose, const Robot& object) {
    return std::hypot(object.center.x - pose.x, object.center.y - pose.y);
}

// The closest one among those near the post, nullptr if there is none.
// In the other half, it would get in the way of our attackers
static const Robot* findPrey(const Pose& pose, const RobotState& state) {
    const Robot* prey = nullptr;
    for (const Robot& pami : state.opposingPamis) {
        bool isInOurHalf = pami.center.y * state.post.y > 0;
        if (!isInOurHalf || distanceTo(state.post, pami) > GUARD_RADIUS_MM) {
            continue;
        }
        if (prey == nullptr || distanceTo(pose, pami) < distanceTo(pose, *prey)) {
            prey = &pami;
        }
    }
    return prey;
}

void Defender::waiting(const RobotState& state) {
    goal.servos[ARM_SERVO] = ARM_FOLDED;
}

void Defender::stable(const RobotState& state) {
}

void Defender::attack(const RobotState& state) {
    if (!leaveStable(state)) {
        return;
    }
    const Robot* prey = state.pose ? findPrey(*state.pose, state) : nullptr;
    if (prey == nullptr) {
        lostCycles++;
        if (!goal.attackedPami || lostCycles > LOST_CYCLES) {
            goal.pose = freeSpot(state, SIDE_STEP_MM);
            goal.attackedPami.reset();
            goal.servos[ARM_SERVO] = ARM_FOLDED;
        }
        return;
    }
    lostCycles = 0;

    // TODO: turn by the arm's angle on the body, 0 is the front
    float direction = std::atan2(prey->center.y - state.pose->y, prey->center.x - state.pose->x);
    float distance = prey->length / 2 + BODY_GAP_MM + OWN_RADIUS;
    goal.pose = {prey->center.x - distance * std::cos(direction), prey->center.y - distance * std::sin(direction),
                 direction};
    goal.attackedPami = prey->center;
    goal.servos[ARM_SERVO] = ARM_DEPLOYED;
}
