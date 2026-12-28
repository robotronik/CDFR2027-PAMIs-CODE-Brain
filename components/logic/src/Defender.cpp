#include "logic/Defender.hpp"

#include <cmath>

static constexpr int ARM_SERVO = 0; // connector SERVO_1
// TODO: measure the angles. Empty: the servo isn't powered
static constexpr std::optional<uint8_t> ARM_FOLDED;
static constexpr std::optional<uint8_t> ARM_DEPLOYED;
// TODO: a bit less than what the arm reaches past the body. The rules only let the arm touch
static constexpr float BODY_GAP_MM = 50;
static constexpr float ROBOT_RADIUS_MM = 70;

// From the post, that is 710 mm from the middle of our two side moats
static constexpr float GUARD_RADIUS_MM = 800;

// Beside a main robot parked on the post
static constexpr float SPOT_STEP_MM = 450;
static constexpr int LOST_CYCLES = 50; // 1 s: the lidar can lose it for a moment

static inline float distanceTo(const Pose& pose, const Square& object) {
    return std::hypot(object.center.x - pose.x, object.center.y - pose.y);
}

// The closest one among those near the post, nullptr if there is none.
// In the other half, it would get in the way of our attackers
static const Square* findPrey(const Pose& pose, const RobotState& state) {
    const Square* prey = nullptr;
    for (const Square& pami : state.opposingPamis) {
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
    const Square* prey = state.pose ? findPrey(*state.pose, state) : nullptr;
    if (prey == nullptr) {
        lostCycles++;
        if (!goal.attacked || lostCycles > LOST_CYCLES) {
            goal.pose = freeSpot(state, SPOT_STEP_MM);
            goal.attacked.reset();
            goal.servos[ARM_SERVO] = ARM_FOLDED;
        }
        return;
    }
    lostCycles = 0;

    // TODO: turn by the arm's angle on the body, 0 is the front
    float direction = std::atan2(prey->center.y - state.pose->y, prey->center.x - state.pose->x);
    float distance = prey->length / 2 + BODY_GAP_MM + ROBOT_RADIUS_MM;
    goal.pose = {prey->center.x - distance * std::cos(direction), prey->center.y - distance * std::sin(direction),
                 direction};
    goal.attacked = prey->center;
    goal.servos[ARM_SERVO] = ARM_DEPLOYED;
}
