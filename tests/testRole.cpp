#include "logic/Role.hpp"

#include <gtest/gtest.h>

struct Restless : Role {
        void waiting(const RobotState&) override { setGoal(); }
        void stable(const RobotState&) override { setGoal(); }
        void attack(const RobotState&) override { setGoal(); }
        void finished(const RobotState&) override { setGoal(); }
        void setGoal() {
            goal.pose = Pose{1000, 0, 0};
            goal.servos[0] = 90;
            goal.attackedPami = Point{0, 0};
        }
};

TEST(Role, PassesTheGoalDuringTheMatch) {
    Restless role;
    Goal goal = role.run(Phase::Attack, {});
    EXPECT_TRUE(goal.pose.has_value());
    EXPECT_EQ(goal.servos[0], 90);
}

TEST(Role, NoMoveBeforeTheStart) {
    Restless role;
    Goal goal = role.run(Phase::Waiting, {});
    EXPECT_FALSE(goal.pose.has_value());
    EXPECT_EQ(goal.servos[0], 90);
}

TEST(Role, NoCommandOnceFinished) {
    Restless role;
    Goal goal = role.run(Phase::Finished, {});
    EXPECT_FALSE(goal.pose.has_value());
    EXPECT_FALSE(goal.servos[0].has_value());
    EXPECT_FALSE(goal.attackedPami.has_value());
}
