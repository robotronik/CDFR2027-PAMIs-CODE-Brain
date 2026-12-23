#include "pathfinding/path.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

static float distance(const Pose& a, const Pose& b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

static void expectPose(const Pose& pose, const Pose& expected) {
    EXPECT_FLOAT_EQ(pose.x, expected.x);
    EXPECT_FLOAT_EQ(pose.y, expected.y);
    EXPECT_FLOAT_EQ(pose.theta, expected.theta);
}

TEST(Path, straightLineIsOnlyTheGoal) {
    Pose goal = {-490, 1013, 1.5f};
    Trajectory trajectory = planPath({-490, -990, 0}, goal);
    expectPose(trajectory.goal, goal);
    ASSERT_EQ(trajectory.points.size(), 1u);
    expectPose(trajectory.points[0], goal);
}

TEST(Path, goalInTheSameTile) {
    Trajectory trajectory = planPath({1, 1, 0}, {15, 15, 1});
    ASSERT_EQ(trajectory.points.size(), 1u);
    expectPose(trajectory.points[0], {15, 15, 1});
}

TEST(Path, offTableHasNoPath) {
    EXPECT_TRUE(planPath({0, 0, 0}, {1000, 0, 0}).points.empty());
    EXPECT_TRUE(planPath({0, 0, 0}, {0, -1501, 0}).points.empty());
    EXPECT_TRUE(planPath({-1001, 0, 0}, {0, 0, 0}).points.empty());
}

// Like the robot: drive to the first point, and plan again every period
TEST(Path, reachesTheGoalWhileReplanning) {
    static constexpr float STEP_MM = 30;
    static constexpr int MAX_STEPS = 300;
    Pose pose = {-903, -1404, 0};
    Pose goal = {707, 1311, 2};
    float maxTravel = 1.1f * distance(pose, goal); // 8 directions cost up to 8% more than a straight line
    float travel = 0;
    for (int i = 0; i < MAX_STEPS && distance(pose, goal) > 0.1f; i++) {
        Trajectory trajectory = planPath(pose, goal);
        ASSERT_FALSE(trajectory.points.empty());
        Pose target = trajectory.points.front();
        float left = distance(pose, target);
        ASSERT_GT(left, 0);
        float ratio = std::min(1.0f, STEP_MM / left);
        pose.x += ratio * (target.x - pose.x);
        pose.y += ratio * (target.y - pose.y);
        travel += ratio * left;
    }
    EXPECT_LE(distance(pose, goal), 0.1f);
    EXPECT_LE(travel, maxTravel);
}
