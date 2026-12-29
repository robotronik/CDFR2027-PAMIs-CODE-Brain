#include "logic/Attacker.hpp"
#include "scene.hpp"

#include <gtest/gtest.h>

constexpr float MOAT_LENGTH = 400;
constexpr float MOAT_WIDTH = 200;
constexpr float HOP = 100; // mm: more than what following the noise explains

// For blue
static const Pose MOAT = OPPOSING_MOATS[1];
static const Pose START = {775, 1400, -PI / 2};
static const Pose OTHER_START = {-925, 1400, -PI / 2};

// 0 inside the moat
static float distanceToMoat(const Pose& pose, const Pose& moat) {
    float dx = pose.x - moat.x;
    float dy = pose.y - moat.y;
    float along = dx * std::cos(moat.theta) + dy * std::sin(moat.theta);
    float across = dy * std::cos(moat.theta) - dx * std::sin(moat.theta);
    float outAlong = std::max(std::fabs(along) - MOAT_LENGTH / 2, 0.0f);
    float outAcross = std::max(std::fabs(across) - MOAT_WIDTH / 2, 0.0f);
    return std::hypot(outAlong, outAcross);
}

static inline bool scores(const Pose& pose, const Pose& moat) {
    return distanceToMoat(pose, moat) < PAMI_RADIUS;
}

static inline Robot robotOnMoat(const Pose& moat, float along, float length) {
    return {{{moat.x + along * std::cos(moat.theta), moat.y + along * std::sin(moat.theta)}}, length};
}

// Shows the robots with noise for 10 s, gone during the last goneCycles of each second
static int countHops(Scene& scene, const std::vector<Robot>& robots, int goneCycles) {
    int hops = 0;
    Pose last = *scene.runCycle().pose;
    for (int cycle = 0; cycle < 10 * CYCLES_PER_SECOND; cycle++) {
        if (cycle % CYCLES_PER_ROTATION == 0) {
            std::vector<Robot> seen;
            for (const Robot& robot : robots) {
                seen.push_back(noisy(robot));
            }
            scene.seeOpponents(seen);
        }
        if (cycle % CYCLES_PER_SECOND >= CYCLES_PER_SECOND - goneCycles) {
            scene.seeOpponents({});
        }
        Goal goal = scene.runCycle();
        if (!goal.pose) {
            ADD_FAILURE() << "no goal at cycle " << cycle;
            return hops;
        }
        if (distanceBetween(*goal.pose, last) > HOP) {
            hops++;
        }
        last = *goal.pose;
    }
    return hops;
}

// Straight and without the pathfinding until it is out, both over after that
TEST(Attacker, LeavesTheStableStraight) {
    Attacker attacker;
    Scene scene(attacker, START, MOAT);
    for (float driven : {0.0f, 150.0f}) {
        scene.state.pose->y = START.y - driven;
        Goal goal = attacker.run(Phase::Attack, scene.state);
        EXPECT_TRUE(goal.isDirect) << driven;
        EXPECT_FLOAT_EQ(goal.pose->x, START.x) << driven;
    }
    scene.state.pose->y = START.y - 240;
    Goal goal = attacker.run(Phase::Attack, scene.state);
    EXPECT_FALSE(goal.isDirect);
    EXPECT_FLOAT_EQ(goal.pose->x, MOAT.x);
}

TEST(Attacker, GoesStraightOutAgainAfterAReset) {
    Attacker attacker;
    Scene scene(attacker, START, MOAT);
    scene.runCycles(ATTACK_CYCLES);
    attacker.reset();
    scene.state.pose = START;
    EXPECT_FALSE(attacker.run(Phase::Stable, scene.state).pose.has_value());
    Goal goal = attacker.run(Phase::Attack, scene.state);
    EXPECT_TRUE(goal.isDirect);
    EXPECT_FLOAT_EQ(goal.pose->x, START.x);
}

TEST(Attacker, WholeAttackEndsOnEachMoat) {
    for (Team team : TEAMS) {
        for (const Pose& blueStart : {START, OTHER_START}) {
            for (const Pose& blueMoat : OPPOSING_MOATS) {
                Attacker attacker;
                Pose start = poseFor(team, blueStart);
                Pose moat = poseFor(team, blueMoat);
                Scene scene(attacker, start, moat);
                Pose left = {start.x - NEIGHBOUR_OFFSET, start.y, 0};
                Pose right = {start.x + NEIGHBOUR_OFFSET, start.y, 0};

                scene.runCycle(Phase::Waiting);
                for (int ms = 84000; matchPhase(true, ms) != Phase::Finished; ms += CYCLE_MS) {
                    scene.runCycle(matchPhase(true, ms));
                    // The neighbours may not have left
                    ASSERT_GE(distanceBetween(*scene.state.pose, left), 2 * PAMI_RADIUS);
                    ASSERT_GE(distanceBetween(*scene.state.pose, right), 2 * PAMI_RADIUS);
                }
                EXPECT_TRUE(scores(*scene.state.pose, moat));
            }
        }
    }
}

TEST(Attacker, TakesAnotherSpotOfTheMoatWhenOneIsTaken) {
    for (Team team : TEAMS) {
        for (const Pose& blueMoat : OPPOSING_MOATS) {
            for (float along : {-150.0f, 0.0f, 150.0f}) {
                for (float length : {SMALLEST_OPPONENT, BIGGEST_OPPONENT}) {
                    Attacker attacker;
                    Pose moat = poseFor(team, blueMoat);
                    Robot opponent = robotOnMoat(moat, along, length);
                    Scene scene(attacker, poseFor(team, START), moat);
                    scene.seeOpponents({opponent, {{{900, 0}}, PAMI_LENGTH}});
                    Goal goal = scene.runCycles(ATTACK_CYCLES);
                    ASSERT_TRUE(goal.pose.has_value());
                    EXPECT_TRUE(scores(*goal.pose, moat)) << "opponent at " << along << ", " << length << " mm";
                    EXPECT_GT(gap(*goal.pose, opponent), 0) << "opponent at " << along << ", " << length << " mm";
                }
            }
        }
    }
}

TEST(Attacker, MainRobotOnOneEndOfTheMoat) {
    Attacker attacker;
    Robot mainRobot = robotOnMoat(MOAT, 200, MAIN_ROBOT_LENGTH);
    Scene scene(attacker, START, MOAT);
    scene.state.robots = {mainRobot}; // not a PAMI
    Goal goal = scene.runCycles(ATTACK_CYCLES);
    ASSERT_TRUE(goal.pose.has_value());
    EXPECT_TRUE(scores(*goal.pose, MOAT));
    EXPECT_GT(gap(*goal.pose, mainRobot), 0);
}

// Post taken, then both ends taken and the post free: back to it. Then the freer side, not the last one
TEST(Attacker, PicksTheFreestSpot) {
    Attacker attacker;
    Scene scene(attacker, START, MOAT);
    scene.state.pose->y = 0; // already out
    auto spotWith = [&](const std::vector<float>& taken) {
        scene.state.robots.clear();
        for (float along : taken) {
            scene.state.robots.push_back(robotOnMoat(MOAT, along, PAMI_LENGTH));
        }
        return attacker.run(Phase::Attack, scene.state).pose->x;
    };
    EXPECT_FLOAT_EQ(spotWith({0}), MOAT.x + 230);
    EXPECT_FLOAT_EQ(spotWith({230, -230}), MOAT.x);
    EXPECT_FLOAT_EQ(spotWith({0, -500}), MOAT.x + 230); // -230 is free enough too, +230 more
}

TEST(Attacker, NoisyOpponentMakesItMoveOnlyOnce) {
    for (float along : {-150.0f, -80.0f, 0.0f, 80.0f, 150.0f}) {
        Attacker attacker;
        Robot opponent = robotOnMoat(MOAT, along, PAMI_LENGTH);
        Scene scene(attacker, START, MOAT);
        scene.runCycles(CYCLES_PER_SECOND);
        EXPECT_LE(countHops(scene, {opponent}, 0), 1) << "opponent at " << along;
        EXPECT_TRUE(scores(*scene.state.pose, MOAT)) << "opponent at " << along;
        EXPECT_GT(gap(*scene.state.pose, opponent), 0) << "opponent at " << along;
    }
}

// Without a pose we could still be in the stable: no goal, or the way out
TEST(Attacker, NoPoseAtTheStartOfTheAttack) {
    Attacker attacker;
    Scene scene(attacker, START, MOAT);
    scene.state.pose.reset();
    Goal goal = scene.runCycle();
    if (goal.pose) {
        EXPECT_NEAR(goal.pose->x, START.x, 5);
    }
    scene.state.pose = START;
    scene.runCycles(ATTACK_CYCLES - 1);
    EXPECT_TRUE(scores(*scene.state.pose, MOAT));
}
