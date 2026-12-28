#include "logic/Attacker.hpp"
#include "scene.hpp"

#include <gtest/gtest.h>

constexpr float MOAT_LENGTH = 400;
constexpr float MOAT_WIDTH = 200;
constexpr float HOP = 100; // mm: more than what following the noise explains

// The moats of the opposing castle and the starts, for blue
static const Pose MOATS[] = {{-571, -679, PI / 4}, {0, -450, 0}, {571, -679, -PI / 4}};
static const Pose MOAT = MOATS[1];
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

static inline Square robotOnMoat(const Pose& moat, float along, float length) {
    return {{{moat.x + along * std::cos(moat.theta), moat.y + along * std::sin(moat.theta)}}, length};
}

// Shows the robots with noise for 10 s, gone during the last goneCycles of each second
static int countHops(Scene& scene, const std::vector<Square>& robots, int goneCycles) {
    int hops = 0;
    Pose last = *scene.runCycle().pose;
    for (int cycle = 0; cycle < 10 * CYCLES_PER_SECOND; cycle++) {
        if (cycle % CYCLES_PER_ROTATION == 0) {
            std::vector<Square> seen;
            for (const Square& robot : robots) {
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

TEST(Attacker, StaysStillBeforeTheAttack) {
    Attacker attacker;
    Scene scene(attacker, START, MOAT);
    for (Phase phase : {Phase::Waiting, Phase::Stable}) {
        EXPECT_FALSE(scene.runCycle(phase).pose.has_value()) << phaseName(phase);
    }
}

TEST(Attacker, NoCommandOnceFinished) {
    Attacker attacker;
    Scene scene(attacker, START, MOAT);
    scene.runCycles(ATTACK_CYCLES);
    EXPECT_FALSE(scene.runCycle(Phase::Finished).pose.has_value());
}

TEST(Attacker, FirstGoesStraightOut) {
    for (Team team : TEAMS) {
        Attacker attacker;
        Pose start = poseFor(team, START);
        Scene scene(attacker, start, poseFor(team, MOAT));
        Goal goal = scene.runCycle();
        ASSERT_TRUE(goal.pose.has_value());
        EXPECT_NEAR(goal.pose->x, start.x, 5);
        EXPECT_LT(std::fabs(goal.pose->y), std::fabs(start.y));
    }
}

TEST(Attacker, WholeAttackEndsOnEachMoat) {
    for (Team team : TEAMS) {
        for (const Pose& blueStart : {START, OTHER_START}) {
            for (const Pose& blueMoat : MOATS) {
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
        for (const Pose& blueMoat : MOATS) {
            for (float along : {-150.0f, 0.0f, 150.0f}) {
                for (float length : {SMALLEST_OPPONENT, BIGGEST_OPPONENT}) {
                    Attacker attacker;
                    Pose moat = poseFor(team, blueMoat);
                    Square opponent = robotOnMoat(moat, along, length);
                    Scene scene(attacker, poseFor(team, START), moat);
                    scene.seeOpponents({opponent});
                    Goal goal = scene.runCycles(ATTACK_CYCLES);
                    ASSERT_TRUE(goal.pose.has_value());
                    EXPECT_TRUE(scores(*goal.pose, moat)) << "opponent at " << along << ", " << length << " mm";
                    EXPECT_GT(gap(*goal.pose, opponent), 0) << "opponent at " << along << ", " << length << " mm";
                }
            }
        }
    }
}

TEST(Attacker, TwoOpponentsOnTheMoat) {
    Attacker attacker;
    Square first = robotOnMoat(MOAT, -180, PAMI_LENGTH);
    Square second = robotOnMoat(MOAT, 0, PAMI_LENGTH);
    Scene scene(attacker, START, MOAT);
    scene.seeOpponents({first, second});
    Goal goal = scene.runCycles(ATTACK_CYCLES);
    ASSERT_TRUE(goal.pose.has_value());
    EXPECT_TRUE(scores(*goal.pose, MOAT));
    EXPECT_GT(gap(*goal.pose, first), 0);
    EXPECT_GT(gap(*goal.pose, second), 0);
}

TEST(Attacker, MainRobotOnOneEndOfTheMoat) {
    Attacker attacker;
    Square mainRobot = robotOnMoat(MOAT, 250, MAIN_ROBOT_LENGTH);
    Scene scene(attacker, START, MOAT);
    scene.state.robots = {mainRobot}; // not a PAMI
    Goal goal = scene.runCycles(ATTACK_CYCLES);
    ASSERT_TRUE(goal.pose.has_value());
    EXPECT_TRUE(scores(*goal.pose, MOAT));
    EXPECT_GT(gap(*goal.pose, mainRobot), 0);
}

TEST(Attacker, OpponentTakesTheSpotWhileWeDrive) {
    Attacker attacker;
    Scene scene(attacker, START, MOAT);
    Goal goal = scene.runCycles(2 * CYCLES_PER_SECOND);
    ASSERT_TRUE(goal.pose.has_value());
    Square opponent = {{{goal.pose->x, goal.pose->y}}, PAMI_LENGTH};
    scene.seeOpponents({opponent});
    scene.runCycles(ATTACK_CYCLES - 2 * CYCLES_PER_SECOND);
    EXPECT_TRUE(scores(*scene.state.pose, MOAT));
    EXPECT_GT(gap(*scene.state.pose, opponent), 0);
}

// 90 mm between the bodies
TEST(Attacker, StaysOnItsSpotWhenARobotPassesBesideIt) {
    Attacker attacker;
    Scene scene(attacker, START, MOAT);
    Pose spot = *scene.runCycles(ATTACK_CYCLES / 2).pose;
    scene.seeOpponents({{{{spot.x, spot.y + 250}}, PAMI_LENGTH}, {{{spot.x + 800, spot.y}}, PAMI_LENGTH}});
    Goal goal = scene.runCycles(CYCLES_PER_SECOND);
    ASSERT_TRUE(goal.pose.has_value());
    EXPECT_LT(distanceBetween(*goal.pose, spot), 1);
}

TEST(Attacker, NoisyOpponentMakesItMoveOnlyOnce) {
    for (float along : {-150.0f, -80.0f, 0.0f, 80.0f, 150.0f}) {
        Attacker attacker;
        Square opponent = robotOnMoat(MOAT, along, PAMI_LENGTH);
        Scene scene(attacker, START, MOAT);
        scene.runCycles(CYCLES_PER_SECOND);
        EXPECT_LE(countHops(scene, {opponent}, 0), 1) << "opponent at " << along;
        EXPECT_TRUE(scores(*scene.state.pose, MOAT)) << "opponent at " << along;
        EXPECT_GT(gap(*scene.state.pose, opponent), 0) << "opponent at " << along;
    }
}

TEST(Attacker, FlickeringOpponentMakesItMoveOnlyOnce) {
    for (int rotations : {1, 2}) {
        Attacker attacker;
        Square opponent = robotOnMoat(MOAT, 0, PAMI_LENGTH);
        Scene scene(attacker, START, MOAT);
        scene.runCycles(CYCLES_PER_SECOND);
        EXPECT_LE(countHops(scene, {opponent}, rotations * CYCLES_PER_ROTATION), 1);
        EXPECT_TRUE(scores(*scene.state.pose, MOAT));
        EXPECT_GT(gap(*scene.state.pose, opponent), 0);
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

TEST(Attacker, PoseLostOnTheWay) {
    Attacker attacker;
    Scene scene(attacker, START, MOAT);
    Pose spot = *scene.runCycles(2 * CYCLES_PER_SECOND).pose;
    Pose pose = *scene.state.pose;
    scene.state.pose.reset();
    Goal lost = scene.runCycles(CYCLES_PER_SECOND);
    if (lost.pose) {
        EXPECT_LT(distanceBetween(*lost.pose, spot), 1);
    }
    scene.state.pose = pose;
    Goal back = scene.runCycle();
    ASSERT_TRUE(back.pose.has_value());
    EXPECT_LT(distanceBetween(*back.pose, spot), 1);
}
