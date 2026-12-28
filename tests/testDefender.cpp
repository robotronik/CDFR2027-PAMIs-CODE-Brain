#include "logic/Defender.hpp"
#include "scene.hpp"

#include <gtest/gtest.h>

// The arm's length isn't known: closer than this, we take it that it can touch
constexpr float MAX_HOLD_GAP = 100; // mm

static const Pose START = {-775, 1400, -PI / 2};
static const Pose POST = {0, 200, -PI / 2};

// From the post, clearly near it
static const Point NEAR_POST[] = {{300, 0}, {-300, 0}, {0, 250}, {200, -150}, {-200, 150}};

static inline Square opponentAt(float x, float y, float length = PAMI_LENGTH) {
    return {{{x, y}}, length};
}

// noise: 0, or how wrong the position we were given can be
static void expectHolds(const Goal& goal, const Square& opponent, float noise) {
    ASSERT_TRUE(goal.pose.has_value());
    EXPECT_GT(gap(*goal.pose, opponent), 0);
    EXPECT_LT(gap(*goal.pose, opponent), MAX_HOLD_GAP + noise);

    float direction = std::atan2(opponent.center.y - goal.pose->y, opponent.center.x - goal.pose->x);
    float maxAngleError = noise > 0 ? 0.3f : 0.1f;
    EXPECT_GT(std::cos(goal.pose->theta - direction), std::cos(maxAngleError));

    ASSERT_TRUE(goal.attacked.has_value());
    EXPECT_LT(std::hypot(goal.attacked->x - opponent.center.x, goal.attacked->y - opponent.center.y), noise + 1);
}

static void expectWaits(const Goal& goal, const Pose& post) {
    ASSERT_TRUE(goal.pose.has_value());
    EXPECT_LT(distanceBetween(*goal.pose, post), 1);
    EXPECT_FALSE(goal.attacked.has_value());
}

TEST(Defender, StaysStillBeforeTheAttack) {
    Defender defender;
    Scene scene(defender, START, POST);
    scene.seeOpponents({opponentAt(200, 200)});
    for (Phase phase : {Phase::Waiting, Phase::Stable}) {
        Goal goal = scene.runCycle(phase);
        EXPECT_FALSE(goal.pose.has_value()) << phaseName(phase);
        EXPECT_FALSE(goal.attacked.has_value()) << phaseName(phase);
    }
}

TEST(Defender, NoCommandOnceFinished) {
    Defender defender;
    Scene scene(defender, START, POST);
    scene.seeOpponents({opponentAt(300, 200)});
    scene.runCycles(ATTACK_CYCLES);
    Goal goal = scene.runCycle(Phase::Finished);
    EXPECT_FALSE(goal.pose.has_value());
    EXPECT_FALSE(goal.attacked.has_value());
}

// Even with somebody to attack
TEST(Defender, FirstGoesStraightOut) {
    for (Team team : TEAMS) {
        Defender defender;
        Pose start = poseFor(team, START);
        Scene scene(defender, start, poseFor(team, POST));
        Point opponent = pointFor(team, {300, 200});
        scene.seeOpponents({{{opponent}, PAMI_LENGTH}});
        Goal goal = scene.runCycle();
        ASSERT_TRUE(goal.pose.has_value());
        EXPECT_NEAR(goal.pose->x, start.x, 5);
        EXPECT_LT(std::fabs(goal.pose->y), std::fabs(start.y));
    }
}

TEST(Defender, WaitsAtItsPost) {
    for (Team team : TEAMS) {
        Defender defender;
        Pose post = poseFor(team, POST);
        Scene scene(defender, poseFor(team, START), post);
        expectWaits(scene.runCycles(ATTACK_CYCLES), post);
        EXPECT_LT(distanceBetween(*scene.state.pose, post), 1);
    }
}

TEST(Defender, IgnoresWhatIsFarFromItsPost) {
    Defender defender;
    Scene scene(defender, START, POST);
    scene.seeOpponents({opponentAt(0, -1000), opponentAt(900, -700)});
    expectWaits(scene.runCycles(ATTACK_CYCLES), POST);
}

// There, it would block our attackers
TEST(Defender, LeavesAloneAnOpponentInTheOtherHalf) {
    for (Team team : TEAMS) {
        Defender defender;
        Pose post = poseFor(team, POST);
        Scene scene(defender, poseFor(team, START), post);
        scene.seeOpponents({{{pointFor(team, {0, -100})}, PAMI_LENGTH}});
        expectWaits(scene.runCycles(ATTACK_CYCLES), post);
    }
}

TEST(Defender, WaitsBesideARobotParkedOnItsPost) {
    for (Team team : TEAMS) {
        Defender defender;
        Pose post = poseFor(team, POST);
        Square mainRobot = {{{post.x, post.y}}, MAIN_ROBOT_LENGTH};
        Scene scene(defender, poseFor(team, START), post);
        scene.state.robots = {mainRobot}; // not to attack
        Goal goal = scene.runCycles(ATTACK_CYCLES);
        ASSERT_TRUE(goal.pose.has_value());
        EXPECT_FALSE(goal.attacked.has_value());
        EXPECT_GT(gap(*goal.pose, mainRobot), 0);
        EXPECT_LT(distanceBetween(*goal.pose, post), 600); // still near it
        EXPECT_LT(distanceBetween(*scene.state.pose, *goal.pose), 1);
    }
}

TEST(Defender, HoldsItsArmAgainstAnOpponentNearItsPost) {
    for (Team team : TEAMS) {
        for (const Point& offset : NEAR_POST) {
            for (float length : {SMALLEST_OPPONENT, PAMI_LENGTH, BIGGEST_OPPONENT}) {
                Defender defender;
                Scene scene(defender, poseFor(team, START), poseFor(team, POST));
                scene.runCycles(ATTACK_CYCLES / 2);
                Point center = pointFor(team, {POST.x + offset.x, POST.y + offset.y});
                Square opponent = {{center}, length};
                scene.seeOpponents({opponent});
                SCOPED_TRACE(testing::Message() << "offset " << offset.x << " " << offset.y << ", length " << length);
                expectHolds(scene.runCycles(2 * CYCLES_PER_SECOND), opponent, 0);
            }
        }
    }
}

TEST(Defender, HoldsAnOpponentThatStandsOnItsPost) {
    Defender defender;
    Scene scene(defender, START, POST);
    Square opponent = opponentAt(POST.x, POST.y);
    scene.seeOpponents({opponent});
    expectHolds(scene.runCycles(ATTACK_CYCLES), opponent, 0);
}

TEST(Defender, FollowsAnOpponentThatMoves) {
    Defender defender;
    Scene scene(defender, START, POST);
    scene.runCycles(ATTACK_CYCLES / 2);
    Square opponent = opponentAt(-200, 100);
    for (int cycle = 0; cycle < 80; cycle++) {
        opponent.center.x += 5;
        scene.seeOpponents({opponent});
        scene.runCycle();
        ASSERT_GT(gap(*scene.state.pose, opponent), 0);
    }
    expectHolds(scene.runCycles(CYCLES_PER_SECOND), opponent, 0);
    EXPECT_LT(gap(*scene.state.pose, opponent), MAX_HOLD_GAP);
}

TEST(Defender, IsNotLuredAwayFromItsPost) {
    Defender defender;
    Scene scene(defender, START, POST);
    scene.runCycles(ATTACK_CYCLES / 2);
    Square opponent = opponentAt(0, 50);
    scene.seeOpponents({opponent});
    scene.runCycles(CYCLES_PER_SECOND);
    while (opponent.center.y > -1000) {
        opponent.center.y -= 5;
        scene.seeOpponents({opponent});
        scene.runCycle();
    }
    expectWaits(scene.runCycles(2 * CYCLES_PER_SECOND), POST);
}

TEST(Defender, TakesTheNearOneAmongSeveral) {
    Defender defender;
    Scene scene(defender, START, POST);
    Square near = opponentAt(250, 150);
    scene.seeOpponents({opponentAt(0, -1000), near, opponentAt(-900, -600)});
    expectHolds(scene.runCycles(ATTACK_CYCLES), near, 0);
}

TEST(Defender, NoiseDoesntMakeItSwitchBetweenTwoOpponents) {
    Defender defender;
    Scene scene(defender, START, POST);
    scene.runCycles(ATTACK_CYCLES / 2);
    Square left = opponentAt(-280, 200);
    Square right = opponentAt(280, 200);
    int switches = 0;
    bool wasLeft = false;
    for (int rotation = 0; rotation < 100; rotation++) {
        scene.seeOpponents({noisy(left), noisy(right)});
        Goal goal = scene.runCycles(CYCLES_PER_ROTATION);
        ASSERT_TRUE(goal.attacked.has_value());
        bool isLeft = goal.attacked->x < 0;
        if (rotation > 0 && isLeft != wasLeft) {
            switches++;
        }
        wasLeft = isLeft;
    }
    EXPECT_EQ(switches, 0);
}

TEST(Defender, NoisyOpponentIsNeverTouched) {
    Defender defender;
    Scene scene(defender, START, POST);
    Square opponent = opponentAt(200, 100);
    for (int rotation = 0; rotation < ATTACK_CYCLES / CYCLES_PER_ROTATION; rotation++) {
        scene.seeOpponents({noisy(opponent)});
        Goal goal = scene.runCycles(CYCLES_PER_ROTATION);
        ASSERT_GT(gap(*scene.state.pose, opponent), 0);
        if (rotation > 100) {
            expectHolds(goal, opponent, NOISE);
        }
    }
}

TEST(Defender, KeepsHoldingAnOpponentThatFlickers) {
    for (int rotations : {1, 2}) {
        Defender defender;
        Scene scene(defender, START, POST);
        Square opponent = opponentAt(200, 100);
        scene.seeOpponents({opponent});
        scene.runCycles(ATTACK_CYCLES / 2);
        for (int flicker = 0; flicker < 5; flicker++) {
            scene.seeOpponents({});
            for (int cycle = 0; cycle < rotations * CYCLES_PER_ROTATION; cycle++) {
                expectHolds(scene.runCycle(), opponent, 0);
            }
            scene.seeOpponents({opponent});
            expectHolds(scene.runCycles(CYCLES_PER_SECOND / 2), opponent, 0);
        }
    }
}

TEST(Defender, GoesBackToItsPostWhenTheOpponentIsGone) {
    Defender defender;
    Scene scene(defender, START, POST);
    scene.seeOpponents({opponentAt(200, 100)});
    scene.runCycles(ATTACK_CYCLES / 2);
    scene.seeOpponents({});
    expectWaits(scene.runCycles(3 * CYCLES_PER_SECOND), POST);
}

// It could be one of ours
TEST(Defender, AttacksNobodyWithoutTheMast) {
    Defender defender;
    Scene scene(defender, START, POST);
    scene.state.robots = {opponentAt(300, 200)};
    expectWaits(scene.runCycles(ATTACK_CYCLES), POST);
}

TEST(Defender, NoPoseAtTheStartOfTheAttack) {
    Defender defender;
    Scene scene(defender, START, POST);
    scene.seeOpponents({opponentAt(300, 200)});
    scene.state.pose.reset();
    Goal goal = scene.runCycle();
    if (goal.pose) {
        EXPECT_NEAR(goal.pose->x, START.x, 5);
    }
}

TEST(Defender, PoseLostWhileItHolds) {
    Defender defender;
    Scene scene(defender, START, POST);
    Square opponent = opponentAt(200, 100);
    scene.seeOpponents({opponent});
    scene.runCycles(ATTACK_CYCLES / 2);
    Pose pose = *scene.state.pose;
    scene.state.pose.reset();
    Goal lost = scene.runCycles(CYCLES_PER_ROTATION);
    if (lost.pose) {
        expectHolds(lost, opponent, 0);
    }
    scene.state.pose = pose;
    expectHolds(scene.runCycle(), opponent, 0);
}

// Can't happen, but a pose error can say so
TEST(Defender, OpponentSeenWhereWeAre) {
    Defender defender;
    Scene scene(defender, START, POST);
    scene.runCycles(ATTACK_CYCLES);
    scene.seeOpponents({opponentAt(scene.state.pose->x, scene.state.pose->y)});
    Goal goal = scene.runCycle();
    if (goal.pose) {
        EXPECT_TRUE(std::isfinite(goal.pose->x));
        EXPECT_TRUE(std::isfinite(goal.pose->y));
        EXPECT_TRUE(std::isfinite(goal.pose->theta));
    }
}

// An opponent crosses the table and stops near our moats. Only the last moment counts
TEST(Defender, WholeAttackEndsWithTheArmOnTheOpponent) {
    for (Team team : TEAMS) {
        Defender defender;
        Pose start = poseFor(team, START);
        Scene scene(defender, start, poseFor(team, POST));
        Pose left = {start.x - NEIGHBOUR_OFFSET, start.y, 0};
        Pose right = {start.x + NEIGHBOUR_OFFSET, start.y, 0};
        Point blueOpponent = {250, -1400};
        Square opponent;
        Goal goal;

        scene.runCycle(Phase::Waiting);
        for (int ms = 84000; matchPhase(true, ms) != Phase::Finished; ms += CYCLE_MS) {
            Phase phase = matchPhase(true, ms);
            if (phase == Phase::Attack && blueOpponent.y < 100) {
                blueOpponent.y += 5;
            }
            opponent = {{pointFor(team, blueOpponent)}, PAMI_LENGTH};
            scene.seeOpponents({opponent});
            goal = scene.runCycle(phase);
            ASSERT_GE(distanceBetween(*scene.state.pose, left), 2 * PAMI_RADIUS);
            ASSERT_GE(distanceBetween(*scene.state.pose, right), 2 * PAMI_RADIUS);
            ASSERT_GT(gap(*scene.state.pose, opponent), 0);
        }
        expectHolds(goal, opponent, 0);
        EXPECT_LT(gap(*scene.state.pose, opponent), MAX_HOLD_GAP);
    }
}
