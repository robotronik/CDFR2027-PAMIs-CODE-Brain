#include "logic/match.hpp"

#include <gtest/gtest.h>

TEST(MatchPhase, Boundaries) {
    EXPECT_EQ(matchPhase(false, 50000), Phase::Waiting);
    EXPECT_EQ(matchPhase(true, 0), Phase::Stable);
    EXPECT_EQ(matchPhase(true, 84999), Phase::Stable);
    EXPECT_EQ(matchPhase(true, 85000), Phase::Attack);
    EXPECT_EQ(matchPhase(true, 98999), Phase::Attack);
    EXPECT_EQ(matchPhase(true, 99000), Phase::Finished);
    EXPECT_EQ(matchPhase(true, 200000), Phase::Finished);
}

static const Pose ORIGIN = {0, 0, 0};
static const Pose EAST = {1000, 0, 0};
static const Pose WEST = {-1000, 0, 0};

constexpr float BIG = 495; // mm: a main robot seen by its corner

TEST(MustStop, OnlyForACloseSideAheadOfTheMove) {
    struct Case {
            const char* name;
            Pose target;
            std::vector<Square> robots;
            bool stops;
    };
    const Case cases[] = {
        {"close and ahead", EAST, {{{200, 50}, PAMI_LENGTH}}, true},
        {"close but behind", EAST, {{{-200, 0}, PAMI_LENGTH}}, false},
        {"far center, side at 250 mm", EAST, {{{500, 0}, BIG}}, true},
        {"side at 400 mm", EAST, {{{650, 0}, BIG}}, false},
        {"ahead and aside", EAST, {{{300, 300}, BIG}}, true},
        {"behind the robot, but we reverse", WEST, {{{-500, 0}, BIG}}, true},
        {"only the second one is close", EAST, {{{900, 0}, PAMI_LENGTH}, {{500, 0}, BIG}}, true},
        {"we don't move", ORIGIN, {{{100, 0}, PAMI_LENGTH}}, false},
    };
    for (const Case& c : cases) {
        EXPECT_EQ(mustStop(ORIGIN, c.target, c.robots, STOP_DISTANCE_MM), c.stops) << c.name;
    }
}

// Its side is 82 mm from the line we drive, then 112 mm: we pass beside it
TEST(IsLaneBlocked, OnlyByWhatWeWouldTouch) {
    EXPECT_TRUE(isLaneBlocked(ORIGIN, EAST, {{{200, 170}, PAMI_LENGTH}}, STOP_DISTANCE_MM));
    EXPECT_TRUE(isLaneBlocked(ORIGIN, EAST, {{{200, -170}, PAMI_LENGTH}}, STOP_DISTANCE_MM));
    EXPECT_FALSE(isLaneBlocked(ORIGIN, EAST, {{{200, 200}, PAMI_LENGTH}}, STOP_DISTANCE_MM));
    EXPECT_FALSE(isLaneBlocked(ORIGIN, EAST, {{{200, -200}, PAMI_LENGTH}}, STOP_DISTANCE_MM));
}

// Leaving the stable, a robot parked past the exit must not keep us in
TEST(IsLaneBlocked, NotByWhatIsPastTheTarget) {
    std::vector<Square> robots = {{{300, 0}, PAMI_LENGTH}}; // its side is at 212 mm
    EXPECT_FALSE(isLaneBlocked(ORIGIN, {100, 0, 0}, robots, STOP_DISTANCE_MM));
    EXPECT_TRUE(isLaneBlocked(ORIGIN, {130, 0, 0}, robots, STOP_DISTANCE_MM));
}

TEST(IsLaneBlocked, FollowsADiagonalMove) {
    Pose from = {500, -500, 0};
    Pose target = {0, 0, 0};
    EXPECT_TRUE(isLaneBlocked(from, target, {{{350, -350}, PAMI_LENGTH}}, STOP_DISTANCE_MM));
    EXPECT_FALSE(isLaneBlocked(from, target, {{{200, -500}, PAMI_LENGTH}}, STOP_DISTANCE_MM));
    EXPECT_FALSE(isLaneBlocked(from, target, {{{650, -650}, PAMI_LENGTH}}, STOP_DISTANCE_MM));
}
