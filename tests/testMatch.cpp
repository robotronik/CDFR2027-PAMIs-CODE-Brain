#include "logic/match.hpp"

#include <gtest/gtest.h>

TEST(MatchPhase, WaitsUntilStarted) {
    EXPECT_EQ(matchPhase(false, 50000), Phase::Waiting);
}

TEST(MatchPhase, Boundaries) {
    EXPECT_EQ(matchPhase(true, 0), Phase::Stable);
    EXPECT_EQ(matchPhase(true, ATTACK_START_MS - 1), Phase::Stable);
    EXPECT_EQ(matchPhase(true, ATTACK_START_MS), Phase::Attack);
    EXPECT_EQ(matchPhase(true, STOP_MS - 1), Phase::Attack);
    EXPECT_EQ(matchPhase(true, STOP_MS), Phase::Finished);
    EXPECT_EQ(matchPhase(true, 200000), Phase::Finished);
}

TEST(PhaseName, NamesEveryPhase) {
    EXPECT_STREQ(phaseName(Phase::Waiting), "waiting");
    EXPECT_STREQ(phaseName(Phase::Stable), "stable");
    EXPECT_STREQ(phaseName(Phase::Attack), "attack");
    EXPECT_STREQ(phaseName(Phase::Finished), "finished");
}

static const Pose ORIGIN = {0, 0, 0};
static const Pose EAST = {1000, 0, 0};
static const Pose WEST = {-1000, 0, 0};

constexpr float STOP_DISTANCE = 300;
constexpr float ROBOT_LENGTH = 495; // a main robot seen by its corner

TEST(MustStop, CloseOpponentAhead) {
    EXPECT_TRUE(mustStop(ORIGIN, EAST, {{{200, 50}, PAMI_LENGTH}}, STOP_DISTANCE));
}

TEST(MustStop, CloseOpponentBehind) {
    EXPECT_FALSE(mustStop(ORIGIN, EAST, {{{-200, 0}, PAMI_LENGTH}}, STOP_DISTANCE));
}

TEST(MustStop, FarOpponentAhead) {
    EXPECT_FALSE(mustStop(ORIGIN, EAST, {{{600, 0}, PAMI_LENGTH}}, STOP_DISTANCE));
}

// Center 500 mm away, side about 250 mm away
TEST(MustStop, BigOpponentWithFarCenterAndCloseSide) {
    EXPECT_TRUE(mustStop(ORIGIN, EAST, {{{500, 0}, ROBOT_LENGTH}}, STOP_DISTANCE));
}

// Same center, side still 410 mm away
TEST(MustStop, SmallOpponentAtTheSameCenter) {
    EXPECT_FALSE(mustStop(ORIGIN, EAST, {{{500, 0}, PAMI_LENGTH}}, STOP_DISTANCE));
}

TEST(MustStop, BigOpponentWithFarSide) {
    EXPECT_FALSE(mustStop(ORIGIN, EAST, {{{650, 0}, ROBOT_LENGTH}}, STOP_DISTANCE));
}

TEST(MustStop, BigOpponentAheadAndAside) {
    EXPECT_TRUE(mustStop(ORIGIN, EAST, {{{300, 300}, ROBOT_LENGTH}}, STOP_DISTANCE));
}

TEST(MustStop, BigOpponentBehind) {
    EXPECT_FALSE(mustStop(ORIGIN, EAST, {{{-400, 0}, ROBOT_LENGTH}}, STOP_DISTANCE));
}

// Ahead is where the move goes, not where the robot faces
TEST(MustStop, BigOpponentWhereWeReverse) {
    EXPECT_TRUE(mustStop(ORIGIN, WEST, {{{-500, 0}, ROBOT_LENGTH}}, STOP_DISTANCE));
}

TEST(MustStop, SecondOpponentIsTheCloseOne) {
    EXPECT_TRUE(mustStop(ORIGIN, EAST, {{{900, 0}, PAMI_LENGTH}, {{500, 0}, ROBOT_LENGTH}}, STOP_DISTANCE));
}

TEST(MustStop, NotMoving) {
    EXPECT_FALSE(mustStop(ORIGIN, ORIGIN, {{{100, 0}, PAMI_LENGTH}}, STOP_DISTANCE));
}

TEST(MustStop, NoOpponent) {
    EXPECT_FALSE(mustStop(ORIGIN, EAST, {}, STOP_DISTANCE));
}

// Its side is 82 mm from the line we drive, then 112 mm: we pass beside it
TEST(IsLaneBlocked, OnlyByWhatWeWouldTouch) {
    EXPECT_TRUE(isLaneBlocked(ORIGIN, EAST, {{{200, 170}, PAMI_LENGTH}}, STOP_DISTANCE));
    EXPECT_TRUE(isLaneBlocked(ORIGIN, EAST, {{{200, -170}, PAMI_LENGTH}}, STOP_DISTANCE));
    EXPECT_FALSE(isLaneBlocked(ORIGIN, EAST, {{{200, 200}, PAMI_LENGTH}}, STOP_DISTANCE));
    EXPECT_FALSE(isLaneBlocked(ORIGIN, EAST, {{{200, -200}, PAMI_LENGTH}}, STOP_DISTANCE));
}

TEST(IsLaneBlocked, FollowsADiagonalMove) {
    Pose from = {500, -500, 0};
    Pose target = {0, 0, 0};
    EXPECT_TRUE(isLaneBlocked(from, target, {{{350, -350}, PAMI_LENGTH}}, STOP_DISTANCE));
    EXPECT_FALSE(isLaneBlocked(from, target, {{{200, -500}, PAMI_LENGTH}}, STOP_DISTANCE));
    EXPECT_FALSE(isLaneBlocked(from, target, {{{650, -650}, PAMI_LENGTH}}, STOP_DISTANCE));
}
