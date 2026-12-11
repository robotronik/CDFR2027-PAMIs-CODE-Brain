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

TEST(MustStop, CloseOpponentAhead) {
    EXPECT_TRUE(mustStop(ORIGIN, EAST, {{200, 50}}, 300));
}

TEST(MustStop, CloseOpponentBehind) {
    EXPECT_FALSE(mustStop(ORIGIN, EAST, {{-200, 0}}, 300));
}

TEST(MustStop, FarOpponentAhead) {
    EXPECT_FALSE(mustStop(ORIGIN, EAST, {{500, 0}}, 300));
}

TEST(MustStop, NotMoving) {
    EXPECT_FALSE(mustStop(ORIGIN, ORIGIN, {{100, 0}}, 300));
}

TEST(MustStop, NoOpponent) {
    EXPECT_FALSE(mustStop(ORIGIN, EAST, {}, 300));
}
