#include "logic/match.hpp"

#include <gtest/gtest.h>

TEST(MatchPhase, WaitsUntilStarted) {
    EXPECT_EQ(matchPhase(false, 50000), PHASE_WAITING);
}

TEST(MatchPhase, Boundaries) {
    EXPECT_EQ(matchPhase(true, 0), PHASE_STABLE);
    EXPECT_EQ(matchPhase(true, ATTACK_START_MS - 1), PHASE_STABLE);
    EXPECT_EQ(matchPhase(true, ATTACK_START_MS), PHASE_ATTACK);
    EXPECT_EQ(matchPhase(true, STOP_MS - 1), PHASE_ATTACK);
    EXPECT_EQ(matchPhase(true, STOP_MS), PHASE_FINISHED);
    EXPECT_EQ(matchPhase(true, 200000), PHASE_FINISHED);
}

static const pose_t ORIGIN = {0, 0, 0};
static const pose_t EAST = {1000, 0, 0};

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
