#include "pami/Pami.hpp"

#include <gtest/gtest.h>

#include <thread>

TEST(KnownRobots, GathersTheFourLists) {
    TableState table;
    table.allies.pamis.set({{{{1, 0}}, PAMI_LENGTH}, {{{2, 0}}, PAMI_LENGTH}});
    table.allies.mainRobots.set({{{{3, 0}}, MAIN_ROBOT_LENGTH}});
    table.opponents.mainRobots.set({{{{4, 0}}, MAIN_ROBOT_LENGTH}});
    table.opponents.pamis.set({{{{5, 0}}, PAMI_LENGTH}});
    std::vector<Square> robots = knownRobots(table);
    ASSERT_EQ(robots.size(), 5);
    for (int x = 1; x <= 5; x++) {
        int found = 0;
        for (const Square& robot : robots) {
            found += robot.center.x == x;
        }
        EXPECT_EQ(found, 1) << x;
    }
}

TEST(KnownRobots, LeavesOutTheOldLists) {
    TableState silentLidar;
    TableState silentMast;
    silentLidar.opponents.pamis.set({{{{1, 0}}, PAMI_LENGTH}});
    silentMast.allies.pamis.set({{{{1, 0}}, PAMI_LENGTH}});
    std::this_thread::sleep_for(MAX_AGE + std::chrono::milliseconds(50));
    EXPECT_TRUE(knownRobots(silentLidar).empty());
    EXPECT_TRUE(knownRobots(silentMast).empty());

    silentLidar.allies.pamis.set({});
    EXPECT_TRUE(opposingPamis(silentLidar).empty());
    silentMast.opponents.pamis.set({{{{900, 0}}, PAMI_LENGTH}});
    EXPECT_TRUE(opposingPamis(silentMast).empty()); // it could be one of ours
}

TEST(OpposingPamis, NoneWithoutTheMast) {
    TableState table;
    table.opponents.pamis.set({{{{0, 0}}, PAMI_LENGTH}});
    EXPECT_TRUE(opposingPamis(table).empty());
}

TEST(OpposingPamis, NoneOnceTheMastIsLate) {
    TableState table;
    table.allies.pamis.set({{{{0, 0}}, PAMI_LENGTH}});
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    table.opponents.pamis.set({{{{400, 0}}, PAMI_LENGTH}});
    EXPECT_TRUE(opposingPamis(table).empty());
    EXPECT_EQ(knownRobots(table).size(), 2);
}

// The mast's position of a fast PAMI is late: the lidar sees its front where the mast says nobody is
TEST(OpposingPamis, OursAreLeftOut) {
    TableState table;
    table.allies.pamis.set({{{{0, 0}}, PAMI_LENGTH}});
    table.opponents.pamis.set({{{{200, 0}}, 60}, {{{400, 0}}, PAMI_LENGTH}});
    std::vector<Square> pamis = opposingPamis(table);
    ASSERT_EQ(pamis.size(), 1);
    EXPECT_FLOAT_EQ(pamis[0].center.x, 400);
}

// The lidar and the logic don't see it at the same place
TEST(DropAttackedPami, DropsOnlyTheAttackedOne) {
    Pami pami;
    pami.attackedPami.set({{0, 0}});
    std::vector<Square> robots = {
        {{{300, 0}}, PAMI_LENGTH}, {{{30, 30}}, PAMI_LENGTH}, {{{0, -300}}, PAMI_LENGTH}};
    dropAttackedPami(robots, pami);
    ASSERT_EQ(robots.size(), 2);
    EXPECT_FLOAT_EQ(robots[0].center.x, 300);
    EXPECT_FLOAT_EQ(robots[1].center.y, -300);
}

// The closest one, not the first
TEST(DropAttackedPami, KeepsTheOneBesideIt) {
    Pami pami;
    pami.attackedPami.set({{0, 0}});
    std::vector<Square> robots = {{{{160, 0}}, 150}, {{{10, 0}}, 150}};
    dropAttackedPami(robots, pami);
    ASSERT_EQ(robots.size(), 1);
    EXPECT_FLOAT_EQ(robots[0].center.x, 160);
}

TEST(DropAttackedPami, ForgetsAnOldAttack) {
    Pami pami;
    pami.attackedPami.set({{0, 0}});
    std::this_thread::sleep_for(MAX_AGE + std::chrono::milliseconds(50));
    std::vector<Square> robots = {{{{0, 0}}, PAMI_LENGTH}};
    dropAttackedPami(robots, pami);
    EXPECT_EQ(robots.size(), 1);
}

// They touch: the lidar sees one object
TEST(DropAttackedPami, KeepsAMainRobotThatTouchesIt) {
    Pami pami;
    pami.attackedPami.set({{0, 0}});
    std::vector<Square> robots = {{{{160, 0}}, MAIN_ROBOT_LENGTH}};
    dropAttackedPami(robots, pami);
    EXPECT_EQ(robots.size(), 1);
}

// Once given up, it is an obstacle again at once
TEST(DropAttackedPami, KeepsTheOneNoLongerAttacked) {
    Pami pami;
    pami.attackedPami.set({{0, 0}});
    pami.attackedPami.set(std::nullopt);
    std::vector<Square> robots = {{{{0, 0}}, PAMI_LENGTH}};
    dropAttackedPami(robots, pami);
    EXPECT_EQ(robots.size(), 1);
}
