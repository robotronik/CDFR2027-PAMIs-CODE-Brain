#include "logic/Attacker.hpp"
#include "logic/Defender.hpp"
#include "logic/identity.hpp"
#include "scene.hpp"

#include <gtest/gtest.h>

#include <memory>
#include <thread>

// PAMI_CONFIGS, teamPose and the lists of Pami.hpp

constexpr float STABLE_X = 850; // center of the blue stables, plus or minus
constexpr float STABLE_Y = 1400;
constexpr float STABLE_LENGTH = 300; // along x
constexpr float STABLE_WIDTH = 200;

static const Pose OPPOSING_MOATS[] = {{-571, -679, PI / 4}, {0, -450, 0}, {571, -679, -PI / 4}};

static const PamiConfig& defenderConfig() {
    for (const PamiConfig& config : PAMI_CONFIGS) {
        if (config.role == RoleId::Defender) {
            return config;
        }
    }
    return PAMI_CONFIGS[0];
}

TEST(PamiConfigs, ThreeAttackersAndOneDefender) {
    int attackers = 0;
    int defenders = 0;
    for (const PamiConfig& config : PAMI_CONFIGS) {
        attackers += config.role == RoleId::Attacker;
        defenders += config.role == RoleId::Defender;
    }
    EXPECT_EQ(attackers, 3);
    EXPECT_EQ(defenders, 1);
}

TEST(PamiConfigs, StartInsideAStable) {
    for (const PamiConfig& config : PAMI_CONFIGS) {
        EXPECT_LE(std::fabs(std::fabs(config.start.x) - STABLE_X), STABLE_LENGTH / 2 - PAMI_RADIUS) << config.id;
        EXPECT_LE(std::fabs(config.start.y - STABLE_Y), STABLE_WIDTH / 2 - PAMI_RADIUS) << config.id;
    }
}

TEST(PamiConfigs, StartsDontOverlap) {
    for (int i = 0; i < PAMI_COUNT; i++) {
        for (int j = i + 1; j < PAMI_COUNT; j++) {
            EXPECT_GT(distanceBetween(PAMI_CONFIGS[i].start, PAMI_CONFIGS[j].start), 2 * PAMI_RADIUS) << i << j;
        }
    }
}

TEST(PamiConfigs, EachOpposingMoatHasOneAttacker) {
    for (const Pose& moat : OPPOSING_MOATS) {
        int attackers = 0;
        for (const PamiConfig& config : PAMI_CONFIGS) {
            if (config.role != RoleId::Attacker || distanceBetween(config.post, moat) > 1) {
                continue;
            }
            attackers++;
            // Half a turn more is the same rectangle
            EXPECT_NEAR(std::sin(config.post.theta - moat.theta), 0, 0.01) << config.id;
        }
        EXPECT_EQ(attackers, 1) << moat.x;
    }
}

TEST(PamiConfigs, DefenderWaitsOnOurSideInFrontOfOurMoats) {
    const Pose& post = defenderConfig().post;
    EXPECT_GT(post.y, 0);
    EXPECT_LT(post.y, -OPPOSING_MOATS[0].y); // ours are the mirror image
    EXPECT_LT(std::fabs(post.x), TABLE_HALF_WIDTH - PAMI_RADIUS);
    for (const PamiConfig& config : PAMI_CONFIGS) {
        EXPECT_GT(distanceBetween(post, config.start), 4 * PAMI_RADIUS) << config.id;
    }
}

TEST(TeamPose, BlueIsUnchanged) {
    Pose pose = teamPose({100, 200, 0.5f}, Team::Blue);
    EXPECT_FLOAT_EQ(pose.x, 100);
    EXPECT_FLOAT_EQ(pose.y, 200);
    EXPECT_FLOAT_EQ(pose.theta, 0.5f);
}

TEST(TeamPose, YellowIsTheMirrorImage) {
    for (float theta : {0.0f, 0.5f, -PI / 2, 3.0f}) {
        Pose pose = teamPose({100, 200, theta}, Team::Yellow);
        EXPECT_FLOAT_EQ(pose.x, 100);
        EXPECT_FLOAT_EQ(pose.y, -200);
        // Same direction, whatever the number of turns
        EXPECT_NEAR(std::cos(pose.theta), std::cos(theta), 0.001);
        EXPECT_NEAR(std::sin(pose.theta), -std::sin(theta), 0.001);
    }
}

// The 4 leave together, each with its role
TEST(Strategy, NobodyTouchesWhileLeavingTheStables) {
    for (Team team : TEAMS) {
        std::vector<std::unique_ptr<Role>> roles;
        std::vector<Scene> scenes;
        for (const PamiConfig& config : PAMI_CONFIGS) {
            if (config.role == RoleId::Attacker) {
                roles.push_back(std::make_unique<Attacker>());
            } else {
                roles.push_back(std::make_unique<Defender>());
            }
            scenes.emplace_back(*roles.back(), teamPose(config.start, team), teamPose(config.post, team));
        }
        for (int cycle = 0; cycle < 25; cycle++) { // 250 mm
            for (Scene& scene : scenes) {
                scene.runCycle();
            }
            for (int i = 0; i < PAMI_COUNT; i++) {
                EXPECT_LT(std::fabs(scenes[i].state.pose->x), TABLE_HALF_WIDTH - PAMI_RADIUS);
                for (int j = i + 1; j < PAMI_COUNT; j++) {
                    ASSERT_GT(distanceBetween(*scenes[i].state.pose, *scenes[j].state.pose), 2 * PAMI_RADIUS)
                        << "PAMIs " << PAMI_CONFIGS[i].id << " and " << PAMI_CONFIGS[j].id << ", cycle " << cycle;
                }
            }
        }
    }
}

// Our moats are where the opposing PAMIs score: the post must be near at least one of them
TEST(Strategy, DefenderAttacksAnOpponentOnTheMoatClosestToItsPost) {
    const PamiConfig& config = defenderConfig();
    Square opponent = {{{0, 10000}}, PAMI_LENGTH};
    for (const Pose& moat : OPPOSING_MOATS) {
        Square onOurMoat = {{{moat.x, -moat.y}}, PAMI_LENGTH};
        if (gap(config.post, onOurMoat) < gap(config.post, opponent)) {
            opponent = onOurMoat;
        }
    }
    Defender defender;
    Scene scene(defender, config.start, config.post);
    scene.seeOpponents({opponent});
    Goal goal = scene.runCycles(ATTACK_CYCLES);
    EXPECT_TRUE(goal.attacked.has_value());
    EXPECT_GT(gap(*scene.state.pose, opponent), 0);
}

TEST(KnownRobots, NothingKnown) {
    TableState table;
    EXPECT_TRUE(knownRobots(table).empty());
}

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
    TableState table;
    table.allies.pamis.set({{{{1, 0}}, PAMI_LENGTH}});
    std::this_thread::sleep_for(MAX_AGE + std::chrono::milliseconds(50));
    table.opponents.pamis.set({{{{5, 0}}, PAMI_LENGTH}});
    std::vector<Square> robots = knownRobots(table);
    ASSERT_EQ(robots.size(), 1);
    EXPECT_FLOAT_EQ(robots[0].center.x, 5);
}

TEST(OpposingPamis, NoneWithoutTheMast) {
    TableState table;
    table.opponents.pamis.set({{{{0, 0}}, PAMI_LENGTH}});
    EXPECT_TRUE(opposingPamis(table).empty());
}

// The mast's position of a fast PAMI is late: the lidar sees its front where the mast says nobody is
TEST(OpposingPamis, OursAreLeftOut) {
    TableState table;
    table.allies.pamis.set({{{{0, 0}}, PAMI_LENGTH}});
    table.opponents.pamis.set({{{{200, 0}}, 60}, {{{800, 0}}, PAMI_LENGTH}});
    std::vector<Square> pamis = opposingPamis(table);
    ASSERT_EQ(pamis.size(), 1);
    EXPECT_FLOAT_EQ(pamis[0].center.x, 800);
}

TEST(DropAttacked, KeepsAllWhenNobodyIsAttacked) {
    Pami pami;
    std::vector<Square> robots = {{{{0, 0}}, PAMI_LENGTH}, {{{300, 0}}, PAMI_LENGTH}};
    dropAttacked(robots, pami);
    EXPECT_EQ(robots.size(), 2);
}

// The lidar and the logic don't see it at the same place
TEST(DropAttacked, DropsOnlyTheAttackedOne) {
    Pami pami;
    pami.attacked.set({{0, 0}});
    std::vector<Square> robots = {
        {{{300, 0}}, PAMI_LENGTH}, {{{NOISE, NOISE}}, PAMI_LENGTH}, {{{0, -300}}, PAMI_LENGTH}};
    dropAttacked(robots, pami);
    ASSERT_EQ(robots.size(), 2);
    EXPECT_FLOAT_EQ(robots[0].center.x, 300);
    EXPECT_FLOAT_EQ(robots[1].center.y, -300);
}

TEST(DropAttacked, ForgetsAnOldAttack) {
    Pami pami;
    pami.attacked.set({{0, 0}});
    std::this_thread::sleep_for(MAX_AGE + std::chrono::milliseconds(50));
    std::vector<Square> robots = {{{{0, 0}}, PAMI_LENGTH}};
    dropAttacked(robots, pami);
    EXPECT_EQ(robots.size(), 1);
}

TEST(DropAttacked, KeepsTheOneBesideIt) {
    Pami pami;
    pami.attacked.set({{0, 0}});
    std::vector<Square> robots = {{{{160, 0}}, SMALLEST_OPPONENT}, {{{10, 0}}, SMALLEST_OPPONENT}};
    dropAttacked(robots, pami);
    ASSERT_EQ(robots.size(), 1);
    EXPECT_FLOAT_EQ(robots[0].center.x, 160);
}

// They touch: the lidar sees one object
TEST(DropAttacked, KeepsAMainRobotThatTouchesIt) {
    Pami pami;
    pami.attacked.set({{0, 0}});
    std::vector<Square> robots = {{{{160, 0}}, MAIN_ROBOT_LENGTH}};
    dropAttacked(robots, pami);
    EXPECT_EQ(robots.size(), 1);
}

// Once given up, it is an obstacle again at once
TEST(DropAttacked, KeepsTheOneNoLongerAttacked) {
    Pami pami;
    pami.attacked.set({{0, 0}});
    pami.attacked.set(std::nullopt);
    std::vector<Square> robots = {{{{0, 0}}, PAMI_LENGTH}};
    dropAttacked(robots, pami);
    EXPECT_EQ(robots.size(), 1);
}
