#include "logic/Attacker.hpp"
#include "logic/Defender.hpp"
#include "logic/identity.hpp"
#include "scene.hpp"

#include <gtest/gtest.h>

#include <memory>

constexpr float STABLE_X = 850; // center of the blue stables, plus or minus
constexpr float STABLE_Y = 1400;
constexpr float STABLE_LENGTH = 300; // along x
constexpr float STABLE_WIDTH = 200;

static const PamiConfig& defenderConfig() {
    for (const PamiConfig& config : PAMI_CONFIGS) {
        if (config.role == RoleId::Defender) {
            return config;
        }
    }
    return PAMI_CONFIGS[0];
}

TEST(PamiConfigs, StartInsideAStable) {
    for (const PamiConfig& config : PAMI_CONFIGS) {
        EXPECT_LE(std::fabs(std::fabs(config.start.x) - STABLE_X), STABLE_LENGTH / 2 - PAMI_RADIUS) << config.id;
        EXPECT_LE(std::fabs(config.start.y - STABLE_Y), STABLE_WIDTH / 2 - PAMI_RADIUS) << config.id;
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

// Our moats are where the opposing PAMIs score
TEST(Strategy, DefenderAttacksAnOpponentOnEachOfOurMoats) {
    const PamiConfig& config = defenderConfig();
    for (const Pose& moat : OPPOSING_MOATS) {
        Square opponent = {{{moat.x, -moat.y}}, PAMI_LENGTH};
        Defender defender;
        Scene scene(defender, config.start, config.post);
        scene.seeOpponents({opponent});
        Goal goal = scene.runCycles(ATTACK_CYCLES);
        EXPECT_TRUE(goal.attackedPami.has_value()) << moat.x;
        EXPECT_GT(gap(*scene.state.pose, opponent), 0) << moat.x;
    }
}
