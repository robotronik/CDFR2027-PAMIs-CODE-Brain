#include "logic/identity.hpp"

#include <gtest/gtest.h>

#include <set>

// Also catches two entries sharing a MAC: the second one would never be found
TEST(Identity, EveryConfigIsFoundByItsMac) {
    for (const PamiConfig& config : PAMI_CONFIGS) {
        EXPECT_EQ(findConfig(config.mac), &config) << "PAMI " << config.id;
    }
}

TEST(Identity, UnknownMac) {
    const uint8_t mac[6] = {0xde, 0xad, 0xbe, 0xef, 0x00, 0x00};
    EXPECT_EQ(findConfig(mac), nullptr);
}

// The mast tells the PAMIs apart by their id
TEST(Identity, EveryConfigHasItsOwnId) {
    std::set<int> ids;
    for (const PamiConfig& config : PAMI_CONFIGS) {
        EXPECT_GE(config.id, 1);
        EXPECT_LE(config.id, PAMI_COUNT);
        ids.insert(config.id);
    }
    EXPECT_EQ(ids.size(), static_cast<size_t>(PAMI_COUNT));
}
