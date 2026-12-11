#include "logic/identity.hpp"

#include <gtest/gtest.h>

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
