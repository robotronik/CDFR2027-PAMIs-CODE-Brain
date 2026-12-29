#include "pami/Shared.hpp"

#include <gtest/gtest.h>

#include <thread>

using namespace std::chrono_literals;

TEST(Shared, NeverWrittenIsAbsent) {
    Shared<int> shared;
    int value = 0;
    EXPECT_FALSE(shared.get(&value));
}

TEST(Shared, ReturnsTheLastWrite) {
    Shared<int> shared;
    shared.set(1);
    shared.set(2);
    int value = 0;
    EXPECT_TRUE(shared.get(&value));
    EXPECT_EQ(value, 2);
}

TEST(Shared, TooOldIsAbsent) {
    Shared<int> shared;
    shared.set(1);
    std::this_thread::sleep_for(5ms);
    int value = 0;
    EXPECT_FALSE(shared.get(&value, 1ms));
    EXPECT_EQ(value, 0); // the lidar relies on it
    EXPECT_TRUE(shared.get(&value, 1000ms));
}

TEST(Shared, ANewWriteIsFreshAgain) {
    Shared<int> shared;
    shared.set(1);
    std::this_thread::sleep_for(150ms);
    shared.set(2);
    int value = 0;
    EXPECT_TRUE(shared.get(&value, 100ms));
}
