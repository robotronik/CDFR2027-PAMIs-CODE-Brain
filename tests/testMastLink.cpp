#include "mastLink/protocol.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <vector>

constexpr size_t TABLE_BYTES = 648;
constexpr size_t FIRST_FLOAT = 8; // after the version, the type, the counts and the unused bytes

// Blue, 85000 ms
static const uint8_t START_BYTES[8] = {1, 2, 1, 0, 0x08, 0x4C, 0x01, 0x00};

static inline void putFloat(uint8_t* bytes, size_t index, float value) {
    memcpy(&bytes[index], &value, 4);
}

// Every list full, every number different: 1, 2, 3...
static std::vector<uint8_t> makeFullTable() {
    std::vector<uint8_t> bytes = {1, 3, 1, 3, 1, 30, 0, 0};
    bytes.resize(TABLE_BYTES);
    float value = 1;
    for (size_t i = FIRST_FLOAT; i < TABLE_BYTES; i += 4) {
        putFloat(bytes.data(), i, value);
        value++;
    }
    return bytes;
}

static void expectStartRefused(const uint8_t* bytes, size_t size) {
    StartMessage message;
    memset(&message, 0xAB, sizeof(message));
    const StartMessage before = message;
    EXPECT_FALSE(decodeStart(bytes, size, &message));
    EXPECT_EQ(memcmp(&message, &before, sizeof(message)), 0) << "message was changed";
}

static void expectTableRefused(const std::vector<uint8_t>& bytes) {
    TableMessage message;
    memset(&message, 0xAB, sizeof(message));
    const TableMessage before = message;
    EXPECT_FALSE(decodeTable(bytes.data(), bytes.size(), &message));
    EXPECT_EQ(memcmp(&message, &before, sizeof(message)), 0) << "message was changed";
}

// The mast's team writes its own side from these bytes
TEST(ReportMessage, Bytes) {
    // clang-format off
    const uint8_t expected[16] = {
        1, 1, 4, 1,             // version, type, PAMI 4, started
        0x00, 0x00, 0x7A, 0x44, // x = 1000
        0x00, 0x00, 0xFA, 0xC3, // y = -500
        0x00, 0x00, 0xC0, 0x3F, // theta = 1.5
    };
    // clang-format on
    const ReportMessage report = {MAST_PROTOCOL_VERSION, MessageType::Report, 4, 1, {1000, -500, 1.5f}};
    EXPECT_EQ(memcmp(&report, expected, sizeof(expected)), 0);
}

TEST(DecodeStart, ReadsTeamAndTime) {
    StartMessage message;
    ASSERT_TRUE(decodeStart(START_BYTES, sizeof(START_BYTES), &message));
    EXPECT_EQ(message.team, Team::Blue);
    EXPECT_EQ(message.elapsedMs, 85000u);

    uint8_t yellow[8];
    memcpy(yellow, START_BYTES, 8);
    yellow[2] = 2;
    ASSERT_TRUE(decodeStart(yellow, sizeof(yellow), &message));
    EXPECT_EQ(message.team, Team::Yellow);
}

TEST(DecodeStart, RefusesWrongSize) {
    uint8_t bytes[9] = {};
    memcpy(bytes, START_BYTES, 8);
    expectStartRefused(bytes, 0);
    expectStartRefused(bytes, 7);
    expectStartRefused(bytes, 9);
}

TEST(DecodeStart, RefusesWrongHeaderOrTeam) {
    const int badBytes[][2] = {{0, 0}, {0, 2}, {1, 1}, {1, 3}, {2, 0}, {2, 3}}; // index, value
    for (const auto& bad : badBytes) {
        SCOPED_TRACE(testing::Message() << "byte " << bad[0] << " = " << bad[1]);
        uint8_t bytes[8];
        memcpy(bytes, START_BYTES, 8);
        bytes[bad[0]] = bad[1];
        expectStartRefused(bytes, 8);
    }
}

TEST(DecodeTable, ReadsEveryFieldAtItsPlace) {
    const std::vector<uint8_t> bytes = makeFullTable();
    TableMessage message;
    ASSERT_TRUE(decodeTable(bytes.data(), bytes.size(), &message));
    EXPECT_EQ(message.allyMainRobotCount, 1);
    EXPECT_EQ(message.allyPamiCount, 3);
    EXPECT_EQ(message.opponentCount, 1);
    EXPECT_EQ(message.stoneCount, 30);
    EXPECT_EQ(message.allyMainRobots[0].x, 1);
    EXPECT_EQ(message.allyMainRobots[0].y, 2);
    EXPECT_EQ(message.allyPamis[0].x, 3);
    EXPECT_EQ(message.allyPamis[2].y, 8);
    EXPECT_EQ(message.opponents[0].x, 9);
    EXPECT_EQ(message.opponents[0].y, 10);
    EXPECT_EQ(message.stones[0].pose.x, 11);
    EXPECT_EQ(message.stones[0].pose.y, 12);
    EXPECT_EQ(message.stones[0].pose.theta, 13);
    EXPECT_EQ(message.stones[0].length, 14);
    EXPECT_EQ(message.stones[0].width, 15);
    EXPECT_EQ(message.stones[29].width, 160);
}

TEST(DecodeTable, RefusesWrongSize) {
    for (size_t size : {size_t{0}, FIRST_FLOAT, TABLE_BYTES - 1, TABLE_BYTES + 1}) {
        SCOPED_TRACE(size);
        std::vector<uint8_t> bytes = makeFullTable();
        bytes.resize(size);
        expectTableRefused(bytes);
    }
}

// Each count is one more than its list holds
TEST(DecodeTable, RefusesWrongHeaderOrCount) {
    const int badBytes[][2] = {{0, 0}, {0, 2}, {1, 1}, {1, 2}, {2, 2}, {3, 4}, {4, 2}, {5, 31}, {5, 255}};
    for (const auto& bad : badBytes) {
        SCOPED_TRACE(testing::Message() << "byte " << bad[0] << " = " << bad[1]);
        std::vector<uint8_t> bytes = makeFullTable();
        bytes[bad[0]] = bad[1];
        expectTableRefused(bytes);
    }
}

TEST(DecodeTable, RefusesAnyNumberThatIsNotFinite) {
    for (size_t i = FIRST_FLOAT; i < TABLE_BYTES; i += 4) {
        for (float bad : {NAN, INFINITY, -INFINITY}) {
            SCOPED_TRACE(testing::Message() << bad << " at byte " << i);
            std::vector<uint8_t> bytes = makeFullTable();
            putFloat(bytes.data(), i, bad);
            expectTableRefused(bytes);
        }
    }
}

// The mast may leave anything in the entries it doesn't use
TEST(DecodeTable, IgnoresGarbageAfterTheCounts) {
    std::vector<uint8_t> bytes(TABLE_BYTES, 0xFF); // every float is a NaN
    const uint8_t header[6] = {1, 3, 0, 1, 0, 1};
    memcpy(bytes.data(), header, sizeof(header));
    const size_t firstPami = 16;
    const size_t firstStone = 48;
    for (size_t i = 0; i < 2; i++) {
        putFloat(bytes.data(), firstPami + 4 * i, 100);
    }
    for (size_t i = 0; i < 5; i++) {
        putFloat(bytes.data(), firstStone + 4 * i, 200);
    }
    TableMessage message;
    ASSERT_TRUE(decodeTable(bytes.data(), bytes.size(), &message));

    TableState table;
    publishTable(message, table);
    std::vector<Square> squares;
    std::vector<Stone> stones;
    ASSERT_TRUE(table.allies.mainRobots.get(&squares, MAX_AGE));
    EXPECT_TRUE(squares.empty());
    ASSERT_TRUE(table.opponents.fromMast.get(&squares, MAX_AGE));
    EXPECT_TRUE(squares.empty());
    ASSERT_TRUE(table.allies.pamis.get(&squares, MAX_AGE));
    ASSERT_EQ(squares.size(), 1u);
    EXPECT_EQ(squares[0].center.x, 100);
    ASSERT_TRUE(table.stones.get(&stones, MAX_AGE));
    ASSERT_EQ(stones.size(), 1u);
    EXPECT_EQ(stones[0].center.x, 200);
}

TEST(PublishTable, FillsEachListWithItsSizes) {
    const std::vector<uint8_t> bytes = makeFullTable();
    TableMessage message;
    ASSERT_TRUE(decodeTable(bytes.data(), bytes.size(), &message));
    TableState table;
    publishTable(message, table);

    std::vector<Square> mainRobots;
    ASSERT_TRUE(table.allies.mainRobots.get(&mainRobots, MAX_AGE));
    ASSERT_EQ(mainRobots.size(), 1u);
    EXPECT_EQ(mainRobots[0].center.x, 1);
    EXPECT_EQ(mainRobots[0].center.y, 2);
    EXPECT_EQ(mainRobots[0].length, MAIN_ROBOT_LENGTH);

    std::vector<Square> pamis;
    ASSERT_TRUE(table.allies.pamis.get(&pamis, MAX_AGE));
    ASSERT_EQ(pamis.size(), 3u);
    EXPECT_EQ(pamis[0].center.x, 3);
    EXPECT_EQ(pamis[2].center.y, 8);
    EXPECT_EQ(pamis[2].length, PAMI_LENGTH);

    std::vector<Square> opponents;
    ASSERT_TRUE(table.opponents.fromMast.get(&opponents, MAX_AGE));
    ASSERT_EQ(opponents.size(), 1u);
    EXPECT_EQ(opponents[0].center.x, 9);
    EXPECT_EQ(opponents[0].center.y, 10);
    EXPECT_EQ(opponents[0].length, MAIN_ROBOT_LENGTH);

    std::vector<Stone> stones;
    ASSERT_TRUE(table.stones.get(&stones, MAX_AGE));
    ASSERT_EQ(stones.size(), 30u);
    EXPECT_EQ(stones[0].center.x, 11);
    EXPECT_EQ(stones[0].center.y, 12);
    EXPECT_EQ(stones[0].theta, 13);
    EXPECT_EQ(stones[0].length, 14);
    EXPECT_EQ(stones[0].width, 15);
    EXPECT_EQ(stones[29].width, 160);
}

TEST(PublishTable, LeavesTheLidarListAlone) {
    TableState table;
    table.opponents.fromLidar.set({{{500, 0}, 100}});
    publishTable(TableMessage{}, table);
    std::vector<Square> fromLidar;
    ASSERT_TRUE(table.opponents.fromLidar.get(&fromLidar));
    EXPECT_EQ(fromLidar.size(), 1u);
}

// An empty list is news too: the robot left, the stones were taken
TEST(PublishTable, EmptyTableReplacesTheOldOne) {
    const std::vector<uint8_t> bytes = makeFullTable();
    TableMessage message;
    ASSERT_TRUE(decodeTable(bytes.data(), bytes.size(), &message));
    TableState table;
    publishTable(message, table);
    publishTable(TableMessage{}, table);

    std::vector<Square> squares;
    std::vector<Stone> stones;
    ASSERT_TRUE(table.allies.mainRobots.get(&squares, MAX_AGE));
    EXPECT_TRUE(squares.empty());
    ASSERT_TRUE(table.allies.pamis.get(&squares, MAX_AGE));
    EXPECT_TRUE(squares.empty());
    ASSERT_TRUE(table.opponents.fromMast.get(&squares, MAX_AGE));
    EXPECT_TRUE(squares.empty());
    ASSERT_TRUE(table.stones.get(&stones, MAX_AGE));
    EXPECT_TRUE(stones.empty());
}
