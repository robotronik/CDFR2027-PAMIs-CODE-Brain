#include "lidar/scan.hpp"

#include <gtest/gtest.h>

#include <cmath>

// angle in degrees, distance in mm, as the lidar encodes them
static ResponseDataNode node(uint8_t sync, float angle, float distance) {
    ResponseDataNode n;
    n.syncAndQuality = sync;
    n.angle = (uint16_t)(angle * 64) << 1 | 1;
    n.distance = (uint16_t)(distance * 4);
    return n;
}

TEST(DecodeNode, Converts) {
    LidarPoint point;
    ASSERT_TRUE(decodeNode(node(0x1, 90.5f, 300.25f), point));
    EXPECT_FLOAT_EQ(point.angle, 90.5f);
    EXPECT_FLOAT_EQ(point.distance, 300.25f);
    EXPECT_TRUE(point.newScan);

    ASSERT_TRUE(decodeNode(node(0x2, 0, 0), point));
    EXPECT_FALSE(point.newScan);
}

TEST(DecodeNode, RejectsBadSyncBits) {
    LidarPoint point;
    EXPECT_FALSE(decodeNode(node(0x0, 90, 300), point));
    EXPECT_FALSE(decodeNode(node(0x3, 90, 300), point));
}

TEST(DecodeNode, RejectsMissingCheckBit) {
    ResponseDataNode n = node(0x1, 90, 300);
    n.angle &= ~1;
    LidarPoint point;
    EXPECT_FALSE(decodeNode(n, point));
}

static const Pose ORIGIN = {0, 0, 0};

// count points one degree apart, from firstAngle, all at distance
static void addGlob(std::vector<LidarPoint>& points, float firstAngle, int count, float distance) {
    for (int i = 0; i < count; i++) {
        points.push_back({fmodf(firstAngle + i, 360), distance, false});
    }
}

TEST(FindObjects, NoPoints) {
    EXPECT_TRUE(findObjects({}, ORIGIN).empty());
}

// Also checks the last glob is published with no point after it
TEST(FindObjects, OneGlobAhead) {
    std::vector<LidarPoint> points;
    addGlob(points, 358, 5, 300);
    std::vector<Point> objects = findObjects(points, ORIGIN);
    ASSERT_EQ(objects.size(), 1u);
    EXPECT_NEAR(objects[0].x, 300, 1);
    EXPECT_NEAR(objects[0].y, 0, 1);
}

TEST(FindObjects, ClockwiseAngles) {
    std::vector<LidarPoint> points;
    addGlob(points, 88, 5, 300);
    std::vector<Point> objects = findObjects(points, ORIGIN);
    ASSERT_EQ(objects.size(), 1u);
    EXPECT_NEAR(objects[0].x, 0, 1);
    EXPECT_NEAR(objects[0].y, -300, 1);
}

TEST(FindObjects, RangeJumpSplits) {
    std::vector<LidarPoint> points;
    addGlob(points, 358, 5, 300);
    addGlob(points, 3, 5, 500);
    std::vector<Point> objects = findObjects(points, ORIGIN);
    ASSERT_EQ(objects.size(), 2u);
    EXPECT_NEAR(objects[0].x, 300, 5);
    EXPECT_NEAR(objects[1].x, 500, 10);
}

TEST(FindObjects, SmallGlobIsNoise) {
    std::vector<LidarPoint> points;
    addGlob(points, 0, 2, 300);
    addGlob(points, 2, 5, 600);
    std::vector<Point> objects = findObjects(points, ORIGIN);
    ASSERT_EQ(objects.size(), 1u);
    EXPECT_NEAR(objects[0].x, 600, 10);
}

TEST(FindObjects, OffTablePointEndsGlob) {
    std::vector<LidarPoint> points;
    addGlob(points, 0, 3, 300);
    addGlob(points, 3, 1, 2000); // past the table edge
    addGlob(points, 4, 3, 300);
    EXPECT_EQ(findObjects(points, ORIGIN).size(), 2u);
}

TEST(FindObjects, RobotPose) {
    std::vector<LidarPoint> points;
    addGlob(points, 358, 5, 300);
    std::vector<Point> objects = findObjects(points, {100, 200, (float)M_PI / 2});
    ASSERT_EQ(objects.size(), 1u);
    EXPECT_NEAR(objects[0].x, 100, 1);
    EXPECT_NEAR(objects[0].y, 500, 1);
}
