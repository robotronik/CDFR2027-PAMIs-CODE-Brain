#include "lidar/scan.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>

constexpr float DEG_TO_RAD = M_PI / 180;

// angle in degrees, distance in mm, as the lidar encodes them
static ResponseDataNode node(uint8_t sync, float angle, float distance) {
    ResponseDataNode n;
    n.syncAndQuality = sync;
    n.angle = ((uint16_t)(angle * 64) << 1) | 1;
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
    EXPECT_FLOAT_EQ(point.distance, 0);
    EXPECT_FALSE(point.newScan);
}

// The quality bits are set on real measurements, angles and ranges use all their bits
TEST(DecodeNode, QualityAndLargeValues) {
    LidarPoint point;
    ASSERT_TRUE(decodeNode(node(0xFD, 359.5f, 12000), point));
    EXPECT_FLOAT_EQ(point.angle, 359.5f);
    EXPECT_FLOAT_EQ(point.distance, 12000);
    EXPECT_TRUE(point.newScan);

    ASSERT_TRUE(decodeNode(node(0xFE, 180, 50), point));
    EXPECT_FALSE(point.newScan);
}

TEST(DecodeNode, RejectsBadSyncBits) {
    LidarPoint point;
    EXPECT_FALSE(decodeNode(node(0x0, 90, 300), point));
    EXPECT_FALSE(decodeNode(node(0x3, 90, 300), point));
    EXPECT_FALSE(decodeNode(node(0xFC, 90, 300), point));
}

TEST(DecodeNode, RejectsMissingCheckBit) {
    ResponseDataNode n = node(0x1, 90, 300);
    n.angle &= ~1;
    LidarPoint point;
    EXPECT_FALSE(decodeNode(n, point));
}

static void expectAt(Point point, float x, float y) {
    EXPECT_NEAR(point.x, x, 0.1);
    EXPECT_NEAR(point.y, y, 0.1);
}

TEST(ToTable, AnglesAreClockwise) {
    Pose origin = {0, 0, 0};
    expectAt(toTable({0, 300, false}, origin), 300, 0);
    expectAt(toTable({90, 300, false}, origin), 0, -300);
    expectAt(toTable({180, 300, false}, origin), -300, 0);
    expectAt(toTable({270, 300, false}, origin), 0, 300);
}

TEST(ToTable, RobotPose) {
    Pose pose = {100, 200, (float)M_PI / 2}; // facing +y
    expectAt(toTable({0, 300, false}, pose), 100, 500);
    expectAt(toTable({90, 300, false}, pose), 400, 200);
    expectAt(toTable({90, 300, false}, {-500, -800, -(float)M_PI / 2}), -800, -800);
}

// --- A simulated lidar rotation ---

constexpr float PAMI_RADIUS = 111;
constexpr float ROBOT_RADIUS = 223;
constexpr float ACCURACY = 30; // mm
constexpr int POINTS_PER_SCAN = 500;

// Anything standing around: an object on the table, or a person beyond it
struct Circle {
        float x;
        float y;
        float radius;
};

// Distance along the ray (unit vector dx, dy) to the circle, INFINITY if it misses
static float rayToCircle(const Pose& lidar, float dx, float dy, const Circle& circle) {
    float toX = circle.x - lidar.x;
    float toY = circle.y - lidar.y;
    float along = toX * dx + toY * dy;
    float aside = toX * dy - toY * dx;
    float inside = circle.radius * circle.radius - aside * aside;
    if (along < 0 || inside < 0) {
        return INFINITY;
    }
    return along - std::sqrt(inside);
}

// Distance along the ray to the walls of a room, margin mm beyond the table border
static float rayToWall(const Pose& lidar, float dx, float dy, float margin) {
    float wallX = std::copysign(TABLE_HALF_WIDTH + margin, dx);
    float wallY = std::copysign(TABLE_HALF_LENGTH + margin, dy);
    return std::min((wallX - lidar.x) / dx, (wallY - lidar.y) / dy);
}

struct Scan {
        Pose lidar;
        std::vector<Circle> circles;
        float wallMargin = INFINITY; // INFINITY: nothing answers beyond the table
        int count = POINTS_PER_SCAN;
        int seed = 1;
};

// The points of one rotation, clockwise from straight ahead. Directions with no answer are left out.
static std::vector<Point> measure(const Scan& scan) {
    std::mt19937 random(scan.seed);
    std::uniform_real_distribution<float> error(-ACCURACY, ACCURACY);
    std::vector<Point> points;
    for (int i = 0; i < scan.count; i++) {
        float angle = scan.lidar.theta - i * 360.0f / scan.count * DEG_TO_RAD;
        float dx = std::cos(angle);
        float dy = std::sin(angle);
        float distance = INFINITY;
        if (std::isfinite(scan.wallMargin)) {
            distance = rayToWall(scan.lidar, dx, dy, scan.wallMargin);
        }
        for (const Circle& circle : scan.circles) {
            distance = std::min(distance, rayToCircle(scan.lidar, dx, dy, circle));
        }
        if (!std::isfinite(distance)) {
            continue;
        }
        distance += error(random);
        points.push_back({scan.lidar.x + distance * dx, scan.lidar.y + distance * dy});
    }
    return points;
}

static bool isOn(Point point, const Circle& circle) {
    return std::hypot(point.x - circle.x, point.y - circle.y) <= circle.radius + ACCURACY;
}

static int countOn(const std::vector<Point>& found, const Circle& circle) {
    return std::count_if(found.begin(), found.end(), [&](Point point) { return isOn(point, circle); });
}

// Exactly one position on each object, and no other position
static void expectObjects(const std::vector<Point>& points, const std::vector<Circle>& objects) {
    std::vector<Point> found = findObjects(points);
    EXPECT_EQ(found.size(), objects.size());
    for (const Circle& object : objects) {
        EXPECT_EQ(countOn(found, object), 1) << "object at " << object.x << ", " << object.y;
    }
    for (Point point : found) {
        bool isExpected = std::any_of(objects.begin(), objects.end(),
                                      [&](const Circle& object) { return isOn(point, object); });
        EXPECT_TRUE(isExpected) << "nothing at " << point.x << ", " << point.y;
    }
}

TEST(FindObjects, NoPoints) {
    EXPECT_TRUE(findObjects({}).empty());
}

// Walls all around, from the middle and from a corner
TEST(FindObjects, EmptyTableGivesNothing) {
    for (float margin : {100.0f, 500.0f, 3000.0f}) {
        SCOPED_TRACE(margin);
        expectObjects(measure({{0, 0, 0}, {}, margin}), {});
        expectObjects(measure({{850, -1350, 2}, {}, margin}), {});
    }
}

TEST(FindObjects, PeopleAroundTheTableAreIgnored) {
    Circle legLeft = {-1150, 100, 80};
    Circle legRight = {-1150, 320, 80};
    Circle referee = {200, 1800, 200};
    Circle object = {-600, 200, PAMI_RADIUS};
    expectObjects(measure({{-700, 700, 1}, {legLeft, legRight, referee, object}}), {object});
}

// Dead ahead is where the rotation starts and ends: the object is split between both ends of the list
TEST(FindObjects, ObjectAheadIsOnlyOne) {
    for (float offset : {-0.3f, -0.1f, 0.0f, 0.1f, 0.3f}) { // rad between the heading and the object
        SCOPED_TRACE(offset);
        Circle object = {400, 0, PAMI_RADIUS};
        expectObjects(measure({{0, 0, offset}, {object}, 500}), {object});
        expectObjects(measure({{0, 0, offset}, {object}}), {object});
    }
}

TEST(FindObjects, ObjectAtAnyBearing) {
    Circle object = {300, 200, PAMI_RADIUS};
    for (int degrees = 0; degrees < 360; degrees += 15) {
        SCOPED_TRACE(degrees);
        expectObjects(measure({{-200, -100, degrees * DEG_TO_RAD}, {object}, 500}), {object});
    }
}

// Seen under a wide angle: many points, far apart in range on the sides
TEST(FindObjects, VeryCloseMainRobot) {
    Circle object = {300, 0, ROBOT_RADIUS};
    for (float heading : {0.0f, 1.5f, 3.14f, -1.5f}) {
        SCOPED_TRACE(heading);
        expectObjects(measure({{0, 0, heading}, {object}, 500}), {object});
    }
}

// Across the table: a few points only, far from each other and noisy
TEST(FindObjects, FarPami) {
    Circle object = {700, 1250, PAMI_RADIUS};
    for (int count : {417, 500, 625}) {
        for (int seed = 0; seed < 20; seed++) {
            SCOPED_TRACE(testing::Message() << count << " points, seed " << seed);
            expectObjects(measure({{-700, -1250, 1}, {object}, 500, count, seed}), {object});
        }
    }
}

TEST(FindObjects, SeveralObjectsAllAround) {
    std::vector<Circle> objects = {
        {500, 0, PAMI_RADIUS},     // ahead
        {0, 800, ROBOT_RADIUS},    // left
        {-600, -200, PAMI_RADIUS}, // behind
        {100, -1100, ROBOT_RADIUS} // right
    };
    for (int seed = 0; seed < 20; seed++) {
        SCOPED_TRACE(seed);
        expectObjects(measure({{0, 0, 0}, objects, 500, POINTS_PER_SCAN, seed}), objects);
        expectObjects(measure({{0, 0, 0}, objects, INFINITY, POINTS_PER_SCAN, seed}), objects);
    }
}

// 200 mm of free space between them, at the same range
TEST(FindObjects, NeighboursAreTwoObjects) {
    std::vector<Circle> objects = {{600, 211, PAMI_RADIUS}, {600, -211, PAMI_RADIUS}};
    expectObjects(measure({{0, 0, 0}, objects, 500}), objects);
    expectObjects(measure({{0, 0, 2}, objects}), objects);
}

// Their outlines touch as seen by the lidar, but not their ranges
TEST(FindObjects, ObjectPartlyHiddenByAnother) {
    std::vector<Circle> objects = {{350, 0, PAMI_RADIUS}, {700, 250, ROBOT_RADIUS}};
    expectObjects(measure({{0, 0, 0}, objects, 500}), objects);
}

// A PAMI in front of a main robot, which shows on both sides of it. One or two positions for the hidden one are accepted.
TEST(FindObjects, ObjectInTheMiddleOfAnother) {
    Circle front = {0, 0, PAMI_RADIUS};
    Circle back = {350, 0, ROBOT_RADIUS};
    std::vector<Point> found = findObjects(measure({{-600, 0, 1}, {front, back}, 500}));
    EXPECT_EQ(countOn(found, front), 1);
    EXPECT_GE(countOn(found, back), 1);
    EXPECT_EQ(countOn(found, front) + countOn(found, back), (int)found.size());
}

// Dark or shiny spots give no answer
TEST(FindObjects, MissingPointsInsideAnObject) {
    Circle object = {400, 100, ROBOT_RADIUS};
    std::vector<Point> points = measure({{0, 0, 1}, {object}});
    ASSERT_GT(points.size(), 40u);
    points.erase(points.begin() + 30, points.begin() + 32);
    points.erase(points.begin() + 15);
    expectObjects(points, {object});
}

TEST(FindObjects, LonePointsAreNoise) {
    expectObjects({{300, 0}}, {});
    expectObjects({{300, 0}, {300, -4}}, {});
    expectObjects({{300, 0}, {-500, 200}, {0, -700}}, {});
}

// Stray reflections before and after the points of a real object
TEST(FindObjects, LonePointsBesideAnObject) {
    Circle object = {0, 600, PAMI_RADIUS};
    std::vector<Point> points = measure({{0, 0, 0}, {object}});
    points.insert(points.begin(), {{500, -100}, {500, -110}});
    points.push_back({-300, -300});
    expectObjects(points, {object});
}
