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

    // With the quality bits of a real measurement
    ASSERT_TRUE(decodeNode(node(0xFD, 359.5f, 12000), point));
    EXPECT_FLOAT_EQ(point.angle, 359.5f);
    EXPECT_FLOAT_EQ(point.distance, 12000);
    EXPECT_TRUE(point.newScan);
}

TEST(DecodeNode, RejectsMisalignedData) {
    LidarPoint point;
    EXPECT_FALSE(decodeNode(node(0x0, 90, 300), point));
    EXPECT_FALSE(decodeNode(node(0x3, 90, 300), point));
    EXPECT_FALSE(decodeNode(node(0xFC, 90, 300), point));
    ResponseDataNode noCheckBit = node(0x1, 90, 300);
    noCheckBit.angle &= ~1;
    EXPECT_FALSE(decodeNode(noCheckBit, point));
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

// Of an opposing PAMI and of a main robot, when they are round
constexpr float PAMI_CIRCLE = 111;
constexpr float MAIN_ROBOT_CIRCLE = 223;
constexpr float ACCURACY = 30; // mm
constexpr int POINTS_PER_SCAN = 500;
constexpr float RARE = 0.05f; // share of the rotations where the noise may win

// What the pathfinding and the emergency stop need
constexpr float CENTER_TOLERANCE = 100;
constexpr float SIDE_TOLERANCE = 50;
constexpr float LENGTH_TOLERANCE = 60;
// Closer, the lidar can't see the full width of a big robot
constexpr float SIZE_CHECKED_FROM = 500;
// Farther, the points are too far apart to measure a width
constexpr float LENGTH_CHECKED_UP_TO = 1600;

// Anything standing around: an object on the table, or a person beyond it
struct Object {
        float x;
        float y;
        float size; // radius of a circle, side of a square
        bool isSquare;
        float angle; // of a square, rad
};

static Object circle(float x, float y, float radius) {
    return {x, y, radius, false, 0};
}

static Object square(float x, float y, float side, float angle) {
    return {x, y, side, true, angle};
}

// (x, y) in the frame of a square turned by angle
static Point rotate(float x, float y, float angle) {
    return {x * std::cos(angle) + y * std::sin(angle), y * std::cos(angle) - x * std::sin(angle)};
}

// Distance along the ray (unit vector dx, dy) to the circle, INFINITY if it misses
static float rayToCircle(const Pose& lidar, float dx, float dy, const Object& object) {
    float toX = object.x - lidar.x;
    float toY = object.y - lidar.y;
    float along = toX * dx + toY * dy;
    float aside = toX * dy - toY * dx;
    float inside = object.size * object.size - aside * aside;
    if (along < 0 || inside < 0) {
        return INFINITY;
    }
    return along - std::sqrt(inside);
}

static float rayToSquare(const Pose& lidar, float dx, float dy, const Object& object) {
    Point start = rotate(lidar.x - object.x, lidar.y - object.y, object.angle);
    Point ray = rotate(dx, dy, object.angle);
    float half = object.size / 2;
    float x1 = (-half - start.x) / ray.x;
    float x2 = (half - start.x) / ray.x;
    float y1 = (-half - start.y) / ray.y;
    float y2 = (half - start.y) / ray.y;
    float enter = std::max(std::min(x1, x2), std::min(y1, y2));
    float leave = std::min(std::max(x1, x2), std::max(y1, y2));
    if (enter < 0 || enter > leave) {
        return INFINITY;
    }
    return enter;
}

static float rayTo(const Pose& lidar, float dx, float dy, const Object& object) {
    if (object.isSquare) {
        return rayToSquare(lidar, dx, dy, object);
    }
    return rayToCircle(lidar, dx, dy, object);
}

// Distance along the ray to the walls of a room, margin mm beyond the table border
static float rayToWall(const Pose& lidar, float dx, float dy, float margin) {
    float wallX = std::copysign(TABLE_HALF_WIDTH + margin, dx);
    float wallY = std::copysign(TABLE_HALF_LENGTH + margin, dy);
    return std::min((wallX - lidar.x) / dx, (wallY - lidar.y) / dy);
}

struct Scan {
        Pose lidar;
        std::vector<Object> objects;
        float wallMargin = INFINITY; // INFINITY: nothing answers beyond the table
        int count = POINTS_PER_SCAN;
        int seed = 1;
        float missing = 0; // share of the points that get no answer
};

// Direction of the i-th point: clockwise from straight ahead
static float rayAngle(const Scan& scan, int i) {
    return scan.lidar.theta - i * 360.0f / scan.count * DEG_TO_RAD;
}

static float closestHit(const Scan& scan, float dx, float dy) {
    float distance = INFINITY;
    if (std::isfinite(scan.wallMargin)) {
        distance = rayToWall(scan.lidar, dx, dy, scan.wallMargin);
    }
    for (const Object& object : scan.objects) {
        distance = std::min(distance, rayTo(scan.lidar, dx, dy, object));
    }
    return distance;
}

// The points of one rotation. Directions with no answer are left out.
static std::vector<Point> measure(const Scan& scan) {
    std::mt19937 random(scan.seed);
    std::uniform_real_distribution<float> error(-ACCURACY, ACCURACY);
    std::uniform_real_distribution<float> chance(0, 1);
    std::vector<Point> points;
    for (int i = 0; i < scan.count; i++) {
        float dx = std::cos(rayAngle(scan, i));
        float dy = std::sin(rayAngle(scan, i));
        float distance = closestHit(scan, dx, dy);
        if (!std::isfinite(distance) || chance(random) < scan.missing) {
            continue;
        }
        distance += error(random);
        points.push_back({scan.lidar.x + distance * dx, scan.lidar.y + distance * dy});
    }
    return points;
}

static Point position(const Pose& lidar) {
    return {lidar.x, lidar.y};
}

static float distanceBetween(Point a, Point b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

// From the center to the farthest point of the outline
static float reach(const Object& object) {
    if (object.isSquare) {
        return object.size * std::sqrt(2.0f) / 2;
    }
    return object.size;
}

static float distanceToOutline(Point from, const Object& object) {
    if (!object.isSquare) {
        return distanceBetween(from, {object.x, object.y}) - object.size;
    }
    Point local = rotate(from.x - object.x, from.y - object.y, object.angle);
    float half = object.size / 2;
    return distanceBetween(local, {std::clamp(local.x, -half, half), std::clamp(local.y, -half, half)});
}

// Distance to the closest point of the object that no other one hides
static float distanceToVisible(const Scan& scan, const Object& object) {
    float closest = INFINITY;
    for (int i = 0; i < scan.count; i++) {
        float dx = std::cos(rayAngle(scan, i));
        float dy = std::sin(rayAngle(scan, i));
        float distance = rayTo(scan.lidar, dx, dy, object);
        if (distance <= closestHit(scan, dx, dy)) {
            closest = std::min(closest, distance);
        }
    }
    return closest;
}

// Where the emergency stop believes the object begins
static float nearSide(Point lidar, const Robot& found) {
    return distanceBetween(lidar, found.center) - found.length / 2;
}

static bool isOn(const Robot& found, const Object& object) {
    return distanceBetween(found.center, {object.x, object.y}) <= reach(object) + CENTER_TOLERANCE;
}

// found against a fully visible object
static bool isAccurate(const Robot& found, const Object& object, Point lidar) {
    float distance = distanceBetween(lidar, {object.x, object.y});
    if (std::fabs(nearSide(lidar, found) - distanceToOutline(lidar, object)) > SIDE_TOLERANCE) {
        return false;
    }
    if (distance >= SIZE_CHECKED_FROM && distanceBetween(found.center, {object.x, object.y}) > CENTER_TOLERANCE) {
        return false;
    }
    if (distance < SIZE_CHECKED_FROM || distance > LENGTH_CHECKED_UP_TO) {
        return true;
    }
    float narrowest = object.isSquare ? object.size : 2 * object.size;
    float widest = 2 * reach(object);
    return found.length >= narrowest - LENGTH_TOLERANCE && found.length <= widest + LENGTH_TOLERANCE;
}

// Exactly one square on each object, accurate, and no other one
static testing::AssertionResult findsOnly(const std::vector<Object>& objects, const std::vector<Point>& points, Point lidar) {
    std::vector<Robot> found = findObjects(points, lidar);
    if (found.size() != objects.size()) {
        return testing::AssertionFailure() << found.size() << " objects found instead of " << objects.size();
    }
    for (const Object& object : objects) {
        auto one = std::find_if(found.begin(), found.end(), [&](const Robot& square) { return isOn(square, object); });
        if (one == found.end() || !isAccurate(*one, object, lidar)) {
            return testing::AssertionFailure() << "object at " << object.x << ", " << object.y << " missed or not accurate";
        }
    }
    return testing::AssertionSuccess();
}

static inline testing::AssertionResult findsAll(const Scan& scan) {
    return findsOnly(scan.objects, measure(scan), position(scan.lidar));
}

// front is accurate. back shows as one or two squares, the closest one at its closest visible side.
static void expectPartlyHidden(const Pose& lidar, const Object& front, const Object& back) {
    Scan scan = {lidar, {front, back}, 500};
    std::vector<Robot> found = findObjects(measure(scan), position(lidar));
    int fronts = 0;
    int backs = 0;
    float backSide = INFINITY;
    for (const Robot& one : found) {
        if (isOn(one, front)) {
            EXPECT_TRUE(isAccurate(one, front, position(lidar)));
            fronts++;
        } else {
            backSide = std::min(backSide, nearSide(position(lidar), one));
            backs++;
        }
    }
    EXPECT_EQ(fronts, 1);
    EXPECT_GE(backs, 1);
    EXPECT_LE(backs, 2);
    EXPECT_NEAR(backSide, distanceToVisible(scan, back), SIDE_TOLERANCE);
}

TEST(FindObjects, NoPoints) {
    EXPECT_TRUE(findObjects({}, {0, 0}).empty());
}

// Walls all around, from the middle and from a corner
TEST(FindObjects, EmptyTableGivesNothing) {
    for (float margin : {0.0f, 100.0f, 500.0f, 3000.0f}) {
        SCOPED_TRACE(margin);
        EXPECT_TRUE(findsAll({{0, 0, 0}, {}, margin}));
        EXPECT_TRUE(findsAll({{850, -1350, 2}, {}, margin}));
    }
}

// Both sizes, every orientation, near and farther, seen from a point away from the table center
TEST(FindObjects, SquareAtAnyAngle) {
    Pose lidar = {-600, -1000, 2};
    int rotations = 0;
    int misses = 0;
    for (float side : {PAMI_LENGTH, MAIN_ROBOT_LENGTH}) {
        for (float distance : {550.0f, 1000.0f, 1500.0f}) {
            for (int degrees = 0; degrees < 90; degrees += 15) {
                SCOPED_TRACE(testing::Message() << side << " mm side, at " << distance << ", turned " << degrees);
                Object object =
                    square(lidar.x + 0.6f * distance, lidar.y + 0.8f * distance, side, degrees * DEG_TO_RAD);
                for (int seed = 0; seed < 20; seed++) {
                    rotations++;
                    misses += !findsAll({lidar, {object}, 500, POINTS_PER_SCAN, seed, 0.05f});
                }
            }
        }
    }
    EXPECT_LE(misses, RARE * rotations);
}

// Closer than the pathfinding cares about, but the emergency stop does
TEST(FindObjects, VeryCloseRobot) {
    for (int degrees = 0; degrees < 90; degrees += 15) {
        SCOPED_TRACE(degrees);
        EXPECT_TRUE(findsAll({{400, -700, 1}, {square(750, -700, MAIN_ROBOT_LENGTH, degrees * DEG_TO_RAD)}, 500}));
        EXPECT_TRUE(findsAll({{0, 0, degrees * DEG_TO_RAD}, {circle(300, 0, MAIN_ROBOT_CIRCLE)}, 500}));
    }
}

// Dead ahead is where the rotation starts and ends: the object is split between both ends of the list
TEST(FindObjects, ObjectAheadIsOnlyOne) {
    for (float offset : {-0.3f, -0.1f, 0.0f, 0.1f, 0.3f}) { // rad between the heading and the object
        SCOPED_TRACE(offset);
        for (const Object& object : {circle(600, 0, PAMI_CIRCLE), square(600, 0, MAIN_ROBOT_LENGTH, 0.6f)}) {
            EXPECT_TRUE(findsAll({{0, 0, offset}, {object}, 500}));
            EXPECT_TRUE(findsAll({{0, 0, offset}, {object}}));
        }
    }
}

// Across the table: a few points only, far from each other and noisy
TEST(FindObjects, FarPami) {
    int rotations = 0;
    int misses = 0;
    for (const Object& object : {circle(650, 1150, PAMI_CIRCLE), square(650, 1150, PAMI_LENGTH, 0.3f)}) {
        for (int count : {417, 500, 625}) {
            for (int seed = 0; seed < 20; seed++) {
                rotations++;
                misses += !findsAll({{-700, -1250, 1}, {object}, 500, count, seed});
            }
        }
    }
    EXPECT_LE(misses, RARE * rotations);
}

TEST(FindObjects, SeveralObjectsAllAround) {
    std::vector<Object> objects = {
        circle(600, 0, PAMI_CIRCLE),            // ahead
        square(0, 800, MAIN_ROBOT_LENGTH, 0.8f),       // left
        square(-600, -200, PAMI_LENGTH, 0.2f),    // behind
        circle(100, -1100, MAIN_ROBOT_CIRCLE)        // right
    };
    constexpr int SEEDS = 300;
    int misses = 0;
    for (int seed = 0; seed < SEEDS; seed++) {
        SCOPED_TRACE(seed);
        misses += !findsAll({{0, 0, 0}, objects, 500, POINTS_PER_SCAN, seed});
        misses += !findsAll({{0, 0, 0}, objects, INFINITY, POINTS_PER_SCAN, seed});
    }
    EXPECT_LE(misses, RARE * 2 * SEEDS);
}

// 200 mm of free space between them, at the same range
TEST(FindObjects, NeighboursAreTwoObjects) {
    std::vector<Object> pamis = {circle(600, 211, PAMI_CIRCLE), circle(600, -211, PAMI_CIRCLE)};
    std::vector<Object> robots = {square(700, 275, MAIN_ROBOT_LENGTH, 0), square(700, -275, MAIN_ROBOT_LENGTH, 0)};
    constexpr int SEEDS = 300;
    int misses = 0;
    for (int seed = 0; seed < SEEDS; seed++) {
        misses += !findsAll({{0, 0, 0}, pamis, 500, POINTS_PER_SCAN, seed});
        misses += !findsAll({{0, 0, 1}, robots, 500, POINTS_PER_SCAN, seed});
    }
    EXPECT_LE(misses, RARE * 2 * SEEDS);
}

// A PAMI in front of a main robot: beside it, then in the middle, where the robot shows on both sides
TEST(FindObjects, ObjectPartlyHiddenByAnother) {
    expectPartlyHidden({0, 0, 0}, circle(350, 0, PAMI_CIRCLE), circle(700, 250, MAIN_ROBOT_CIRCLE));
    expectPartlyHidden({0, 0, 0}, square(350, 0, PAMI_LENGTH, 0), square(750, 250, MAIN_ROBOT_LENGTH, 0));
    expectPartlyHidden({-600, 0, 1}, circle(0, 0, PAMI_CIRCLE), circle(350, 0, MAIN_ROBOT_CIRCLE));
}

TEST(FindObjects, LonePointsAreNoise) {
    EXPECT_TRUE(findsOnly({}, {{300, 0}}, {0, 0}));
    EXPECT_TRUE(findsOnly({}, {{300, 0}, {300, -4}}, {0, 0}));
    EXPECT_TRUE(findsOnly({}, {{300, 0}, {-500, 200}, {0, -700}}, {0, 0}));
    // From 3 points on, it is something
    EXPECT_EQ(findObjects(std::vector<Point>{{300, 0}, {300, -4}, {300, -8}}, {0, 0}).size(), 1u);
}

TEST(FindObjects, PointsAllAroundTheLidar) {
    std::vector<Robot> found = findObjects(std::vector<Point>{{65, 0}, {0, 65}, {-65, 0}, {0, -65}}, {0, 0});
    ASSERT_EQ(found.size(), 1u);
    EXPECT_TRUE(std::isfinite(found[0].center.x));
    EXPECT_TRUE(std::isfinite(found[0].center.y));
}

// findObjects needs the points in the order they were read
TEST(Drop, KeepsTheOrder) {
    std::vector<Point> points = {{0, 0}, {500, 0}, {1, 0}, {0, 700}, {2, 0}, {3, 0}};
    std::span<Point> left = dropStones(points, {{{500, 0}, 0, 100, 100}});
    left = dropRobots(left, {{{0, 700}, 100}});
    ASSERT_EQ(left.size(), 4u);
    for (size_t i = 0; i < left.size(); i++) {
        EXPECT_EQ(left[i].x, i);
    }
}
