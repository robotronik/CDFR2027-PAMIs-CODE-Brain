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
constexpr float PAMI_SIDE = 175;
constexpr float ROBOT_SIDE = 350;
constexpr float ACCURACY = 30; // mm
constexpr int POINTS_PER_SCAN = 500;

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
static float nearSide(Point lidar, const Square& found) {
    return distanceBetween(lidar, found.center) - found.length / 2;
}

static bool isOn(const Square& found, const Object& object) {
    return distanceBetween(found.center, {object.x, object.y}) <= reach(object) + CENTER_TOLERANCE;
}

static int countOn(const std::vector<Square>& found, const Object& object) {
    return std::count_if(found.begin(), found.end(), [&](const Square& one) { return isOn(one, object); });
}

// found against a fully visible object
static void expectAccurate(const Square& found, const Object& object, Point lidar) {
    SCOPED_TRACE(testing::Message() << "object at " << object.x << ", " << object.y);
    float distance = distanceBetween(lidar, {object.x, object.y});
    EXPECT_NEAR(nearSide(lidar, found), distanceToOutline(lidar, object), SIDE_TOLERANCE);
    if (distance >= SIZE_CHECKED_FROM) {
        EXPECT_LE(distanceBetween(found.center, {object.x, object.y}), CENTER_TOLERANCE);
    }
    if (distance >= SIZE_CHECKED_FROM && distance <= LENGTH_CHECKED_UP_TO) {
        float narrowest = object.isSquare ? object.size : 2 * object.size;
        float widest = 2 * reach(object);
        EXPECT_GE(found.length, narrowest - LENGTH_TOLERANCE);
        EXPECT_LE(found.length, widest + LENGTH_TOLERANCE);
    }
}

// Exactly one square on each object, accurate, and no other one
static void expectObjects(const std::vector<Point>& points, Point lidar, const std::vector<Object>& objects) {
    std::vector<Square> found = findObjects(points, lidar);
    EXPECT_EQ(found.size(), objects.size());
    for (const Object& object : objects) {
        EXPECT_EQ(countOn(found, object), 1) << "object at " << object.x << ", " << object.y;
    }
    for (const Square& one : found) {
        auto object = std::find_if(objects.begin(), objects.end(), [&](const Object& o) { return isOn(one, o); });
        if (object == objects.end()) {
            ADD_FAILURE() << "nothing at " << one.center.x << ", " << one.center.y;
            continue;
        }
        expectAccurate(one, *object, lidar);
    }
}

// The objects of the scan are the ones expected
static void expectAll(const Scan& scan) {
    expectObjects(measure(scan), position(scan.lidar), scan.objects);
}

// front is accurate. back shows as one or two squares, the closest one at its closest visible side.
static void expectPartlyHidden(const Pose& lidar, const Object& front, const Object& back) {
    Scan scan = {lidar, {front, back}, 500};
    std::vector<Square> found = findObjects(measure(scan), position(lidar));
    int fronts = 0;
    int backs = 0;
    float backSide = INFINITY;
    for (const Square& one : found) {
        if (isOn(one, front)) {
            expectAccurate(one, front, position(lidar));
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
    for (float margin : {100.0f, 500.0f, 3000.0f}) {
        SCOPED_TRACE(margin);
        expectAll({{0, 0, 0}, {}, margin});
        expectAll({{850, -1350, 2}, {}, margin});
    }
}

TEST(FindObjects, PeopleAroundTheTableAreIgnored) {
    Object legLeft = circle(-1150, 100, 80);
    Object legRight = circle(-1150, 320, 80);
    Object referee = circle(200, 1800, 200);
    Object object = square(-550, 200, ROBOT_SIDE, 0.5f);
    Scan scan = {{-100, 700, 1}, {legLeft, legRight, referee, object}};
    expectObjects(measure(scan), position(scan.lidar), {object});
}

// Both sizes, every orientation, near and farther, seen from away of the table center
TEST(FindObjects, SquareAtAnyAngle) {
    Pose lidar = {-600, -1000, 2};
    for (float side : {PAMI_SIDE, ROBOT_SIDE}) {
        for (float distance : {550.0f, 1000.0f, 1500.0f}) {
            for (int degrees = 0; degrees < 90; degrees += 15) {
                SCOPED_TRACE(testing::Message() << side << " mm side, at " << distance << ", turned " << degrees);
                Object object =
                    square(lidar.x + 0.6f * distance, lidar.y + 0.8f * distance, side, degrees * DEG_TO_RAD);
                expectAll({lidar, {object}, 500, POINTS_PER_SCAN, degrees, 0.05f});
            }
        }
    }
}

// Closer than the pathfinding cares about, but the emergency stop does
TEST(FindObjects, VeryCloseSquareRobot) {
    for (int degrees = 0; degrees < 90; degrees += 15) {
        SCOPED_TRACE(degrees);
        expectAll({{400, -700, 1}, {square(750, -700, ROBOT_SIDE, degrees * DEG_TO_RAD)}, 500});
    }
}

// Dead ahead is where the rotation starts and ends: the object is split between both ends of the list
TEST(FindObjects, ObjectAheadIsOnlyOne) {
    for (float offset : {-0.3f, -0.1f, 0.0f, 0.1f, 0.3f}) { // rad between the heading and the object
        SCOPED_TRACE(offset);
        for (const Object& object : {circle(600, 0, PAMI_RADIUS), square(600, 0, ROBOT_SIDE, 0.6f)}) {
            expectAll({{0, 0, offset}, {object}, 500});
            expectAll({{0, 0, offset}, {object}});
        }
    }
}

TEST(FindObjects, ObjectAtAnyBearing) {
    Object object = square(300, 200, PAMI_SIDE, 0.4f);
    for (int degrees = 0; degrees < 360; degrees += 15) {
        SCOPED_TRACE(degrees);
        expectAll({{-200, -100, degrees * DEG_TO_RAD}, {object}, 500});
    }
}

// Seen under a wide angle: many points, far apart in range on the sides
TEST(FindObjects, VeryCloseRoundRobot) {
    for (float heading : {0.0f, 1.5f, 3.14f, -1.5f}) {
        SCOPED_TRACE(heading);
        expectAll({{0, 0, heading}, {circle(300, 0, ROBOT_RADIUS)}, 500});
    }
}

// Across the table: a few points only, far from each other and noisy
TEST(FindObjects, FarPami) {
    for (const Object& object : {circle(650, 1150, PAMI_RADIUS), square(650, 1150, PAMI_SIDE, 0.3f)}) {
        for (int count : {417, 500, 625}) {
            for (int seed = 0; seed < 20; seed++) {
                SCOPED_TRACE(testing::Message() << count << " points, seed " << seed);
                expectAll({{-700, -1250, 1}, {object}, 500, count, seed});
            }
        }
    }
}

TEST(FindObjects, SeveralObjectsAllAround) {
    std::vector<Object> objects = {
        circle(600, 0, PAMI_RADIUS),            // ahead
        square(0, 800, ROBOT_SIDE, 0.8f),       // left
        square(-600, -200, PAMI_SIDE, 0.2f),    // behind
        circle(100, -1100, ROBOT_RADIUS)        // right
    };
    for (int seed = 0; seed < 20; seed++) {
        SCOPED_TRACE(seed);
        expectAll({{0, 0, 0}, objects, 500, POINTS_PER_SCAN, seed});
        expectAll({{0, 0, 0}, objects, INFINITY, POINTS_PER_SCAN, seed});
    }
}

// 200 mm of free space between them, at the same range
TEST(FindObjects, NeighboursAreTwoObjects) {
    std::vector<Object> pamis = {circle(600, 211, PAMI_RADIUS), circle(600, -211, PAMI_RADIUS)};
    expectAll({{0, 0, 0}, pamis, 500});
    expectAll({{0, 0, 2}, pamis});
    std::vector<Object> robots = {square(700, 275, ROBOT_SIDE, 0), square(700, -275, ROBOT_SIDE, 0)};
    expectAll({{0, 0, 1}, robots, 500});
}

// Their outlines touch as seen by the lidar, but not their ranges
TEST(FindObjects, ObjectPartlyHiddenByAnother) {
    expectPartlyHidden({0, 0, 0}, circle(350, 0, PAMI_RADIUS), circle(700, 250, ROBOT_RADIUS));
    expectPartlyHidden({0, 0, 0}, square(350, 0, PAMI_SIDE, 0), square(750, 250, ROBOT_SIDE, 0));
}

// A PAMI in front of a main robot, which shows on both sides of it
TEST(FindObjects, ObjectInTheMiddleOfAnother) {
    expectPartlyHidden({-600, 0, 1}, circle(0, 0, PAMI_RADIUS), circle(350, 0, ROBOT_RADIUS));
}

// Dark or shiny spots give no answer
TEST(FindObjects, MissingPointsInsideAnObject) {
    Object object = square(600, 100, ROBOT_SIDE, 0.3f);
    std::vector<Point> points = measure({{0, 0, 1}, {object}});
    ASSERT_GT(points.size(), 40u);
    points.erase(points.begin() + 30, points.begin() + 32);
    points.erase(points.begin() + 15);
    expectObjects(points, {0, 0}, {object});
}

TEST(FindObjects, LonePointsAreNoise) {
    expectObjects({{300, 0}}, {0, 0}, {});
    expectObjects({{300, 0}, {300, -4}}, {0, 0}, {});
    expectObjects({{300, 0}, {-500, 200}, {0, -700}}, {0, 0}, {});
}

// Stray reflections before and after the points of a real object
TEST(FindObjects, LonePointsBesideAnObject) {
    Object object = circle(0, 600, PAMI_RADIUS);
    std::vector<Point> points = measure({{0, 0, 0}, {object}});
    points.insert(points.begin(), {{500, -100}, {500, -110}});
    points.push_back({-300, -300});
    expectObjects(points, {0, 0}, {object});
}
