#include "lidar/scan.hpp"
#include "logic/match.hpp"
#include "pathfinding/path.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <thread>

// The mast and the lidar together: a simulated table, what each of them says about it, and what the robot makes of it

constexpr float DEG_TO_RAD = M_PI / 180;
constexpr int POINTS_PER_ROTATION = 500; // the fewest it gives
constexpr float LIDAR_ERROR = 30; // mm
constexpr float MAST_NOISE = 9; // mm, standard deviation
constexpr float MAST_ANGLE_ERROR = 3 * DEG_TO_RAD;
constexpr float MAST_LAG = 100; // mm, a robot at 0.5 m/s seen 200 ms ago
constexpr float POSE_ERROR = 10; // mm
constexpr float HEADING_ERROR = 1 * DEG_TO_RAD;

constexpr float STONE_LENGTH = 320;
constexpr float STONE_WIDTH = 110;
constexpr float WHEELS_RADIUS = 70; // closer than this to an object, our robot hits it

// Lidar, mast and pose errors added up: an object found this far from a real one is that one
constexpr float FOUND_TOLERANCE = LIDAR_ERROR + 2 * MAST_NOISE + POSE_ERROR;

// The noise can leave a few points of a stone. A needless stop of one rotation (100 ms) is harmless if it is rare
constexpr float RARE = 0.05f;

// --- The real table ---

struct RealObject {
        Point center;
        float theta;
        float length;
        float width;
};

static inline RealObject lyingStone(float x, float y, float theta) {
    return {{x, y}, theta, STONE_LENGTH, STONE_WIDTH};
}

static inline RealObject standingStone(float x, float y, float theta) {
    return {{x, y}, theta, STONE_WIDTH, STONE_WIDTH};
}

static inline RealObject pami(float x, float y, float theta) {
    return {{x, y}, theta, PAMI_LENGTH, PAMI_LENGTH};
}

static inline RealObject mainRobot(float x, float y, float theta) {
    return {{x, y}, theta, MAIN_ROBOT_LENGTH, MAIN_ROBOT_LENGTH};
}

// (x, y) in axes turned by theta
static Point turnAxes(float x, float y, float theta) {
    return {x * std::cos(theta) + y * std::sin(theta), y * std::cos(theta) - x * std::sin(theta)};
}

static float distanceToSide(const Point& point, const RealObject& object) {
    Point local = turnAxes(point.x - object.center.x, point.y - object.center.y, object.theta);
    float dx = std::max(std::fabs(local.x) - object.length / 2, 0.0f);
    float dy = std::max(std::fabs(local.y) - object.width / 2, 0.0f);
    return std::hypot(dx, dy);
}

// --- What the lidar says ---

// Distance from the lidar to the object in the direction angle, INFINITY if the ray misses it
static float rayToObject(const Pose& lidar, float angle, const RealObject& object) {
    Point start = turnAxes(lidar.x - object.center.x, lidar.y - object.center.y, object.theta);
    Point ray = turnAxes(std::cos(angle), std::sin(angle), object.theta);
    float x1 = (-object.length / 2 - start.x) / ray.x;
    float x2 = (object.length / 2 - start.x) / ray.x;
    float y1 = (-object.width / 2 - start.y) / ray.y;
    float y2 = (object.width / 2 - start.y) / ray.y;
    float enter = std::max(std::min(x1, x2), std::min(y1, y2));
    float leave = std::min(std::max(x1, x2), std::max(y1, y2));
    if (enter < 0 || enter > leave) {
        return INFINITY;
    }
    return enter;
}

// One rotation. The rays leave from the real pose, the points are placed from the one the robot believes
static std::vector<Point> simulateRotation(const Pose& real, const Pose& believed, const std::vector<RealObject>& objects, int seed) {
    std::mt19937 random(seed);
    std::uniform_real_distribution<float> error(-LIDAR_ERROR, LIDAR_ERROR);
    std::vector<Point> points;
    for (int i = 0; i < POINTS_PER_ROTATION; i++) {
        float degrees = i * 360.0f / POINTS_PER_ROTATION;
        float distance = INFINITY;
        for (const RealObject& object : objects) {
            distance = std::min(distance, rayToObject(real, real.theta - degrees * DEG_TO_RAD, object));
        }
        if (std::isfinite(distance)) {
            points.push_back(toTable({degrees, distance + error(random), i == 0}, believed));
        }
    }
    return points;
}

// --- What the mast says ---

static std::vector<Stone> stonesSeenByMast(const std::vector<RealObject>& stones, int seed) {
    std::mt19937 random(seed);
    std::normal_distribution<float> error(0, MAST_NOISE);
    std::uniform_real_distribution<float> angleError(-MAST_ANGLE_ERROR, MAST_ANGLE_ERROR);
    std::vector<Stone> seen;
    for (const RealObject& stone : stones) {
        Point center = {stone.center.x + error(random), stone.center.y + error(random)};
        seen.push_back({center, stone.theta + angleError(random), stone.length, stone.width});
    }
    return seen;
}

static inline Square robotSeenByMast(const RealObject& robot, const Point& lag = {0, 0}) {
    return {{robot.center.x + lag.x, robot.center.y + lag.y}, robot.length};
}

// --- What the robot makes of it ---

struct Labels {
        std::vector<Square> obstacles;
        std::vector<Square> opposingPamis;
};

// Like the lidar task at the end of a rotation. What the mast said is in table
static Labels label(std::vector<Point> points, const Pose& pose, TableState& table) {
    Point lidar = {pose.x, pose.y};
    std::vector<Stone> stones;
    table.stones.get(&stones, MAX_AGE);

    Labels labels;
    std::span<Point> left = dropStones(points, stones);
    labels.obstacles = findObjects(left, lidar);
    left = dropRobots(left, robotsFromMast(table));
    labels.opposingPamis = findObjects(left, lidar);
    return labels;
}

static bool isFoundOn(const Square& found, const RealObject& object) {
    return distanceToSide(found.center, object) <= FOUND_TOLERANCE;
}

// A robot partly hidden may be found in two parts
static void expectAllFound(const std::vector<Square>& found, const std::vector<RealObject>& objects) {
    for (const RealObject& object : objects) {
        bool isFound = std::any_of(found.begin(), found.end(), [&](const Square& one) { return isFoundOn(one, object); });
        EXPECT_TRUE(isFound) << "missed the one at " << object.center.x << ", " << object.center.y;
    }
}

static bool hasWrongOne(const std::vector<Square>& found, const std::vector<RealObject>& objects) {
    return std::any_of(found.begin(), found.end(), [&](const Square& one) {
        return std::none_of(objects.begin(), objects.end(), [&](const RealObject& object) { return isFoundOn(one, object); });
    });
}

static void expectFound(const std::vector<Square>& found, const std::vector<RealObject>& objects) {
    expectAllFound(found, objects);
    EXPECT_FALSE(hasWrongOne(found, objects));
}

static const Pose ORIGIN = {0, 0, 0};

// --- Labels ---

TEST(Labels, StoneFromMastIsNothingElse) {
    int rotations = 0;
    int mistakes = 0;
    std::mt19937 random(1);
    std::uniform_real_distribution<float> error(-1, 1);
    for (float distance : {300.0f, 600.0f, 1000.0f, 1500.0f}) {
        for (int degrees = 0; degrees < 180; degrees += 15) {
            for (int seed = 0; seed < 10; seed++) {
                SCOPED_TRACE(testing::Message() << "at " << distance << ", turned " << degrees << ", seed " << seed);
                Pose real = {-400, -900, 1};
                Pose believed = {real.x + POSE_ERROR * error(random), real.y + POSE_ERROR * error(random),
                                 real.theta + HEADING_ERROR * error(random)};
                float x = real.x + 0.6f * distance;
                float y = real.y + 0.8f * distance;
                for (const RealObject& stone : {lyingStone(x, y, degrees * DEG_TO_RAD), standingStone(x, y, degrees * DEG_TO_RAD)}) {
                    TableState table;
                    table.stones.set(stonesSeenByMast({stone}, rotations));
                    Labels labels = label(simulateRotation(real, believed, {stone}, rotations), believed, table);
                    rotations++;
                    if (!labels.obstacles.empty() || !labels.opposingPamis.empty()) {
                        mistakes++;
                    }
                    // The path keeps away from there anyway
                    for (const Square& one : labels.opposingPamis) {
                        EXPECT_LE(distanceToSide(one.center, stone), WHEELS_RADIUS);
                    }
                }
            }
        }
    }
    EXPECT_LE(mistakes, RARE * rotations);
}

// Stones all around, some of them touching, one listed twice and one half off the table
TEST(Labels, ManyStonesAreNothingElse) {
    std::vector<RealObject> stones = {lyingStone(300, 55, 0), lyingStone(300, -55, 0), standingStone(515, 55, 0),
                                      lyingStone(-980, 300, 0.5f)};
    for (float x : {-750.0f, -250.0f, 250.0f, 750.0f}) {
        for (float y : {-1200.0f, -900.0f, -600.0f, -300.0f, 300.0f, 600.0f, 900.0f, 1200.0f}) {
            stones.push_back(lyingStone(x, y, x + y));
        }
    }
    std::vector<Stone> seen = stonesSeenByMast(stones, 1);
    seen.push_back(seen.front());
    for (int seed = 0; seed < 20; seed++) {
        SCOPED_TRACE(seed);
        TableState table;
        table.stones.set(seen);
        Labels labels = label(simulateRotation(ORIGIN, ORIGIN, stones, seed), ORIGIN, table);
        expectFound(labels.obstacles, {});
        expectFound(labels.opposingPamis, {});
    }
}

TEST(Labels, WithoutTheMastEverythingIsAnObstacle) {
    std::vector<RealObject> objects = {lyingStone(500, 0, 1), mainRobot(0, 700, 0.5f), pami(-500, -300, 0.2f)};
    TableState table;
    Labels labels = label(simulateRotation(ORIGIN, ORIGIN, objects, 1), ORIGIN, table);
    expectFound(labels.obstacles, objects);
    expectFound(labels.opposingPamis, objects);
}

TEST(Labels, EmptyRotation) {
    TableState table;
    table.stones.set(stonesSeenByMast({lyingStone(500, 0, 1)}, 1));
    table.opponents.mainRobots.set({robotSeenByMast(mainRobot(0, 700, 0))});
    Labels labels = label({}, ORIGIN, table);
    EXPECT_TRUE(labels.obstacles.empty());
    EXPECT_TRUE(labels.opposingPamis.empty());
}

// They drive while the mast tells where they were, in any direction
TEST(Labels, RobotsFromMastAreObstaclesButNotOpposingPamis) {
    for (int degrees = 0; degrees < 360; degrees += 15) {
        SCOPED_TRACE(degrees);
        float angle = degrees * DEG_TO_RAD;
        Point lag = {MAST_LAG * std::cos(angle), MAST_LAG * std::sin(angle)};
        RealObject allyPami = pami(500, 0, angle);
        RealObject allyMain = mainRobot(0, 700, angle);
        RealObject opposingMain = mainRobot(-300, -700, angle);
        std::vector<RealObject> robots = {allyPami, allyMain, opposingMain};

        TableState table;
        table.stones.set({});
        table.allies.pamis.set({robotSeenByMast(allyPami, lag)});
        table.allies.mainRobots.set({robotSeenByMast(allyMain, lag)});
        table.opponents.mainRobots.set({robotSeenByMast(opposingMain, lag)});
        Labels labels = label(simulateRotation(ORIGIN, ORIGIN, robots, degrees), ORIGIN, table);
        expectFound(labels.obstacles, robots);
        expectFound(labels.opposingPamis, {});
    }
}

TEST(Labels, SilentMastForgetsItsRobots) {
    TableState table;
    table.allies.mainRobots.set({robotSeenByMast(mainRobot(0, 700, 0))});
    EXPECT_EQ(robotsFromMast(table).size(), 1u);
    std::this_thread::sleep_for(MAX_AGE + std::chrono::milliseconds(50));
    EXPECT_TRUE(robotsFromMast(table).empty());
}

TEST(Labels, OpposingPamiTouchingAStone) {
    RealObject opponent = pami(500, 0, 0);
    for (const RealObject& stone : {lyingStone(500, 143, 0), lyingStone(500, 248, 90 * DEG_TO_RAD), standingStone(500, -143, 0)}) {
        for (int seed = 0; seed < 20; seed++) {
            SCOPED_TRACE(testing::Message() << "stone at " << stone.center.y << ", seed " << seed);
            TableState table;
            table.stones.set(stonesSeenByMast({stone}, seed));
            Labels labels = label(simulateRotation(ORIGIN, ORIGIN, {opponent, stone}, seed), ORIGIN, table);
            expectFound(labels.obstacles, {opponent});
            expectFound(labels.opposingPamis, {opponent});
        }
    }
}

// 250 mm between them. Closer, the lag of the mast and the unknown heading hide which one a point is on
TEST(Labels, OpposingPamiBesideAMainRobot) {
    RealObject robot = mainRobot(700, -250, 0);
    RealObject opponent = pami(700, 263, 0);
    for (int seed = 0; seed < 20; seed++) {
        SCOPED_TRACE(seed);
        TableState table;
        table.opponents.mainRobots.set({robotSeenByMast(robot)});
        Labels labels = label(simulateRotation(ORIGIN, ORIGIN, {robot, opponent}, seed), ORIGIN, table);
        expectFound(labels.obstacles, {robot, opponent});
        expectFound(labels.opposingPamis, {opponent});
        // Nothing of it was dropped with the robot, or its center would move away
        for (const Square& one : labels.opposingPamis) {
            EXPECT_LE(std::hypot(one.center.x - opponent.center.x, one.center.y - opponent.center.y), FOUND_TOLERANCE);
        }
    }
}

// findObjects needs the points in the order they were read
TEST(Labels, DropsKeepTheOrder) {
    RealObject stone = lyingStone(500, 0, 1);
    RealObject robot = mainRobot(0, 700, 0);
    RealObject opponent = pami(-500, 0, 0);
    std::vector<Point> points = simulateRotation(ORIGIN, ORIGIN, {stone, robot, opponent}, 1);
    std::vector<Point> before = points;

    std::span<Point> left = dropStones(points, stonesSeenByMast({stone}, 1));
    left = dropRobots(left, {robotSeenByMast(robot)});
    EXPECT_EQ(left.data(), points.data());
    ASSERT_FALSE(left.empty());
    auto next = before.begin();
    for (const Point& point : left) {
        next = std::find_if(next, before.end(), [&](const Point& p) { return p.x == point.x && p.y == point.y; });
        ASSERT_NE(next, before.end());
        next++;
    }
}

// --- Emergency stop ---

static bool stopsAhead(const std::vector<RealObject>& objects, const std::vector<RealObject>& stones, int seed) {
    TableState table;
    table.stones.set(stonesSeenByMast(stones, seed));
    Labels labels = label(simulateRotation(ORIGIN, ORIGIN, objects, seed), ORIGIN, table);
    return mustStop(ORIGIN, {1000, 0, 0}, labels.obstacles, STOP_DISTANCE_MM);
}

// All of them 200 mm ahead
TEST(EmergencyStop, StopsForARobotButNotForTheStoneItTouches) {
    struct Contact {
            RealObject robot;
            RealObject stone;
    };
    std::vector<Contact> contacts = {
        {pami(288, 0, 0), lyingStone(360, 143, 0)},         // along its side
        {pami(288, 0, 0), standingStone(255, -143, 0)},     // at its front corner
        {mainRobot(375, 0, 0), lyingStone(360, 230, 0)}};   // along its side
    constexpr int SEEDS = 50;
    for (const Contact& contact : contacts) {
        int needlessStops = 0;
        for (int seed = 0; seed < SEEDS; seed++) {
            SCOPED_TRACE(testing::Message() << "stone at " << contact.stone.center.x << ", " << contact.stone.center.y);
            EXPECT_TRUE(stopsAhead({contact.robot, contact.stone}, {contact.stone}, seed));
            EXPECT_TRUE(stopsAhead({contact.stone}, {}, seed)); // the mast doesn't see it
            needlessStops += stopsAhead({contact.stone}, {contact.stone}, seed);
        }
        EXPECT_LE(needlessStops, RARE * SEEDS);
    }
}

// --- Path ---

static float straightDistance(const Pose& a, const Pose& b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

static float travel(Pose from, const std::vector<Pose>& path) {
    float total = 0;
    for (const Pose& point : path) {
        total += straightDistance(from, point);
        from = point;
    }
    return total;
}

// The closest the center of our robot gets to the object
static float clearance(Pose from, const std::vector<Pose>& path, const RealObject& object) {
    constexpr float STEP_MM = 2;
    float closest = distanceToSide({from.x, from.y}, object);
    for (const Pose& point : path) {
        int steps = std::ceil(straightDistance(from, point) / STEP_MM);
        for (int i = 1; i <= steps; i++) {
            float ratio = (float)i / steps;
            Point position = {from.x + ratio * (point.x - from.x), from.y + ratio * (point.y - from.y)};
            closest = std::min(closest, distanceToSide(position, object));
        }
        from = point;
    }
    return closest;
}

static void expectReaches(const std::vector<Pose>& path, const Pose& goal) {
    ASSERT_FALSE(path.empty());
    EXPECT_FLOAT_EQ(path.back().x, goal.x);
    EXPECT_FLOAT_EQ(path.back().y, goal.y);
    EXPECT_FLOAT_EQ(path.back().theta, goal.theta);
}

// Diagonal lines all across it: some hit it, some brush a corner
TEST(FusedPath, AvoidsAStoneAtAnyAngle) {
    for (int degrees = 0; degrees < 180; degrees += 15) {
        RealObject stone = lyingStone(0, 0, degrees * DEG_TO_RAD);
        std::vector<Stone> stones = {{stone.center, stone.theta, stone.length, stone.width}};
        for (float x = -300; x <= 300; x += 10) {
            SCOPED_TRACE(testing::Message() << "turned " << degrees << ", line at " << x);
            Pose pose = {x - 500, -500, 0};
            Pose goal = {x + 500, 500, 1};
            std::vector<Pose> path = planPath(pose, goal, stones, {});
            expectReaches(path, goal);
            EXPECT_GE(clearance(pose, path, stone), WHEELS_RADIUS);
        }
    }
}

// Side by side they leave 400 mm, end to end 190: only their angle tells
TEST(FusedPath, DrivesBetweenStonesOnlyIfTheyLeaveRoom) {
    Pose pose = {0, -400, 0};
    Pose goal = {0, 400, 0};
    std::vector<Stone> open = {{{-255, 0}, 90 * DEG_TO_RAD, STONE_LENGTH, STONE_WIDTH},
                               {{255, 0}, 90 * DEG_TO_RAD, STONE_LENGTH, STONE_WIDTH}};
    std::vector<Pose> path = planPath(pose, goal, open, {});
    expectReaches(path, goal);
    EXPECT_LE(travel(pose, path), 1.05f * straightDistance(pose, goal));

    std::vector<RealObject> wall = {lyingStone(-255, 0, 0), lyingStone(255, 0, 0)};
    path = planPath(pose, goal, stonesSeenByMast(wall, 1), {});
    expectReaches(path, goal);
    for (const RealObject& stone : wall) {
        EXPECT_GE(clearance(pose, path, stone), WHEELS_RADIUS);
    }
}

// A wall across the table, with a gap between two turned stones: it fits, or there is no path
TEST(FusedPath, NeverSqueezesThroughANarrowGap) {
    Pose pose = {0, -400, 0};
    Pose goal = {0, 400, 0};
    for (float gap = 60; gap <= 260; gap += 10) {
        SCOPED_TRACE(gap);
        float side = gap / 2 + STONE_WIDTH / 2;
        std::vector<Stone> wall;
        for (float sign : {-1.0f, 1.0f}) {
            wall.push_back({{sign * side, 0}, 90 * DEG_TO_RAD, STONE_LENGTH, STONE_WIDTH});
            for (float x = side; x < TABLE_HALF_WIDTH; x += STONE_LENGTH) {
                wall.push_back({{sign * (x + STONE_LENGTH / 2), 0}, 0, STONE_LENGTH, STONE_WIDTH});
            }
        }
        std::vector<Pose> path = planPath(pose, goal, wall, {});
        if (path.empty()) {
            EXPECT_LT(gap, 220); // our width and 2 tiles of the grid
            continue;
        }
        for (const Stone& stone : wall) {
            RealObject object = {stone.center, stone.theta, stone.length, stone.width};
            EXPECT_GE(clearance(pose, path, object), WHEELS_RADIUS);
        }
    }
}

// The mast sees where a robot is, not its heading: the path has to fit them all
TEST(FusedPath, AvoidsRobotsWhateverTheirHeading) {
    std::vector<Stone> elsewhere = stonesSeenByMast({lyingStone(800, -1200, 0)}, 1);
    for (RealObject robot : {mainRobot(0, 0, 0), pami(0, 0, 0)}) {
        for (float x = -350; x <= 350; x += 10) {
            Pose pose = {x, -700, 0};
            Pose goal = {x, 700, 0};
            std::vector<Pose> path = planPath(pose, goal, elsewhere, {robotSeenByMast(robot)});
            expectReaches(path, goal);
            for (int degrees = 0; degrees < 90; degrees += 15) {
                SCOPED_TRACE(testing::Message() << robot.length << " mm robot turned " << degrees << ", line at " << x);
                robot.theta = degrees * DEG_TO_RAD;
                EXPECT_GE(clearance(pose, path, robot), WHEELS_RADIUS);
            }
        }
    }
}

// A pile of the start of the match is between these two
TEST(FusedPath, AvoidsTheStartPilesOnlyWithoutStones) {
    Pose pose = {-500, -990, 0};
    Pose goal = {-500, 1013, 0};
    float straight = straightDistance(pose, goal);

    std::vector<Pose> path = planPath(pose, goal, {}, {});
    expectReaches(path, goal);
    EXPECT_GT(travel(pose, path), straight + 1);

    path = planPath(pose, goal, stonesSeenByMast({lyingStone(700, 0, 0)}, 1), {});
    expectReaches(path, goal);
    EXPECT_NEAR(travel(pose, path), straight, 1);
}

// Overlapping ones and one half off the table included
TEST(FusedPath, FindsItsWayThroughManyStones) {
    std::vector<RealObject> stones = {lyingStone(-980, 0, 0.5f)};
    for (float x : {-750.0f, -250.0f, 250.0f, 750.0f}) {
        for (float y = -1000; y <= 1000; y += 250) {
            stones.push_back(standingStone(x, y, y));
            stones.push_back(standingStone(x + 10, y, y));
        }
    }
    Pose pose = {-250, -1300, 0};
    Pose goal = {250, 1300, 0};
    std::vector<Pose> path = planPath(pose, goal, stonesSeenByMast(stones, 1), {});
    expectReaches(path, goal);
    for (const RealObject& stone : stones) {
        EXPECT_GE(clearance(pose, path, stone), WHEELS_RADIUS);
    }
}

// The emergency stop doesn't see a robot hidden by a stone: the path has to go around both
TEST(FusedPath, AvoidsAMainRobotBehindAStone) {
    Pose pose = {-800, 0, 0};
    Pose goal = {800, 0, 0};
    for (float x : {-655.0f, -500.0f, 0.0f}) {
        SCOPED_TRACE(x);
        RealObject stone = standingStone(x, 0, 0);
        RealObject robot = mainRobot(x + 230, 0, 0);
        std::vector<Pose> path = planPath(pose, goal, stonesSeenByMast({stone}, 1), {robotSeenByMast(robot)});
        expectReaches(path, goal);
        EXPECT_GE(clearance(pose, path, stone), WHEELS_RADIUS);
        EXPECT_GE(clearance(pose, path, robot), WHEELS_RADIUS);
    }
}

TEST(FusedPath, GoalInsideAnObjectHasNoPath) {
    Pose goal = {0, 500, 0};
    std::vector<Stone> elsewhere = stonesSeenByMast({lyingStone(700, -700, 0)}, 1);
    EXPECT_TRUE(planPath(ORIGIN, goal, stonesSeenByMast({lyingStone(0, 500, 1)}, 1), {}).empty());
    EXPECT_TRUE(planPath(ORIGIN, goal, elsewhere, {robotSeenByMast(mainRobot(0, 500, 0))}).empty());
}

// It leaves without pushing into the object, even when the errors put it closer than it can be
TEST(FusedPath, LeavesFromRightNextToAnObject) {
    RealObject stone = lyingStone(0, 0, 0);
    RealObject robot = pami(0, 0, 0);
    Pose goal = {0, 800, 0}; // on the other side
    for (float gap : {40.0f, 60.0f, 71.0f, 90.0f}) {
        SCOPED_TRACE(gap);
        Pose besideStone = {0, -STONE_WIDTH / 2 - gap, 0};
        std::vector<Stone> stones = {{stone.center, stone.theta, stone.length, stone.width}};
        std::vector<Pose> path = planPath(besideStone, goal, stones, {});
        expectReaches(path, goal);
        EXPECT_GE(clearance(besideStone, path, stone), std::min(gap, WHEELS_RADIUS) - 1);

        Pose besideRobot = {0, -PAMI_LENGTH / 2 - gap, 0};
        std::vector<Stone> elsewhere = stonesSeenByMast({lyingStone(700, -700, 0)}, 1);
        path = planPath(besideRobot, goal, elsewhere, {robotSeenByMast(robot)});
        expectReaches(path, goal);
        EXPECT_GE(clearance(besideRobot, path, robot), std::min(gap, WHEELS_RADIUS) - 1);
    }
}

// --- The whole chain on a busy table ---

TEST(Fusion, LabelsEverythingThenDrivesAcross) {
    Pose pose = {-600, -1100, 1};
    Pose goal = {600, 1000, 2};
    std::vector<RealObject> stones = {lyingStone(-750, -600, 90 * DEG_TO_RAD), standingStone(-750, -385, 0),
                                      lyingStone(200, -200, 1.2f), standingStone(500, 300, 0.3f)};
    RealObject allyPami = pami(0, -1100, 0.6f);
    RealObject allyMain = mainRobot(300, -800, 0.3f);
    RealObject opposingMain = mainRobot(-500, 400, 0.7f);
    RealObject opposingPami = pami(100, 250, 0.5f);
    std::vector<RealObject> robots = {allyPami, allyMain, opposingMain, opposingPami};
    std::vector<RealObject> all = stones;
    all.insert(all.end(), robots.begin(), robots.end());

    constexpr int SEEDS = 100;
    int mistakes = 0;
    for (int seed = 0; seed < SEEDS; seed++) {
        SCOPED_TRACE(seed);
        TableState table;
        std::vector<Stone> seen = stonesSeenByMast(stones, seed);
        table.stones.set(seen);
        table.allies.pamis.set({robotSeenByMast(allyPami)});
        table.allies.mainRobots.set({robotSeenByMast(allyMain)});
        table.opponents.mainRobots.set({robotSeenByMast(opposingMain)});
        Labels labels = label(simulateRotation(pose, pose, all, seed), pose, table);
        expectAllFound(labels.obstacles, robots);
        expectAllFound(labels.opposingPamis, {opposingPami});
        mistakes += hasWrongOne(labels.obstacles, robots) || hasWrongOne(labels.opposingPamis, {opposingPami});

        std::vector<Square> toAvoid = robotsFromMast(table);
        toAvoid.insert(toAvoid.end(), labels.opposingPamis.begin(), labels.opposingPamis.end());
        std::vector<Pose> path = planPath(pose, goal, seen, toAvoid);
        expectReaches(path, goal);
        for (const RealObject& object : all) {
            EXPECT_GE(clearance(pose, path, object), WHEELS_RADIUS - LIDAR_ERROR) << object.center.x << ", " << object.center.y;
        }
    }
    EXPECT_LE(mistakes, RARE * SEEDS);
}
