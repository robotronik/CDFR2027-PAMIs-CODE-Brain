// The .cpp, not the header: the tests give computePath their own grid
#include "../components/pathfinding/src/path.cpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

static float distance(const Pose& a, const Pose& b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

static void expectPose(const Pose& pose, const Pose& expected) {
    EXPECT_FLOAT_EQ(pose.x, expected.x);
    EXPECT_FLOAT_EQ(pose.y, expected.y);
    EXPECT_FLOAT_EQ(pose.theta, expected.theta);
}

TEST(Path, straightLineIsOnlyTheGoal) {
    Pose goal = {10, 1013, 1.5f};
    std::vector<Pose> path = planPath({10, -990, 0}, goal, {}, {});
    ASSERT_EQ(path.size(), 1u);
    expectPose(path[0], goal);
}

TEST(Path, emptyTableIsOnlyTheGoalAtAnyAngle) {
    Pose goal = {707, 1311, 2};
    std::vector<Pose> points = computePath({}, {-903, -1404, 0}, goal);
    ASSERT_EQ(points.size(), 1u);
    expectPose(points[0], goal);
}

// A wall across the table, open only at the high x end
static Grid gridWithWall() {
    Grid grid = {};
    for (size_t line = 0; line < GRID_LINES - 10; line++) {
        grid[line][GRID_COLUMNS / 2] = BLOCKED;
    }
    return grid;
}

TEST(Path, goesAroundAnObstacle) {
    Grid grid = gridWithWall();
    Pose pose = {-500, -1000, 0};
    Pose goal = {-500, 1000, 1};
    std::vector<Pose> points = computePath(grid, pose, goal);
    ASSERT_GE(points.size(), 2u);
    EXPECT_LE(points.size(), 3u);
    expectPose(points.back(), goal);

    Pose from = pose;
    for (const Pose& point : points) {
        int steps = std::ceil(distance(from, point)); // 1 mm
        for (int i = 0; i <= steps; i++) {
            float ratio = (float)i / steps;
            TileIndexes tile = poseToTile({from.x + ratio * (point.x - from.x), from.y + ratio * (point.y - from.y), 0});
            ASSERT_NE(grid[tile.line][tile.column], BLOCKED);
        }
        from = point;
    }
}

// A costly band across the table, open only at the high x end
TEST(Path, goesAroundACostlyArea) {
    Grid grid = {};
    for (size_t line = 0; line < GRID_LINES - 10; line++) {
        for (size_t column = 30; column < 45; column++) {
            grid[line][column] = 20;
        }
    }
    Pose from = {0, -1000, 0};
    std::vector<Pose> points = computePath(grid, from, {0, 1000, 0});
    ASSERT_GE(points.size(), 2u);
    for (const Pose& point : points) {
        EXPECT_LE(lineCost(grid, from, point), distance(from, point) / TILE_SIZE + 1); // no costly tile, or just an edge
        from = point;
    }
}

TEST(Path, closedWallHasNoPath) {
    Grid grid = {};
    for (auto& line : grid) {
        line[GRID_COLUMNS / 2] = BLOCKED;
    }
    EXPECT_TRUE(computePath(grid, {0, -1000, 0}, {0, 1000, 0}).empty());
}

TEST(Path, blockedGoalHasNoPath) {
    Grid grid = {};
    Pose goal = {0, 1000, 0};
    TileIndexes tile = poseToTile(goal);
    grid[tile.line][tile.column] = BLOCKED;
    EXPECT_TRUE(computePath(grid, {0, -1000, 0}, goal).empty());
}

TEST(Path, leavesABlockedArea) {
    Grid grid = {};
    addObjectToGrid(grid, {{0, 0}, 50, 50});
    Pose pose = {90, 0, 0}; // 40 mm from the object, closer than the robot's radius
    Pose goal = {500, 0, 0};
    std::vector<Pose> points = computePath(grid, pose, goal);
    ASSERT_FALSE(points.empty());
    expectPose(points.back(), goal);
    EXPECT_GT(points.front().x, pose.x);
    EXPECT_LT(distance(pose, points.front()), 100);
}

static float distanceToBox(const Pose& pose, const Box& box) {
    float dx = std::max(std::fabs(pose.x - box.center.x) - box.halfWidth, 0.0f);
    float dy = std::max(std::fabs(pose.y - box.center.y) - box.halfLength, 0.0f);
    return std::hypot(dx, dy);
}

TEST(Path, justUnderTheEdgeStaysInTheGrid) {
    float x = std::nextafter(TABLE_HALF_WIDTH, 0.0f);
    float y = std::nextafter(TABLE_HALF_LENGTH, 0.0f);
    EXPECT_TRUE(!isOnTable({x, 0, 0}) || poseToTile({x, 0, 0}).line < GRID_LINES);
    EXPECT_TRUE(!isOnTable({0, y, 0}) || poseToTile({0, y, 0}).column < GRID_COLUMNS);
}

// Anywhere on a tile that is not blocked, the robot touches nothing
TEST(Path, freeTilesClearTheObjects) {
    Grid grid = {};
    fillGrid(grid, {}, {});
    for (float x = -TABLE_HALF_WIDTH; x < TABLE_HALF_WIDTH; x += 5) {
        for (float y = -TABLE_HALF_LENGTH; y < TABLE_HALF_LENGTH; y += 5) {
            Pose pose = {x, y, 0};
            TileIndexes tile = poseToTile(pose);
            if (grid[tile.line][tile.column] == BLOCKED) {
                continue;
            }
            for (const Box& quarry : QUARRIES) {
                ASSERT_GE(distanceToBox(pose, quarry), ROBOT_RADIUS) << x << " " << y;
            }
            ASSERT_LE(std::fabs(x), TABLE_HALF_WIDTH - ROBOT_RADIUS);
            ASSERT_LE(std::fabs(y), TABLE_HALF_LENGTH - ROBOT_RADIUS);
        }
    }
}

// A tile is seen turned from the stone: its corners come closer
TEST(Path, freeTilesClearTurnedStones) {
    static constexpr Box STONE = {{0, 0}, 160, 55};
    for (int degrees = 0; degrees < 180; degrees += 15) {
        float theta = degrees * M_PI / 180;
        // Every few mm: the stone can be anywhere on its tile
        for (float shift = 0; shift < TILE_SIZE; shift += 7) {
            Grid grid = {};
            addObjectToGrid(grid, {{shift, shift}, STONE.halfWidth, STONE.halfLength, 0, theta});
            for (float x = -350; x < 350; x += 3) {
                for (float y = -350; y < 350; y += 3) {
                    TileIndexes tile = poseToTile({x, y, 0});
                    if (grid[tile.line][tile.column] == BLOCKED) {
                        continue;
                    }
                    float dx = x - shift;
                    float dy = y - shift;
                    Pose fromStone = {dx * std::cos(theta) + dy * std::sin(theta), dy * std::cos(theta) - dx * std::sin(theta), 0};
                    ASSERT_GE(distanceToBox(fromStone, STONE), ROBOT_RADIUS - 0.01f) << "turned " << degrees << " at " << x << " " << y;
                }
            }
        }
    }
}

TEST(Path, roundObjectsGrowInEveryDirection) {
    static constexpr float RADIUS = 111.0f;
    Grid grid = {};
    addObjectToGrid(grid, {{0, 0}, 0, 0, RADIUS});
    float cleared = RADIUS + ROBOT_RADIUS;
    for (float angle = 0; angle < 6.28f; angle += 0.1f) {
        TileIndexes inside = poseToTile({0.99f * cleared * std::cos(angle), 0.99f * cleared * std::sin(angle), 0});
        // Two tiles further: a tile counts from its closest point
        float outside = cleared + 2 * TILE_SIZE;
        TileIndexes free = poseToTile({outside * std::cos(angle), outside * std::sin(angle), 0});
        EXPECT_EQ(grid[inside.line][inside.column], BLOCKED) << angle;
        EXPECT_NE(grid[free.line][free.column], BLOCKED) << angle;
    }
}

TEST(Path, goalInTheSameTile) {
    std::vector<Pose> path = planPath({1, 1, 0}, {15, 15, 1}, {}, {});
    ASSERT_EQ(path.size(), 1u);
    expectPose(path[0], {15, 15, 1});
}

TEST(Path, offTableHasNoPath) {
    EXPECT_TRUE(planPath({0, 0, 0}, {1000, 0, 0}, {}, {}).empty());
    EXPECT_TRUE(planPath({0, 0, 0}, {0, -1501, 0}, {}, {}).empty());
    EXPECT_TRUE(planPath({-1001, 0, 0}, {0, 0, 0}, {}, {}).empty());
}

// Like the robot: drive to the first point, and plan again every period
TEST(Path, reachesTheGoalWhileReplanning) {
    static constexpr float STEP_MM = 30;
    static constexpr int MAX_STEPS = 300;
    Pose pose = {-500, -990, 0}; // a quarry is right in between
    Pose goal = {-500, 1013, 2};
    float maxTravel = 1.05f * distance(pose, goal);
    float travel = 0;
    for (int i = 0; i < MAX_STEPS && distance(pose, goal) > 0.1f; i++) {
        std::vector<Pose> path = planPath(pose, goal, {}, {});
        ASSERT_FALSE(path.empty());
        Pose target = path.front();
        float left = distance(pose, target);
        ASSERT_GT(left, 0);
        float ratio = std::min(1.0f, STEP_MM / left);
        pose.x += ratio * (target.x - pose.x);
        pose.y += ratio * (target.y - pose.y);
        travel += ratio * left;
        for (const Box& quarry : QUARRIES) {
            ASSERT_GE(distanceToBox(pose, quarry), ROBOT_RADIUS);
        }
    }
    EXPECT_LE(distance(pose, goal), 0.1f);
    EXPECT_LE(travel, maxTravel);
}
