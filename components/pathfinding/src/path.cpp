#include "pathfinding/path.hpp"

#include <stddef.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>

constexpr float TILE_SIZE = 40.0f; // mm
constexpr uint8_t BLOCKED = 255;   // tile cost

// Tuned in the simulator (CDFR2027-PAMIs-SIM), with TOLERANCE in straightenPath
constexpr float SAFETY_MARGIN = 100.0f;   // mm beyond the robot's radius where driving costs more
constexpr uint8_t SAFETY_MARGIN_COST = 2; // tile cost at its inner edge, 0 at its outer edge

constexpr size_t GRID_LINES = 2 * TABLE_HALF_WIDTH / TILE_SIZE;
constexpr size_t GRID_COLUMNS = 2 * TABLE_HALF_LENGTH / TILE_SIZE;

struct TileIndexes {
        uint8_t line;   // along x, the table's width
        uint8_t column; // along y, its length
};
static_assert(GRID_LINES <= 256 && GRID_COLUMNS <= 256);

// At most 1134 tiles and 174 points on 480 000 random tables. Full, the search leaves tiles out: the path may be longer
constexpr size_t MAX_TILES_TO_EXPLORE = 2048;
constexpr size_t USUAL_PATH_POINTS = 200;

struct Tile {
        TileIndexes indexes;
        float total; // cost so far + heuristic

        bool operator>(const Tile& other) const {
            return total > other.total;
        }
};

using Grid = std::array<std::array<uint8_t, GRID_COLUMNS>, GRID_LINES>;
using Costs = std::array<std::array<float, GRID_COLUMNS>, GRID_LINES>;
// The tile we came from
using Parents = std::array<std::array<TileIndexes, GRID_COLUMNS>, GRID_LINES>;

struct Box {
        Point center;
        float halfX;          // along x at theta 0, mm
        float halfY;          // along y at theta 0, mm
        float radius = 0.0f; // rounds it: a robot is a box of size 0 with a radius
        float theta = 0.0f;  // rad, counter-clockwise
};

// 2027 rules, plan G.1: piles of 320 x 110 mm stones at the start of the match
constexpr Box QUARRIES[] = {
    {{-945, 750}, 55, 160},
    {{-945, 250}, 55, 160},
    {{-945, -250}, 55, 160},
    {{-945, -750}, 55, 160},
    {{945, 750}, 55, 160},
    {{945, 250}, 55, 160},
    {{945, -250}, 55, 160},
    {{945, -750}, 55, 160},
    {{-500, 0}, 160, 55},
    {{500, 0}, 160, 55},
};

constexpr Box BORDERS[] = {
    {{-TABLE_HALF_WIDTH, 0}, 0, TABLE_HALF_LENGTH},
    {{TABLE_HALF_WIDTH, 0}, 0, TABLE_HALF_LENGTH},
    {{0, -TABLE_HALF_LENGTH}, TABLE_HALF_WIDTH, 0},
    {{0, TABLE_HALF_LENGTH}, TABLE_HALF_WIDTH, 0},
};

// The same sum as poseToTile: just under the edge, it rounds up to the edge, and the tile would be off the grid
static bool isOnTable(const Pose& pose) {
    bool insideWidth = pose.x >= -TABLE_HALF_WIDTH && pose.x + TABLE_HALF_WIDTH < 2 * TABLE_HALF_WIDTH;
    bool insideLength = pose.y >= -TABLE_HALF_LENGTH && pose.y + TABLE_HALF_LENGTH < 2 * TABLE_HALF_LENGTH;
    return insideWidth && insideLength;
}

static inline TileIndexes poseToTile(const Pose& pose) {
    return {(uint8_t)((pose.x + TABLE_HALF_WIDTH) / TILE_SIZE), (uint8_t)((pose.y + TABLE_HALF_LENGTH) / TILE_SIZE)};
}

static inline Pose tileToPose(TileIndexes tile, float theta) {
    float x = tile.line * TILE_SIZE + TILE_SIZE / 2 - TABLE_HALF_WIDTH;
    float y = tile.column * TILE_SIZE + TILE_SIZE / 2 - TABLE_HALF_LENGTH;
    return {x, y, theta};
}

// Cost of the shortest path between two tiles if nothing was in the way.
// We only move in 8 directions: go diagonally until aligned, then straight.
// That is max(lines, columns) moves, and min(lines, columns) of them are
// diagonals, which cost sqrt(2) instead of 1.
static float calculateHeuristic(TileIndexes tile1, TileIndexes tile2) {
    static constexpr float DIAGONAL_EXTRA = 0.41421356f; // sqrt(2) - 1
    float lines = std::fabs((float)tile1.line - (float)tile2.line);
    float columns = std::fabs((float)tile1.column - (float)tile2.column);
    return std::max(lines, columns) + DIAGONAL_EXTRA * std::min(lines, columns);
}

static uint8_t costAtDistance(float distance) {
    float margin = distance - OWN_RADIUS;
    if (margin < 0.0f) {
        return BLOCKED;
    }
    if (margin >= SAFETY_MARGIN) {
        return 0;
    }
    return std::lround(SAFETY_MARGIN_COST * (1.0f - margin / SAFETY_MARGIN));
}

// The line or column at position (mm from the table center), or the closest one on the table
static inline size_t clampToGrid(float position, float tableHalfSide, size_t tileCount) {
    float index = (position + tableHalfSide) / TILE_SIZE;
    return (size_t)std::clamp(index, 0.0f, (float)(tileCount - 1));
}

// Objects grow by the robot's radius, so the path can treat the robot as a point
static void addObjectToGrid(Grid& grid, const Box& object) {
    float cosTheta = std::cos(object.theta);
    float sinTheta = std::sin(object.theta);
    // Half the width of a tile along the axes of the box, which can be turned
    float halfTile = TILE_SIZE / 2 * (std::fabs(cosTheta) + std::fabs(sinTheta));

    // No tile further from the center has a cost: the others are skipped to save time
    float halfDiagonal = std::hypot(object.halfX, object.halfY);
    float reach = halfDiagonal + object.radius + OWN_RADIUS + SAFETY_MARGIN + TILE_SIZE;
    size_t firstLine = clampToGrid(object.center.x - reach, TABLE_HALF_WIDTH, GRID_LINES);
    size_t lastLine = clampToGrid(object.center.x + reach, TABLE_HALF_WIDTH, GRID_LINES);
    size_t firstColumn = clampToGrid(object.center.y - reach, TABLE_HALF_LENGTH, GRID_COLUMNS);
    size_t lastColumn = clampToGrid(object.center.y + reach, TABLE_HALF_LENGTH, GRID_COLUMNS);

    for (size_t line = firstLine; line <= lastLine; line++) {
        for (size_t column = firstColumn; column <= lastColumn; column++) {
            Pose tile = tileToPose({(uint8_t)line, (uint8_t)column}, 0.0f);
            float offsetX = tile.x - object.center.x;
            float offsetY = tile.y - object.center.y;
            float localX = offsetX * cosTheta + offsetY * sinTheta;
            float localY = offsetY * cosTheta - offsetX * sinTheta;
            // From the closest point of the tile: the robot can be anywhere in it
            float dx = std::fabs(localX) - object.halfX - halfTile;
            float dy = std::fabs(localY) - object.halfY - halfTile;
            float distance = std::hypot(std::max(dx, 0.0f), std::max(dy, 0.0f)) - object.radius;
            grid[line][column] = std::max(grid[line][column], costAtDistance(distance));
        }
    }
}

static Grid createBorders() {
    Grid grid = {};
    for (const Box& border : BORDERS) {
        addObjectToGrid(grid, border);
    }
    return grid;
}

static void fillGrid(Grid& grid, const std::vector<Stone>& stones, const std::vector<Robot>& robots) {
    static const Grid borders = createBorders();
    grid = borders;
    for (const Stone& stone : stones) {
        addObjectToGrid(grid, {stone.center, stone.length / 2, stone.width / 2, 0.0f, stone.theta});
    }
    if (stones.empty()) {
        for (const Box& quarry : QUARRIES) {
            addObjectToGrid(grid, quarry);
        }
    }
    for (const Robot& robot : robots) {
        float halfDiagonal = robot.length * (float)M_SQRT2 / 2;
        addObjectToGrid(grid, {robot.center, 0.0f, 0.0f, halfDiagonal});
    }
}

// In tiles, like the A* costs. Strict like A*: a line that cuts a blocked tile's corner is blocked (INFINITY).
static float lineCost(const Grid& grid, const Pose& from, const Pose& to) {
    float dx = to.x - from.x;
    float dy = to.y - from.y;
    float length = std::hypot(dx, dy) / TILE_SIZE;
    int steps = std::ceil(2 * length); // half a tile each, to not jump over one
    if (steps == 0) {
        return 0.0f;
    }

    int tileCosts = 0;
    TileIndexes last = poseToTile(from);
    for (int i = 1; i <= steps; i++) {
        float ratio = (float)i / steps;
        TileIndexes tile = poseToTile({from.x + ratio * dx, from.y + ratio * dy, 0.0f});
        if (grid[tile.line][tile.column] == BLOCKED || grid[last.line][tile.column] == BLOCKED ||
            grid[tile.line][last.column] == BLOCKED) {
            return INFINITY;
        }
        tileCosts += grid[tile.line][tile.column];
        last = tile;
    }
    return length + length * tileCosts / steps;
}

// Walk back from goal to start, then flip the list. The start is left out: the logic drives to the first point.
static std::vector<Pose> rebuildPath(const Parents& parents, TileIndexes start, const Pose& goal) {
    std::vector<Pose> path;
    path.reserve(USUAL_PATH_POINTS);
    path.push_back(goal);
    TileIndexes tile = poseToTile(goal);
    while (tile.line != start.line || tile.column != start.column) {
        tile = parents[tile.line][tile.column];
        path.push_back(tileToPose(tile, goal.theta));
    }
    if (path.size() > 1) {
        path.pop_back();
    }

    std::reverse(path.begin(), path.end());
    return path;
}

static inline float costAt(const Costs& costs, const Pose& pose) {
    TileIndexes tile = poseToTile(pose);
    return costs[tile.line][tile.column];
}

// The robot can drive at any angle: skip the points where a straight line costs about the same as the A* path
static std::vector<Pose> straightenPath(const Grid& grid, const Costs& costs, const Pose& pose,
                                        const std::vector<Pose>& path) {
    static constexpr float TOLERANCE = 4.0f; // tiles: a point is worth a small detour, the robot brakes at each one
    std::vector<Pose> points;
    Pose from = pose;
    for (size_t i = 0; i + 1 < path.size(); i++) {
        float pathCost = costAt(costs, path[i + 1]) - costAt(costs, from);
        if (lineCost(grid, from, path[i + 1]) > pathCost + TOLERANCE) {
            points.push_back(path[i]);
            from = path[i];
        }
    }
    points.push_back(path.back());
    return points;
}

// A*. If the goal can't be reached, the path ends as close to it as it can
static std::vector<Pose> computePath(const Grid& grid, const Pose& pose, const Pose& goal) {
    if (!isOnTable(pose) || !isOnTable(goal)) {
        return {};
    }
    TileIndexes startTile = poseToTile(pose);
    TileIndexes goalTile = poseToTile(goal);
    // Nothing on the way: no path can be cheaper
    float distance = std::hypot(goal.x - pose.x, goal.y - pose.y) / TILE_SIZE;
    if (lineCost(grid, pose, goal) <= distance) {
        return {goal};
    }

    // From the goal to the closest free tile, 0 if the goal is free. Else A* would search the whole table for a closer one
    float shortestLeft = INFINITY;
    for (size_t line = 0; line < GRID_LINES; line++) {
        for (size_t column = 0; column < GRID_COLUMNS; column++) {
            if (grid[line][column] != BLOCKED) {
                TileIndexes tile = {(uint8_t)line, (uint8_t)column};
                shortestLeft = std::min(shortestLeft, calculateHeuristic(tile, goalTile));
            }
        }
    }

    // static: too big for the stack. Only the pathfinding task may call this.
    static Parents parents;
    static Costs costs; // from the start
    for (auto& line : costs) {
        line.fill(INFINITY);
    }

    static std::array<Tile, MAX_TILES_TO_EXPLORE> toExplore; // a priority queue: the lowest total comes out first
    toExplore[0] = {startTile, 0.0f};
    size_t toExploreCount = 1;
    costs[startTile.line][startTile.column] = 0.0f;

    TileIndexes closest = startTile; // to the goal, among the free tiles explored
    // The robot can start too close to an object: let it out by the shortest way, never back in
    bool isLeaving = true;
    while (toExploreCount > 0) {
        std::pop_heap(toExplore.begin(), toExplore.begin() + toExploreCount, std::greater<Tile>());
        toExploreCount--;
        TileIndexes tile = toExplore[toExploreCount].indexes;
        bool isFree = grid[tile.line][tile.column] != BLOCKED;
        float left = calculateHeuristic(tile, goalTile);
        if (isFree) {
            isLeaving = false;
        }
        if (isFree && left < calculateHeuristic(closest, goalTile)) {
            closest = tile;
        }
        if (isFree && left <= shortestLeft) {
            break;
        }

        for (int dLine = -1; dLine <= 1; dLine++) {
            for (int dColumn = -1; dColumn <= 1; dColumn++) {
                // Below 0, size_t wraps to a huge number: the check catches it too
                size_t line = tile.line + dLine;
                size_t column = tile.column + dColumn;
                if (line >= GRID_LINES || column >= GRID_COLUMNS) {
                    continue;
                }

                // Side tiles are checked too, to not cut corners on a diagonal
                bool isBlocked = grid[line][column] == BLOCKED || grid[tile.line][column] == BLOCKED ||
                                 grid[line][tile.column] == BLOCKED;
                if (isBlocked && !isLeaving) {
                    continue;
                }

                TileIndexes next = {(uint8_t)line, (uint8_t)column};
                float cost = costs[tile.line][tile.column] + calculateHeuristic(tile, next) + grid[line][column];
                if (cost < costs[line][column] && toExploreCount < MAX_TILES_TO_EXPLORE) {
                    costs[line][column] = cost;
                    parents[line][column] = tile;
                    toExplore[toExploreCount] = {next, cost + calculateHeuristic(next, goalTile)};
                    toExploreCount++;
                    std::push_heap(toExplore.begin(), toExplore.begin() + toExploreCount, std::greater<Tile>());
                }
            }
        }
    }
    if (grid[closest.line][closest.column] == BLOCKED) {
        return {};
    }
    bool isGoal = closest.line == goalTile.line && closest.column == goalTile.column;
    Pose end = isGoal ? goal : tileToPose(closest, goal.theta);
    return straightenPath(grid, costs, pose, rebuildPath(parents, startTile, end));
}

std::vector<Pose> planPath(const Pose& pose, const Pose& goal, const std::vector<Stone>& stones,
                           const std::vector<Robot>& robots) {
    static Grid grid; // static: too big for the stack
    fillGrid(grid, stones, robots);
    return computePath(grid, pose, goal);
}
