#include "pathfinding/path.hpp"

#include <stddef.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <queue>

static constexpr float TILE_SIZE = 40.0f; // mm
static constexpr uint8_t BLOCKED = 255;   // tile cost

static constexpr float ROBOT_RADIUS = 70.0f; // mm, up to the wheels
// Tuned in the simulator (CDFR2027-PAMIs-SIM), with TOLERANCE in straightenPath
static constexpr float SAFETY_MARGIN = 100.0f;   // mm beyond the robot's radius where driving costs more
static constexpr uint8_t SAFETY_MARGIN_COST = 2; // tile cost at its inner edge, 0 at its outer edge

static constexpr size_t GRID_LINES = 2 * TABLE_HALF_WIDTH / TILE_SIZE;
static constexpr size_t GRID_COLUMNS = 2 * TABLE_HALF_LENGTH / TILE_SIZE;

struct TileIndexes {
        uint8_t line;
        uint8_t column;
};
static_assert(GRID_LINES <= 256 && GRID_COLUMNS <= 256);

struct Tile {
        TileIndexes indexes;
        float total; // cost so far + heuristic
};

using Grid = std::array<std::array<uint8_t, GRID_COLUMNS>, GRID_LINES>;
using Costs = std::array<std::array<float, GRID_COLUMNS>, GRID_LINES>;
// The tile we came from
using Parents = std::array<std::array<TileIndexes, GRID_COLUMNS>, GRID_LINES>;

struct Box { // aligned with the table
        Point center;
        float halfWidth;    // x, mm
        float halfLength;   // y, mm
        float radius = 0.0f; // rounds it: a robot is a box of size 0 with a radius
};

// 2027 rules, plan G.1: piles of 320 x 110 mm stones at the start of the match
static constexpr Box QUARRIES[] = {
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

static constexpr Box BORDERS[] = {
    {{-TABLE_HALF_WIDTH, 0}, 0, TABLE_HALF_LENGTH},
    {{TABLE_HALF_WIDTH, 0}, 0, TABLE_HALF_LENGTH},
    {{0, -TABLE_HALF_LENGTH}, TABLE_HALF_WIDTH, 0},
    {{0, TABLE_HALF_LENGTH}, TABLE_HALF_WIDTH, 0},
};

// Same sums as poseToTile: just under the edge they round up to it, one tile too far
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
    float margin = distance - ROBOT_RADIUS;
    if (margin < 0.0f) {
        return BLOCKED;
    }
    if (margin >= SAFETY_MARGIN) {
        return 0;
    }
    return std::lround(SAFETY_MARGIN_COST * (1.0f - margin / SAFETY_MARGIN));
}

// Objects grow by the robot's radius, so the path can treat the robot as a point
static void addObjectToGrid(Grid& grid, const Box& object) {
    for (size_t line = 0; line < GRID_LINES; line++) {
        for (size_t column = 0; column < GRID_COLUMNS; column++) {
            Pose tile = tileToPose({(uint8_t)line, (uint8_t)column}, 0.0f);
            // From the closest point of the tile: the robot can be anywhere in it
            float dx = std::fabs(tile.x - object.center.x) - object.halfWidth - TILE_SIZE / 2;
            float dy = std::fabs(tile.y - object.center.y) - object.halfLength - TILE_SIZE / 2;
            float distance = std::hypot(std::max(dx, 0.0f), std::max(dy, 0.0f)) - object.radius;
            grid[line][column] = std::max(grid[line][column], costAtDistance(distance));
        }
    }
}

static Grid createGrid() {
    Grid grid = {};
    for (const Box& border : BORDERS) {
        addObjectToGrid(grid, border);
    }
    for (const Box& quarry : QUARRIES) {
        addObjectToGrid(grid, quarry);
    }
    return grid;
}

static inline bool compare(const Tile& tile1, const Tile& tile2) {
    return tile1.total > tile2.total;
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
    std::vector<Pose> path = {goal};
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

// A*. Empty if there is no path.
static std::vector<Pose> computePath(const Grid& grid, const Pose& pose, const Pose& goal) {
    if (!isOnTable(pose) || !isOnTable(goal)) {
        return {};
    }
    TileIndexes startTile = poseToTile(pose);
    TileIndexes goalTile = poseToTile(goal);
    // A* would search the whole table before giving up
    if (grid[goalTile.line][goalTile.column] == BLOCKED) {
        return {};
    }
    // Nothing on the way: no path can be cheaper
    float distance = std::hypot(goal.x - pose.x, goal.y - pose.y) / TILE_SIZE;
    if (lineCost(grid, pose, goal) <= distance) {
        return {goal};
    }

    // static: too big for the stack. Only the pathfinding task may call this.
    static Parents parents;
    static Costs costs; // from the start
    for (auto& line : costs) {
        line.fill(INFINITY);
    }

    std::priority_queue<Tile, std::vector<Tile>, decltype(&compare)> toExplore(compare);
    costs[startTile.line][startTile.column] = 0.0f;
    toExplore.push({startTile, 0.0f});

    while (!toExplore.empty()) {
        TileIndexes tile = toExplore.top().indexes;
        toExplore.pop();
        if (tile.line == goalTile.line && tile.column == goalTile.column) {
            return straightenPath(grid, costs, pose, rebuildPath(parents, startTile, goal));
        }

        // The robot can start too close to an object: let it out, never back in
        bool isLeaving = grid[tile.line][tile.column] == BLOCKED;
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
                if (cost < costs[line][column]) {
                    costs[line][column] = cost;
                    parents[line][column] = tile;
                    toExplore.push({next, cost + calculateHeuristic(next, goalTile)});
                }
            }
        }
    }
    return {};
}

Trajectory planPath(const Pose& pose, const Pose& goal) {
    static const Grid grid = createGrid(); // TODO: add the opponents, and update it as objects move
    return {goal, computePath(grid, pose, goal)};
}
