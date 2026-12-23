#include "pathfinding/path.hpp"

#include <stddef.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <queue>

static constexpr float TILE_SIZE = 40.0f; // mm
static constexpr uint8_t BLOCKED = 255;   // tile cost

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

static Grid createGrid() { // TODO: initialize with initial positions of game objects
    Grid grid = {};
    return grid;
}

static bool isOnTable(const Pose& pose) {
    bool insideWidth = pose.x >= -TABLE_HALF_WIDTH && pose.x < TABLE_HALF_WIDTH;
    bool insideLength = pose.y >= -TABLE_HALF_LENGTH && pose.y < TABLE_HALF_LENGTH;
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

// The robot can drive at any angle: skip the points where a straight line costs no more than the A* path
static std::vector<Pose> straightenPath(const Grid& grid, const Costs& costs, const Pose& pose,
                                        const std::vector<Pose>& path) {
    static constexpr float TOLERANCE = 0.5f; // tiles: poses are not at the center of their tile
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

        for (int dLine = -1; dLine <= 1; dLine++) {
            for (int dColumn = -1; dColumn <= 1; dColumn++) {
                // Below 0, size_t wraps to a huge number: the check catches it too
                size_t line = tile.line + dLine;
                size_t column = tile.column + dColumn;
                if (line >= GRID_LINES || column >= GRID_COLUMNS) {
                    continue;
                }

                // Side tiles are checked too, to not cut corners on a diagonal
                if (grid[line][column] == BLOCKED || grid[tile.line][column] == BLOCKED ||
                    grid[line][tile.column] == BLOCKED) {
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
