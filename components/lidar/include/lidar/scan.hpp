#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "pami/Pami.hpp"

// No IDF includes: the host tests build this

struct __attribute__((packed)) ResponseDataNode {
        uint8_t syncAndQuality; // bits 7 to 2: quality, bit 1: !newScan, bit 0: newScan
        uint16_t angle;
        uint16_t distance;
};
static_assert(sizeof(ResponseDataNode) == 5);

struct LidarPoint {
        float angle;    // degrees, clockwise seen from above
        float distance; // mm, 0 = no measurement
        bool newScan;   // first point of a new rotation
};

// Checks the node's sync and check bits, then converts it. False if the node is misaligned.
bool decodeNode(const ResponseDataNode& node, LidarPoint& point);

// A lidar point in the table frame. pose: the robot's when the point was read.
Point toTable(const LidarPoint& point, const Pose& pose);

// Both move the points to keep to the front of points, in the same order, and return them.
// Without the points that are on a stone
std::span<Point> dropStones(std::span<Point> points, const std::vector<Stone>& stones);
// Without the points that are on a robot. Its angle isn't known
std::span<Point> dropRobots(std::span<Point> points, const std::vector<Square>& robots);

// Each object seen. points: one rotation, in the order they were read. lidar: its position. Both in the table frame
std::vector<Square> findObjects(std::span<const Point> points, const Point& lidar);
