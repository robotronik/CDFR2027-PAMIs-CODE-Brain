#pragma once

#include <cstdint>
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

// Erases the points that are on a stone
void dropStones(std::vector<Point>& points, const std::vector<Stone>& stones);
// Erases the points that are on a robot, whatever its angle
void dropRobots(std::vector<Point>& points, const std::vector<Square>& robots);

// Each object seen. points: one rotation, in the order they were read. lidar: its position. Both in the table frame
std::vector<Square> findObjects(const std::vector<Point>& points, const Point& lidar);
