#pragma once

#include <cstdint>
#include <vector>

#include "pami/Pami.hpp"

// No IDF includes: the host tests can build this

struct __attribute__((packed)) ResponseDataNode {
        uint8_t syncAndQuality; // 8:2 quality 1:0 s/!s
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

struct ScanPoint {
        Point table;
        float distance; // mm from the lidar: globs split on range jumps
};

// Mean point of each glob of consecutive on-table points
std::vector<Point> findObjects(const std::vector<ScanPoint>& points);
