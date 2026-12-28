#include "lidar/scan.hpp"

#include <cmath>

// TODO: measure on the robot. Lidar 0° direction (rad, counter-clockwise from the robot front) and position (mm)
static constexpr float MOUNT_ANGLE = 0.0f;
static constexpr float MOUNT_X = 0.0f;
static constexpr float MOUNT_Y = 0.0f;
// TODO: check on the robot. Largest distance (mm) between two consecutive points of one object
static constexpr float GLOB_POINT_DISTANCE = 100.0f;
static constexpr size_t MIN_GLOB_POINTS = 3; // fewer is noise
static constexpr float TABLE_MARGIN = 150.0f;

bool decodeNode(const ResponseDataNode& node, LidarPoint& point) {
    bool start = node.syncAndQuality & 0x1;
    bool inverseStart = node.syncAndQuality & 0x2;
    bool check = node.angle & 0x1;
    if (start == inverseStart || !check) {
        return false;
    }
    point.angle = (node.angle >> 1) / 64.0f;
    point.distance = node.distance / 4.0f;
    point.newScan = start;
    return true;
}

static inline bool isOnTable(const Point& point) {
    bool insideWidth = fabsf(point.x) < TABLE_HALF_WIDTH - TABLE_MARGIN;
    bool insideLength = fabsf(point.y) < TABLE_HALF_LENGTH - TABLE_MARGIN;
    return insideWidth && insideLength;
}

Point toTable(const LidarPoint& point, const Pose& pose) {
    float angle = MOUNT_ANGLE - point.angle * (float)M_PI / 180.0f; // lidar angles are clockwise
    float x = MOUNT_X + point.distance * cosf(angle);
    float y = MOUNT_Y + point.distance * sinf(angle);
    return {pose.x + x * cosf(pose.theta) - y * sinf(pose.theta),
            pose.y + x * sinf(pose.theta) + y * cosf(pose.theta)};
}

// glob is not empty
static Point calculateMeanPointFromGlob(const std::vector<Point>& glob) {
    Point meanPoint = {0.0f, 0.0f};
    for (const Point& point : glob) {
        meanPoint.x += point.x;
        meanPoint.y += point.y;
    }
    meanPoint.x /= glob.size();
    meanPoint.y /= glob.size();
    return meanPoint;
}

static inline bool isNewGlob(const Point& last, const Point& point) {
    return !isOnTable(point) || std::hypot(point.x - last.x, point.y - last.y) > GLOB_POINT_DISTANCE;
}

std::vector<Point> findObjects(std::span<const Point> points) {
    std::vector<Point> objects;
    if (points.empty()) {
        return objects;
    }
    // Find the first point that begins a new glob: the rotation itself can begin in the middle of an object
    size_t start = 0;
    for (size_t i = 1; i < points.size(); i++) {
        if (isNewGlob(points[i - 1], points[i])) {
            start = i;
            break;
        }
    }

    std::vector<Point> currentGlob;
    Point lastPoint = points[start];
    // Start at that point and go around the whole rotation, plus one step to close the last glob
    for (size_t i = 0; i <= points.size(); i++) {
        const Point& point = points[(start + i) % points.size()];
        bool isOver = i == points.size();
        if (isOver || isNewGlob(lastPoint, point)) {
            if (currentGlob.size() >= MIN_GLOB_POINTS) {
                objects.push_back(calculateMeanPointFromGlob(currentGlob));
            }
            currentGlob.clear();
        }
        if (isOnTable(point)) {
            currentGlob.push_back(point);
        }
        lastPoint = point;
    }
    return objects;
}
