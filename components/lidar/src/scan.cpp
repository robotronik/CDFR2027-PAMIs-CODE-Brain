#include "lidar/scan.hpp"

#include <cmath>

// TODO: measure on the robot. Lidar 0° direction (rad, counter-clockwise from the robot front) and position (mm)
static constexpr float MOUNT_ANGLE = 0.0f;
static constexpr float MOUNT_X = 0.0f;
static constexpr float MOUNT_Y = 0.0f;
// TODO: threshold where a new glob begins
static constexpr float GLOB_POINT_DISTANCE = 50.0f;
static constexpr size_t MIN_GLOB_POINTS = 3; // fewer is noise
// TODO: may be moved so other modules can also use these
static constexpr float TABLE_MARGIN = 150.0f;
static constexpr float TABLE_HALF_WIDTH = 1000.0f; // x
static constexpr float TABLE_HALF_LENGTH = 1500.0f; // y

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

static bool isOnTable(const Point& point) {
    return fabsf(point.x) < TABLE_HALF_WIDTH - TABLE_MARGIN && fabsf(point.y) < TABLE_HALF_LENGTH - TABLE_MARGIN;
}

static Point toTable(const LidarPoint& point, const Pose& pose) {
    float angle = MOUNT_ANGLE - point.angle * (float)M_PI / 180.0f; // lidar angles are clockwise
    float x = MOUNT_X + point.distance * cosf(angle);
    float y = MOUNT_Y + point.distance * sinf(angle);
    return {pose.x + x * cosf(pose.theta) - y * sinf(pose.theta),
            pose.y + x * sinf(pose.theta) + y * cosf(pose.theta)};
}

static Point calculateMeanPointFromGlob(const std::vector<LidarPoint>& glob, const Pose& pose) {
    Point meanPoint = {0.0f, 0.0f};
    size_t globSize = glob.size();
    if (globSize == 0) {
        return meanPoint;
    }
    for (const LidarPoint& point : glob) {
        Point pointInTableFrame = toTable(point, pose);
        meanPoint.x += pointInTableFrame.x;
        meanPoint.y += pointInTableFrame.y;
    }
    meanPoint.x /= globSize;
    meanPoint.y /= globSize;
    return meanPoint;
}

std::vector<Point> findObjects(const std::vector<LidarPoint>& points, const Pose& pose) {
    std::vector<Point> objects;
    std::vector<LidarPoint> currentGlob;
    if (points.size() == 0) {
        return objects;
    }
    LidarPoint lastPoint = points[0];
    for (const LidarPoint& point : points) {
        bool onTable = isOnTable(toTable(point, pose));
        bool newGlob = !onTable || fabsf(point.distance - lastPoint.distance) > GLOB_POINT_DISTANCE;
        if (newGlob) {
            if (currentGlob.size() >= MIN_GLOB_POINTS) {
                Point meanPoint = calculateMeanPointFromGlob(currentGlob, pose);
                objects.push_back(meanPoint);
            }
            currentGlob.clear();
        }
        if (onTable) {
            currentGlob.push_back(point);
        }
        lastPoint = point;
    }
    // the last glob has no point after it to close it
    if (currentGlob.size() >= MIN_GLOB_POINTS) {
        objects.push_back(calculateMeanPointFromGlob(currentGlob, pose));
    }
    return objects;
}
