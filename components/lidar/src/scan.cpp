#include "lidar/scan.hpp"

#include <algorithm>
#include <cmath>

// TODO: measure on the robot. Lidar 0° direction (rad, counter-clockwise from the robot front) and position (mm)
constexpr float MOUNT_ANGLE = 0.0f;
constexpr float MOUNT_X = 0.0f;
constexpr float MOUNT_Y = 0.0f;
// TODO: check on the robot. Largest distance (mm) between two consecutive points of one object
constexpr float GLOB_POINT_DISTANCE = 100.0f;
constexpr size_t MIN_GLOB_POINTS = 3; // fewer is noise
// TODO: check on the table. mm: closer to a border, it is a wall or somebody. It also hides a PAMI against the border.
// Smaller, our two PAMIs in a stable see each other: each waits for the other, and none leaves
constexpr float TABLE_MARGIN = 150.0f;
// TODO: check on the robot. mm: lidar and mast noise, small error on our pose
constexpr float STONE_MARGIN = 50.0f;
// TODO: check on the robot. mm: what a robot covers at 0.5 m/s in the 200 ms its position takes to come
constexpr float ROBOT_MARGIN = 100.0f;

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

static inline bool isAwayFromTableBorders(const Point& point) {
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

// For the stones and the robots the mast sees, we use its data, not the lidar's
std::span<Point> dropStones(std::span<Point> points, const std::vector<Stone>& stones) {
    for (const Stone& stone : stones) {
        float cosTheta = cosf(stone.theta);
        float sinTheta = sinf(stone.theta);
        float halfLength = stone.length / 2 + STONE_MARGIN;
        float halfWidth = stone.width / 2 + STONE_MARGIN;
        auto end = std::remove_if(points.begin(), points.end(), [&](const Point& point) {
            float dx = point.x - stone.center.x;
            float dy = point.y - stone.center.y;
            float along = dx * cosTheta + dy * sinTheta;
            float across = dy * cosTheta - dx * sinTheta;
            bool insideLength = fabsf(along) <= halfLength;
            bool insideWidth = fabsf(across) <= halfWidth;
            return insideLength && insideWidth;
        });
        points = {points.begin(), end};
    }
    return points;
}

std::span<Point> dropRobots(std::span<Point> points, const std::vector<Robot>& robots) {
    for (const Robot& robot : robots) {
        float halfDiagonal = robot.length * (float)M_SQRT2 / 2;
        float radius = halfDiagonal + ROBOT_MARGIN;
        auto end = std::remove_if(points.begin(), points.end(), [&](const Point& point) {
            return std::hypot(point.x - robot.center.x, point.y - robot.center.y) <= radius;
        });
        points = {points.begin(), end};
    }
    return points;
}

// The glob: count points in a row, at least one. It can go past the end of the rotation, back to its beginning
static Robot calculateRobotFromGlob(std::span<const Point> points, size_t start, size_t count, const Point& lidarPosition) {
    float closest = INFINITY;
    Point mean = {};
    for (size_t i = start; i < start + count; i++) {
        const Point& point = points[i % points.size()];
        closest = std::min(closest, std::hypot(point.x - lidarPosition.x, point.y - lidarPosition.y));
        mean.x += point.x / count;
        mean.y += point.y / count;
    }
    const Point& first = points[start % points.size()];
    const Point& last = points[(start + count - 1) % points.size()];
    float length = std::hypot(last.x - first.x, last.y - first.y);

    // The center of a square is half its seen length behind its closest point, whatever its angle
    float direction = std::atan2(mean.y - lidarPosition.y, mean.x - lidarPosition.x);
    float distance = closest + length / 2;
    Point center = {lidarPosition.x + distance * std::cos(direction), lidarPosition.y + distance * std::sin(direction)};
    return {center, length};
}

static inline bool isNewGlob(const Point& last, const Point& point) {
    return !isAwayFromTableBorders(point) || std::hypot(point.x - last.x, point.y - last.y) > GLOB_POINT_DISTANCE;
}

std::vector<Robot> findObjects(std::span<const Point> points, const Point& lidarPosition) {
    std::vector<Robot> objects;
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

    size_t globStart = start;
    size_t globCount = 0;
    Point lastPoint = points[start];
    // Start at that point and go around the whole rotation, plus one step to close the last glob
    for (size_t i = 0; i <= points.size(); i++) {
        const Point& point = points[(start + i) % points.size()];
        bool isOver = (i == points.size());
        if (isOver || isNewGlob(lastPoint, point)) {
            if (globCount >= MIN_GLOB_POINTS) {
                objects.push_back(calculateRobotFromGlob(points, globStart, globCount, lidarPosition));
            }
            globCount = 0;
        }
        if (isAwayFromTableBorders(point)) {
            if (globCount == 0) {
                globStart = start + i;
            }
            globCount++;
        }
        lastPoint = point;
    }
    return objects;
}
