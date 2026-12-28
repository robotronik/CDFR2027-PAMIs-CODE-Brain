#include "lidar/scan.hpp"

#include <algorithm>
#include <cmath>

// TODO: measure on the robot. Lidar 0° direction (rad, counter-clockwise from the robot front) and position (mm)
static constexpr float MOUNT_ANGLE = 0.0f;
static constexpr float MOUNT_X = 0.0f;
static constexpr float MOUNT_Y = 0.0f;
// TODO: check on the robot. Largest distance (mm) between two consecutive points of one object
static constexpr float GLOB_POINT_DISTANCE = 100.0f;
static constexpr size_t MIN_GLOB_POINTS = 3; // fewer is noise
// TODO: check on the table. mm: closer to a border, it is a wall or somebody. It also hides a PAMI against the border
static constexpr float TABLE_MARGIN = 150.0f;
// TODO: check on the robot. mm: lidar and mast noise, small error on our pose
static constexpr float STONE_MARGIN = 50.0f;
// TODO: check on the robot. mm: what a robot covers at 0.5 m/s in the 200 ms its position takes to come
static constexpr float ROBOT_MARGIN = 100.0f;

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

std::span<Point> dropStones(std::span<Point> points, const std::vector<Stone>& stones) {
    // The stones in the outer loop: cos and sin are computed once per stone
    for (const Stone& stone : stones) {
        float cosTheta = cosf(stone.theta);
        float sinTheta = sinf(stone.theta);
        float halfLength = stone.length / 2 + STONE_MARGIN;
        float halfWidth = stone.width / 2 + STONE_MARGIN;
        size_t kept = 0;
        for (const Point& point : points) {
            float dx = point.x - stone.center.x;
            float dy = point.y - stone.center.y;
            float along = dx * cosTheta + dy * sinTheta;
            float across = dy * cosTheta - dx * sinTheta;
            bool insideLength = fabsf(along) <= halfLength;
            bool insideWidth = fabsf(across) <= halfWidth;
            if (insideLength && insideWidth) {
                continue;
            }
            points[kept] = point;
            kept++;
        }
        points = points.first(kept);
    }
    return points;
}

std::span<Point> dropRobots(std::span<Point> points, const std::vector<Square>& robots) {
    for (const Square& robot : robots) {
        float halfDiagonal = robot.length * (float)M_SQRT2 / 2;
        float radius = halfDiagonal + ROBOT_MARGIN;
        size_t kept = 0;
        for (const Point& point : points) {
            if (std::hypot(point.x - robot.center.x, point.y - robot.center.y) <= radius) {
                continue;
            }
            points[kept] = point;
            kept++;
        }
        points = points.first(kept);
    }
    return points;
}

// glob is not empty
static Square calculateSquareFromGlob(const std::vector<Point>& glob, const Point& lidar) {
    float closest = INFINITY;
    Point mean = {0.0f, 0.0f};
    for (const Point& point : glob) {
        closest = std::min(closest, std::hypot(point.x - lidar.x, point.y - lidar.y));
        mean.x += point.x / glob.size();
        mean.y += point.y / glob.size();
    }
    float length = std::hypot(glob.back().x - glob.front().x, glob.back().y - glob.front().y);

    // The center of a square is half its seen length behind its closest point, whatever its angle
    float ratio = (closest + length / 2) / std::hypot(mean.x - lidar.x, mean.y - lidar.y);
    Point center = {lidar.x + ratio * (mean.x - lidar.x), lidar.y + ratio * (mean.y - lidar.y)};
    return {center, length};
}

static inline bool isNewGlob(const Point& last, const Point& point) {
    return !isOnTable(point) || std::hypot(point.x - last.x, point.y - last.y) > GLOB_POINT_DISTANCE;
}

std::vector<Square> findObjects(std::span<const Point> points, const Point& lidar) {
    std::vector<Square> objects;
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
                objects.push_back(calculateSquareFromGlob(currentGlob, lidar));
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
