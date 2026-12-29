#include "lidar/lidarTask.hpp"

#include <vector>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "lidar";

static constexpr int PRIORITY = 8; // below the logic, above the pathfinding
static constexpr int STACK_BYTES = 4096;
static constexpr int CORE = 1;

// TODO: estimate, measure on the robot. Closer points are the PAMI itself, and would make mustStop block every move
static constexpr float MIN_DISTANCE_MM = 60.0f;
// The C1 measures 5000 points/s and turns at 8 Hz at the slowest: 625, plus a margin
static constexpr size_t MAX_ROTATION_POINTS = 700;

static inline void logObjects(const std::vector<Robot>& objects) {
    ESP_LOGD(TAG, "%u objects", (unsigned)objects.size());
    for (const Robot& object : objects) {
        ESP_LOGD(TAG, "object at x %.0f mm y %.0f mm, %.0f mm long", object.center.x, object.center.y, object.length);
    }
}

// The points on what the mast knows are dropped: the rest is opposing PAMIs
static void publishObjects(std::vector<Point>& points, const Point& lidarPosition, TableState& table) {
    std::vector<Stone> stones;
    table.stones.get(&stones); // no age limit, like the path that avoids them: else, without the mast, each one is a robot
    dropStones(points, stones);
    std::vector<Robot> obstacles = findObjects(points, lidarPosition);
    table.obstacles.set(obstacles);
    logObjects(obstacles);

    dropRobots(points, robotsFromMast(table));
    table.opponents.pamis.set(findObjects(points, lidarPosition));
}

static void lidarTask(void* arg) {
    Pami& pami = *(Pami*)arg;
    std::vector<Point> rotation;
    rotation.reserve(MAX_ROTATION_POINTS);
    bool rotationValid = false;
    Pose lastPose;
    startScan();
    while (true) {
        LidarPoint point;
        if (!readPoint(point)) {
            startScan();
            rotationValid = false;
            continue;
        }
        if (point.newScan) {
            if (rotationValid && !rotation.empty()) {
                Point lidarPosition = toTable({0, 0, false}, lastPose);
                publishObjects(rotation, lidarPosition, pami.table);
            }
            rotation.clear();
            rotationValid = true;
        }
        if (point.distance <= MIN_DISTANCE_MM) {
            continue;
        }
        if (!pami.pose.get(&lastPose, MAX_AGE)) {
            rotationValid = false;
            continue;
        }
        if (rotation.size() < MAX_ROTATION_POINTS) { // full only if the start of a rotation was lost
            rotation.push_back(toTable(point, lastPose));
        }
    }
}

bool startLidar(Pami& pami, const LidarPins& pins) {
    initLidar(pins);
    if (xTaskCreatePinnedToCore(lidarTask, "lidar", STACK_BYTES, &pami, PRIORITY, nullptr, CORE) != pdPASS) {
        ESP_LOGE(TAG, "cannot create task");
        return false;
    }
    return true;
}
