#include "lidar/lidarTask.hpp"

#include <array>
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

static inline void logObjects(const std::vector<Square>& objects) {
    ESP_LOGD(TAG, "%u objects", (unsigned)objects.size());
    for (const Square& object : objects) {
        ESP_LOGD(TAG, "object at x %.0f mm y %.0f mm, %.0f mm long", object.center.x, object.center.y, object.length);
    }
}

// The points on what the mast knows are dropped: the rest is opposing PAMIs
static void publishObjects(std::span<Point> points, const Point& lidar, TableState& table) {
    std::vector<Stone> stones;
    table.stones.get(&stones, MAX_AGE); // none if the mast is silent: they count as obstacles
    points = dropStones(points, stones);
    std::vector<Square> obstacles = findObjects(points, lidar);
    table.obstacles.set(obstacles);
    logObjects(obstacles);

    points = dropRobots(points, robotsFromMast(table));
    table.opponents.pamis.set(findObjects(points, lidar));
}

static void lidarTask(void* arg) {
    Pami& pami = *(Pami*)arg;
    static std::array<Point, MAX_ROTATION_POINTS> rotation; // static: too big for the stack
    size_t count = 0;
    bool rotationValid = false;
    Pose pose; // the last one read
    startScan();
    while (true) {
        LidarPoint point;
        if (!readPoint(point)) {
            // It wasn't ready at boot, or lost its power for a moment: it only scans when asked
            startScan();
            rotationValid = false;
            continue;
        }
        if (point.newScan) {
            if (rotationValid && count > 0) {
                Point lidar = toTable({0, 0, false}, pose);
                publishObjects({rotation.data(), count}, lidar, pami.table);
            }
            count = 0;
            rotationValid = true;
        }
        if (point.distance <= MIN_DISTANCE_MM) {
            continue;
        }
        if (!pami.pose.get(&pose, MAX_AGE)) {
            rotationValid = false;
            continue;
        }
        if (count < MAX_ROTATION_POINTS) { // full only if the start of a rotation was lost
            rotation[count] = toTable(point, pose);
            count++;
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
