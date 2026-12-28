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

static inline void logObjects(const std::vector<Point>& objects) {
    ESP_LOGD(TAG, "%u objects", (unsigned)objects.size());
    for (const Point& object : objects) {
        ESP_LOGD(TAG, "object at x %.0f mm y %.0f mm", object.x, object.y);
    }
}

static void lidarTask(void* arg) {
    Pami& pami = *(Pami*)arg;
    std::vector<ScanPoint> rotation;
    bool rotationValid = false;
    while (true) {
        LidarPoint point;
        if (!readPoint(point)) {
            continue;
        }
        if (point.newScan) {
            if (rotationValid) {
                if (!rotation.empty()) {
                    std::vector<Point> objects = findObjects(rotation);
                    pami.table.opponents.fromLidar.set(objects);
                    logObjects(objects);
                }
            }
            rotation.clear();
            rotationValid = true;
        }
        if (point.distance <= MIN_DISTANCE_MM) {
            continue;
        }
        Pose pose;
        if (!pami.pose.get(&pose, MAX_AGE)) {
            rotationValid = false;
            continue;
        }
        rotation.push_back({toTable(point, pose), point.distance});
    }
}

bool startLidar(Pami& pami, const LidarPins& pins) {
    if (!initLidar(pins)) {
        return false;
    }
    if (xTaskCreatePinnedToCore(lidarTask, "lidar", STACK_BYTES, &pami, PRIORITY, nullptr, CORE) != pdPASS) {
        ESP_LOGE(TAG, "cannot create task");
        return false;
    }
    return true;
}
