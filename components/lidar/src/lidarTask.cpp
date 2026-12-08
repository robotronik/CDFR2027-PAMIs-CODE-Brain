#include "lidar/lidarTask.hpp"

#include <vector>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "lidar";

static constexpr int PRIORITY = 8; // below the logic, above the pathfinding

// TODO: measure on the robot. Closer points are the PAMI itself, and would make mustStop block every move
static constexpr float MIN_DISTANCE_MM = 0.0f;

// Publishes one rotation at a time, each point converted with the pose when it was read
static void lidarTask(void* arg) {
    Pami& pami = *(Pami*)arg;
    std::vector<ScanPoint> rotation;
    bool complete = false; // every point had a pose: else publishing would claim fresh empty space
    while (true) {
        LidarPoint point;
        if (!readPoint(point)) {
            continue;
        }
        if (point.newScan) {
            if (complete && !rotation.empty()) {
                pami.table.opponents.fromLidar.set(findObjects(rotation));
            }
            rotation.clear();
            complete = true;
        }
        if (point.distance <= MIN_DISTANCE_MM) {
            continue;
        }
        Pose pose;
        if (!pami.pose.get(&pose, MAX_AGE)) {
            complete = false;
            continue;
        }
        rotation.push_back({toTable(point, pose), point.distance});
    }
}

bool startLidar(Pami& pami, const LidarPins& pins) {
    if (!initLidar(pins)) {
        return false;
    }
    if (xTaskCreatePinnedToCore(lidarTask, "lidar", 4096, &pami, PRIORITY, nullptr, 1) != pdPASS) {
        ESP_LOGE(TAG, "cannot create task");
        return false;
    }
    return true;
}
