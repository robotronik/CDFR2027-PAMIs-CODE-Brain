#include "lidar/lidarTask.hpp"

#include <vector>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "lidar";

static constexpr int PRIORITY = 8; // below the logic, above the pathfinding

// TODO: measure on the robot. Closer points are the PAMI itself, and would make mustStop block every move
static constexpr float MIN_DISTANCE_MM = 0.0f;

// Publishes one rotation at a time, converted with the pose at its end
static void lidarTask(void* arg) {
    Pami& pami = *(Pami*)arg;
    std::vector<LidarPoint> rotation;
    while (true) {
        LidarPoint point;
        if (!readPoint(point)) {
            continue;
        }
        Pose pose;
        if (point.newScan && !rotation.empty() && pami.pose.get(&pose, MAX_AGE)) {
            std::vector<Point> points = findObjects(rotation, pose);
            pami.table.opponents.fromLidar.set(points);
        }
        if (point.newScan) {
            rotation.clear();
        }
        if (point.distance > MIN_DISTANCE_MM) {
            rotation.push_back(point);
        }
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
