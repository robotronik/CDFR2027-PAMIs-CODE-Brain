#include "lidar/lidarTask.hpp"

#include <cmath>
#include <vector>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "lidar";

static constexpr int PRIORITY = 8; // below the logic, above the pathfinding

// TODO: measure on the robot. Lidar 0° direction (rad, counter-clockwise from the robot front) and position (mm)
static constexpr float MOUNT_ANGLE = 0.0f;
static constexpr float MOUNT_X = 0.0f;
static constexpr float MOUNT_Y = 0.0f;
// TODO: measure on the robot. Closer points are the PAMI itself, and would make mustStop block every move
static constexpr float MIN_DISTANCE_MM = 0.0f;

static Point toTable(const LidarPoint& point, const Pose& pose) {
    float angle = MOUNT_ANGLE - point.angle * (float)M_PI / 180.0f; // lidar angles are clockwise
    float x = MOUNT_X + point.distance * cosf(angle);
    float y = MOUNT_Y + point.distance * sinf(angle);
    return {pose.x + x * cosf(pose.theta) - y * sinf(pose.theta),
            pose.y + x * sinf(pose.theta) + y * cosf(pose.theta)};
}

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
            std::vector<Point> points;
            for (const LidarPoint& p : rotation) {
                points.push_back(toTable(p, pose));
            }
            // TODO: rather than push a list of points to table.opponents
            // execute an algorithm to glob points and determine actual objects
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
