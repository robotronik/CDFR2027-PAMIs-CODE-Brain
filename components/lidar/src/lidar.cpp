#include "lidar/lidar.hpp"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "lidar";

static constexpr int PERIOD_MS = 100;
static constexpr int PRIORITY = 8; // below the logic, above the pathfinding

static void lidarTask(void* arg) {
    Pami& pami = *(Pami*)arg;
    TickType_t lastWake = xTaskGetTickCount();
    while (true) {
        pose_t pose;
        if (pami.pose.get(&pose, MAX_AGE)) {
            // TODO: read the LIDAR (model and bus still open), turn its points into table positions with pose
            pami.table.opponents.fromLidar.set({});
        }
        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_MS));
    }
}

bool startLidar(Pami& pami) {
    if (xTaskCreatePinnedToCore(lidarTask, "lidar", 4096, &pami, PRIORITY, nullptr, 1) != pdPASS) {
        ESP_LOGE(TAG, "cannot create task");
        return false;
    }
    return true;
}
