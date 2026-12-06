#include "pathfinding/pathfinding.hpp"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "pathfinding/path.hpp"

static const char* TAG = "pathfinding";

// Blocking between runs lets core 1's idle task feed the watchdog
static constexpr int PERIOD_MS = 100;
static constexpr int PRIORITY = 2; // below the logic and the LIDAR

static void pathfindingTask(void* arg) {
    Pami& pami = *(Pami*)arg;
    TickType_t lastWake = xTaskGetTickCount();
    while (true) {
        pose_t goal;
        pose_t pose;
        // TODO: read the opponents and game objects too, once planPath avoids them
        if (pami.goal.get(&goal) && pami.pose.get(&pose, MAX_AGE)) {
            pami.trajectory.set(planPath(pose, goal));
        }
        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_MS));
    }
}

bool startPathfinding(Pami& pami) {
    if (xTaskCreatePinnedToCore(pathfindingTask, "pathfinding", 4096, &pami, PRIORITY, nullptr, 1) != pdPASS) {
        ESP_LOGE(TAG, "cannot create task");
        return false;
    }
    return true;
}
