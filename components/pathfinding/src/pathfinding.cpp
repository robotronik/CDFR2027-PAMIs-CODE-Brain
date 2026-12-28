#include "pathfinding/pathfinding.hpp"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "pathfinding/path.hpp"

static const char* TAG = "pathfinding";

// Blocking between runs lets core 1's idle task feed the watchdog
static constexpr int PERIOD_MS = 100;
static constexpr int PRIORITY = 2; // below the logic and the LIDAR
static constexpr int STACK_BYTES = 4096;
static constexpr int CORE = 1;

static void pathfindingTask(void* arg) {
    Pami& pami = *(Pami*)arg;
    TickType_t lastWake = xTaskGetTickCount();
    while (true) {
        Pose goal;
        Pose pose;
        if (pami.goal.get(&goal) && pami.pose.get(&pose, MAX_AGE)) {
            std::vector<Stone> stones;
            pami.table.stones.get(&stones); // no age limit: a stone stays where it was
            std::vector<Square> robots = robotsFromMast(pami.table);
            std::vector<Square> opponents;
            if (pami.table.opponents.pamis.get(&opponents, MAX_AGE)) {
                robots.insert(robots.end(), opponents.begin(), opponents.end());
            }
            pami.path.set(planPath(pose, goal, stones, robots));
        }
        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_MS));
    }
}

bool startPathfinding(Pami& pami) {
    if (xTaskCreatePinnedToCore(pathfindingTask, "pathfinding", STACK_BYTES, &pami, PRIORITY, nullptr, CORE) != pdPASS) {
        ESP_LOGE(TAG, "cannot create task");
        return false;
    }
    return true;
}
