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
    bool couldReachGoal = true;
    TickType_t lastWake = xTaskGetTickCount();
    while (true) {
        Pose goal;
        Pose pose;
        if (pami.goal.get(&goal) && pami.pose.get(&pose, MAX_AGE)) {
            std::vector<Stone> stones;
            pami.table.stones.get(&stones); // no age limit: a stone stays where it was
            std::vector<Square> robots = knownRobots(pami.table);
            dropAttackedPami(robots, pami);
            std::vector<Pose> path = planPath(pose, goal, stones, robots);
            pami.path.set(path);
            bool reachesGoal = !path.empty() && path.back().x == goal.x && path.back().y == goal.y;
            if (!reachesGoal && couldReachGoal) {
                ESP_LOGW(TAG, "no way to the goal");
            }
            couldReachGoal = reachesGoal;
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
