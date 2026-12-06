#include "mast_link/mast_link.hpp"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "mast_link";

static constexpr int PERIOD_MS = 100;
static constexpr int PRIORITY = 4; // below ControlLink (5), above the OTA (1)

static void mastLinkTask(void* arg) {
    Pami& pami = *(Pami*)arg;
    TickType_t lastWake = xTaskGetTickCount();
    while (true) {
        pose_t pose;
        if (pami.pose.get(&pose, MAX_AGE)) {
            // TODO: exchange with the mast (protocol still open): send pose, receive what it sees
            pami.table.allies.set({});
            pami.table.opponents.fromMast.set({});
            pami.table.gameObjects.set({});
        }
        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_MS));
    }
}

bool startMastLink(Pami& pami) {
    if (xTaskCreatePinnedToCore(mastLinkTask, "mast_link", 4096, &pami, PRIORITY, nullptr, 0) != pdPASS) {
        ESP_LOGE(TAG, "cannot create task");
        return false;
    }
    return true;
}
