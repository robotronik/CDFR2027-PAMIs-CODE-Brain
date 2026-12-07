#include "logic/Logic.hpp"
#include "logic/attackerFSM.hpp"
#include "logic/defenderFSM.hpp"

#include "esp_log.h"
#include "freertos/task.h"
#include "ota/ota.hpp"

static const char* TAG = "logic";

static constexpr int PERIOD_MS = 20;
static constexpr int PRIORITY = 10; // above the LIDAR and the pathfinding
// shortcut: placeholder distance, tune it on the table (open question)
static constexpr float STOP_DISTANCE_MM = 300;

bool Logic::start() {
    if (xTaskCreatePinnedToCore(taskEntry, "logic", 4096, this, PRIORITY, nullptr, 1) != pdPASS) {
        ESP_LOGE(TAG, "cannot create task");
        return false;
    }
    return true;
}

void Logic::taskEntry(void* self) {
    static_cast<Logic*>(self)->run();
}

void Logic::run() {
    TickType_t lastWake = xTaskGetTickCount();
    while (true) {
        cycle();
        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_MS));
    }
}

// TODO: where the start signal comes from (pull cord, mast) is an open question; until then the match never starts
static bool startSignal() {
    return false;
}

static move_t runFSM(role_t role, phase_t phase, Pami& pami) {
    switch (role) {
        case ROLE_ATTACKER:
            return runAttackerFSM(phase, pami);
        case ROLE_DEFENDER:
            return runDefenderFSM(phase, pami);
    }
    return STOP;
}

void Logic::cycle() {
    std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    // A Control push holds the SPI bus, so the match waits for the OTA task
    if (!started && otaFinished() && startSignal()) {
        started = true;
        startTime = now;
        ESP_LOGI(TAG, "match started");
    }
    int64_t elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(now - startTime).count();
    move_t move = runFSM(config.role, matchPhase(started, elapsedMs), pami);

    // Avoidance is mandatory and overrides the FSM; it needs a fresh pose
    pose_t pose;
    std::vector<point_t> opponents;
    std::vector<point_t> fromMast;
    pami.table.opponents.fromLidar.get(&opponents, MAX_AGE);
    if (pami.table.opponents.fromMast.get(&fromMast, MAX_AGE)) {
        opponents.insert(opponents.end(), fromMast.begin(), fromMast.end());
    }
    if (!move.stop && (!pami.pose.get(&pose, MAX_AGE) || mustStop(pose, move.target, opponents, STOP_DISTANCE_MM))) {
        move = STOP;
    }
    uint8_t controlFlags = 0;
    pami.controlFlags.get(&controlFlags, MAX_AGE);
    send(move, controlFlags);
}

// Sends only a changed move. A command the queue dropped is not recorded, so it is sent again next cycle.
void Logic::send(const move_t& move, uint8_t controlFlags) {
    if (controlFlags & FLAG_RESTARTED) {
        hasSent = false; // the ControlBoard lost its target
    }
    bool same = hasSent && move.stop == lastSent.stop && (move.stop || samePose(move.target, lastSent.target));
    if (same) {
        return;
    }
    bool accepted = move.stop ? link.stop() : link.setTargetPos(move.target.x, move.target.y, move.target.theta);
    if (accepted) {
        hasSent = true;
        lastSent = move;
    }
}
