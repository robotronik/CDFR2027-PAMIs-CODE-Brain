#include "logic/LogicTask.hpp"

#include <inttypes.h>

#include <algorithm>

#include "esp_log.h"
#include "freertos/task.h"
#include "ota/ota.hpp"

static const char* TAG = "logic";

static constexpr int PERIOD_MS = 20;
static constexpr int PRIORITY = 10; // above the LIDAR and the pathfinding
static constexpr int STACK_BYTES = 4096;
static constexpr int CORE = 1;

static inline bool samePose(const Pose& a, const Pose& b) {
    return a.x == b.x && a.y == b.y && a.theta == b.theta;
}

// STOP until the pathfinding has a path to goal
static Move driveTo(Pami& pami, const Pose& goal) {
    pami.goal.set(goal);
    std::vector<Pose> path;
    if (!pami.path.get(&path, MAX_AGE) || path.empty() || !samePose(path.back(), goal)) {
        return STOP;
    }
    return {false, path.front()};
}

bool LogicTask::start() {
    if (xTaskCreatePinnedToCore(taskEntry, "logic", STACK_BYTES, this, PRIORITY, nullptr, CORE) != pdPASS) {
        ESP_LOGE(TAG, "cannot create task");
        return false;
    }
    return true;
}

void LogicTask::taskEntry(void* self) {
    static_cast<LogicTask*>(self)->run();
}

void LogicTask::run() {
    TickType_t lastWake = xTaskGetTickCount();
    while (true) {
        cycle();
        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_MS));
    }
}

void LogicTask::cycle() {
    std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    updateStart(now);
    if (started && !sendStartPose()) {
        return;
    }
    Phase phase = updatePhase(now);
    handleRestart();

    RobotState state = readState();
    Goal goal = role.run(phase, state);
    Move move = goal.pose ? driveTo(pami, *goal.pose) : STOP;
    send(applyEmergencyStop(move, state));
    sendServos(goal);
}

void LogicTask::updateStart(std::chrono::steady_clock::time_point now) {
    if (started) {
        return;
    }
    // A Control push holds the SPI bus, so the match waits for the OTA task
    if (!otaFinished()) {
        return;
    }
    // The mast repeats it until we start: an older one comes from a cord pulled by mistake
    if (!pami.startTime.get(&startTime, MAX_AGE)) {
        return;
    }
    int64_t elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(now - startTime).count();
    // Booted during the attack: not at its start pose any more, so it stays still
    if (matchPhase(true, elapsedMs) != Phase::Stable) {
        if (!hasRefusedStart) {
            ESP_LOGW(TAG, "start refused: too late in the match");
            hasRefusedStart = true;
        }
        return;
    }
    started = true;
    ESP_LOGI(TAG, "match started %" PRId64 " ms ago", elapsedMs);
}

// False while the queue is full: no move until the ControlBoard has the table frame
bool LogicTask::sendStartPose() {
    if (pami.hasStarted) {
        return true;
    }
    Team team;
    if (!pami.team.get(&team)) {
        return false;
    }
    Pose pose = startPose(config, team);
    if (!link.setPose(pose.x, pose.y, pose.theta)) {
        return false;
    }
    ESP_LOGI(TAG, "start pose sent, %s team", team == Team::Blue ? "blue" : "yellow");
    pami.hasStarted = true;
    return true;
}

Phase LogicTask::updatePhase(std::chrono::steady_clock::time_point now) {
    int64_t elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(now - startTime).count();
    Phase phase = matchPhase(started, elapsedMs);
    if (phase != lastPhase) {
        ESP_LOGI(TAG, "phase: %s", phaseName(phase));
        lastPhase = phase;
    }
    return phase;
}

void LogicTask::handleRestart() {
    if (!pami.controlRestarted.exchange(false)) {
        return;
    }
    hasSent = false; // the ControlBoard lost its target and servo angles
    for (std::optional<uint8_t>& servo : servos) {
        servo.reset();
    }
}

RobotState LogicTask::readState() {
    RobotState state;
    Pose pose;
    if (pami.pose.get(&pose, MAX_AGE)) {
        state.pose = pose;
    }
    std::copy(std::begin(servos), std::end(servos), std::begin(state.servos));
    return state;
}

// May conflict with pathfinding, rework later?
// TODO: handle mast
Move LogicTask::applyEmergencyStop(const Move& move, const RobotState& state) {
    bool blocked = false;
    if (!move.stop) {
        std::vector<Square> opponents;
        pami.table.opponents.fromLidar.get(&opponents, MAX_AGE);
        blocked = !state.pose || mustStop(*state.pose, move.target, opponents, STOP_DISTANCE_MM);
    }
    if (blocked && !emergencyStop) {
        ESP_LOGW(TAG, "emergency stop: %s", state.pose ? "opponent ahead" : "no pose");
    } else if (!blocked && emergencyStop) {
        ESP_LOGI(TAG, "emergency stop ended");
    }
    emergencyStop = blocked;
    return blocked ? STOP : move;
}

static inline bool isSameMove(const Move& a, const Move& b) {
    if (a.stop || b.stop) {
        return a.stop == b.stop;
    }
    return samePose(a.target, b.target);
}

// Sends only a changed move. A command the queue dropped is not recorded, so it is sent again next cycle.
void LogicTask::send(const Move& move) {
    if (hasSent && isSameMove(move, lastSent)) {
        return;
    }
    bool isMoveQueued = move.stop ? link.stop() : link.setTargetPose(move.target.x, move.target.y, move.target.theta);
    if (isMoveQueued) {
        hasSent = true;
        lastSent = move;
    }
}

void LogicTask::sendServos(const Goal& goal) {
    for (uint8_t id = 0; id < SERVO_COUNT; id++) {
        if (goal.servos[id] && goal.servos[id] != servos[id] && link.setServo(id, *goal.servos[id])) {
            servos[id] = goal.servos[id];
        }
    }
}
