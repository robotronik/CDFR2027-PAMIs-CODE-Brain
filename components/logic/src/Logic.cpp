#include "logic/Logic.hpp"

#include "esp_log.h"
#include "freertos/task.h"
#include "ota/ota.hpp"

static const char* TAG = "logic";

static constexpr int PERIOD_MS = 20;
static constexpr int PRIORITY = 10; // above LidarTask and PathfindingTask, the other core 1 tasks
// Older data is treated as absent (ControlBoard unplugged, LIDAR silent, mast Wi-Fi down)
static constexpr std::chrono::milliseconds MAX_AGE{500};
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

// One FSM per role. Each writes the goal to drive to, or returns false to stay still.
// TODO: reach the diagonal moat, then dodge late along it, away from the opposing defender
static bool diagonalAttacker(phase_t phase, const pose_t& pose, pose_t* goal) {
    return false;
}

// TODO: reach the center moat, then dodge late along it, away from the opposing defender
static bool centerAttacker(phase_t phase, const pose_t& pose, pose_t* goal) {
    return false;
}

// TODO: spot the opposing PAMIs in the stable, pivot 85-90 s, intercept 90-95 s, arm deployed 95-100 s
static bool defender(phase_t phase, const pose_t& pose, pose_t* goal) {
    return false;
}

static bool chooseGoal(role_t role, phase_t phase, const pose_t& pose, pose_t* goal) {
    switch (role) {
    case ROLE_DIAGONAL_ATTACKER:
        return diagonalAttacker(phase, pose, goal);
    case ROLE_CENTER_ATTACKER:
        return centerAttacker(phase, pose, goal);
    case ROLE_DEFENDER:
        return defender(phase, pose, goal);
    }
    return false;
}

static bool samePose(const pose_t& a, const pose_t& b) {
    return a.x == b.x && a.y == b.y && a.theta == b.theta;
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
    phase_t phase = matchPhase(started, elapsedMs);
    if (phase == PHASE_WAITING) {
        return;
    }

    // Snapshot: the rest of the cycle works on these copies only
    pose_t pose;
    bool hasPose = pami.pose.get(&pose, MAX_AGE);
    uint8_t controlFlags = 0;
    pami.controlFlags.get(&controlFlags, MAX_AGE);
    std::vector<point_t> opponents;
    std::vector<point_t> fromMast;
    pami.table.opponents.fromLidar.get(&opponents, MAX_AGE);
    if (pami.table.opponents.fromMast.get(&fromMast, MAX_AGE)) {
        opponents.insert(opponents.end(), fromMast.begin(), fromMast.end());
    }
    trajectory_t trajectory;
    bool hasTrajectory = pami.trajectory.get(&trajectory, MAX_AGE);

    // Stop unless the FSM sets a goal and the pathfinding has a trajectory to it
    move_t move = {true, {}};
    pose_t goal;
    if (phase != PHASE_FINISHED && hasPose && chooseGoal(config.role, phase, pose, &goal)) {
        pami.goal.set(goal);
        if (hasTrajectory && samePose(trajectory.goal, goal) && !trajectory.points.empty()) {
            move = {false, trajectory.points.front()};
        }
    }
    // Whatever the FSM and the pathfinding say: avoidance is mandatory
    if (!move.stop && mustStop(pose, move.target, opponents, STOP_DISTANCE_MM)) {
        move.stop = true;
    }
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
