#include "logic/logicTask.hpp"

#include <inttypes.h>

#include <algorithm>
#include <chrono>
#include <cmath>

#include "controlLink/controlLink.hpp"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "logic/match.hpp"
#include "ota/ota.hpp"

static const char* TAG = "logic";

constexpr int PERIOD_MS = 20;
// 0.5 s. Longer, the attackers take fewer moats in simulation. Shorter, they pass closer to crossing robots
constexpr int PARKED_CYCLES = 500 / PERIOD_MS;
constexpr int PRIORITY = 10; // above the LIDAR and the pathfinding
constexpr int STACK_BYTES = 4096;
constexpr int CORE = 1;

// mm. The defender's goal moves: a path that ends this close to it is still good
constexpr float GOAL_TOLERANCE = 200;
// mm. At rest, the ControlBoard answers with the pose we sent. Further, it hasn't taken it yet
constexpr float START_TOLERANCE = 10;

// Between two start times. Less is the same start signal, that came late: we still stop before 100 s
constexpr std::chrono::milliseconds NEW_MATCH_GAP{1000};

static Pami* pami;
static Role* role;
static const PamiConfig* config;

static std::chrono::steady_clock::time_point startTime;
static Team team = Team::Blue; // read once, at the start: the mast repeats it during the match
static int closeCycles = 0; // up while something is close ahead, down while nothing is
static bool hasSent = false;
static std::optional<Pose> lastTarget; // last move sent. Empty: a stop
static std::optional<uint8_t> servos[SERVO_COUNT]; // last angle sent

static inline bool isSamePose(const Pose& a, const Pose& b) {
    return a.x == b.x && a.y == b.y && a.theta == b.theta;
}

static inline bool isNear(const Pose& a, const Pose& b) {
    return std::hypot(a.x - b.x, a.y - b.y) < GOAL_TOLERANCE;
}

// Empty (stop) until the pathfinding has a path to goal
static std::optional<Pose> driveTo(const Pose& goal) {
    pami->goal.set(goal);
    std::vector<Pose> path;
    if (!pami->path.get(&path, MAX_AGE) || path.empty() || !isNear(path.back(), goal)) {
        return {};
    }
    return path.front();
}

// The match starts once the ControlBoard is at the start pose, in the table frame
static void updateStart(std::chrono::steady_clock::time_point now) {
    static bool hasRefusedStart = false;
    static bool hasSentPose = false;
    // A Control push holds the SPI bus, so the match waits for the OTA task
    if (!otaFinished()) {
        return;
    }
    // The mast repeats the start: an old one comes from a cord pulled by mistake
    std::chrono::steady_clock::time_point mastStart;
    if (!pami->startTime.get(&mastStart, MAX_AGE)) {
        return;
    }
    if (pami->hasStarted) {
        // Earlier than ours counts too: ours came from a signal that was very late
        if (std::chrono::abs(mastStart - startTime) < NEW_MATCH_GAP) {
            return;
        }
        ESP_LOGW(TAG, "new start signal: the match starts again");
        pami->hasStarted = false;
        hasSentPose = false;
        role->reset();
    }
    startTime = mastStart;
    int64_t elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(now - startTime).count();
    // The cord was pulled over 85 s ago: we rebooted during the attack, and aren't at our start pose any more
    if (matchPhase(true, elapsedMs) != Phase::Stable) {
        if (!hasRefusedStart) {
            ESP_LOGW(TAG, "start refused: too late in the match");
            hasRefusedStart = true;
        }
        return;
    }
    if (!pami->team.get(&team)) {
        return;
    }
    Pose start = teamPose(config->start, team);
    Pose pose;
    bool isAtStart = pami->pose.get(&pose, MAX_AGE) && std::hypot(pose.x - start.x, pose.y - start.y) < START_TOLERANCE;
    // Until the ControlBoard answers with it: a frame can be lost
    if (!hasSentPose || !isAtStart) {
        hasSentPose = sendPose(start);
        return;
    }
    pami->hasStarted = true;
    ESP_LOGI(TAG, "match started %" PRId64 " ms ago, %s team", elapsedMs, team == Team::Blue ? "blue" : "yellow");
}

static Phase updatePhase(std::chrono::steady_clock::time_point now) {
    static Phase lastPhase = Phase::Waiting;
    int64_t elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(now - startTime).count();
    Phase phase = matchPhase(pami->hasStarted, elapsedMs);
    if (phase != lastPhase) {
        ESP_LOGI(TAG, "phase: %s", phaseName(phase));
        lastPhase = phase;
    }
    return phase;
}

static void handleRestart() {
    if (!pami->controlRestarted.exchange(false)) {
        return;
    }
    // After a power cut, the ControlBoard's pose is back to 0, 0, 0
    Pose lastPose;
    if (pami->hasStarted && pami->pose.get(&lastPose)) {
        sendPose(lastPose);
    }
    hasSent = false; // the ControlBoard lost its target and servo angles
    for (std::optional<uint8_t>& servo : servos) {
        servo.reset();
    }
}

static RobotState readState() {
    RobotState state;
    Pose pose;
    if (pami->pose.get(&pose, MAX_AGE)) {
        state.pose = pose;
    }

    state.start = teamPose(config->start, team);
    state.post = teamPose(config->post, team);

    state.robots = knownRobots(pami->table);
    state.opposingPamis = opposingPamis(pami->table);
    return state;
}

enum class Danger {
    None,
    NoPose,
    NoLidar,
    ObstacleAhead,
};

static const char* dangerName(Danger danger) {
    switch (danger) {
        case Danger::None:
            return "none";
        case Danger::NoPose:
            return "no pose";
        case Danger::NoLidar:
            return "no lidar";
        case Danger::ObstacleAhead:
            return "obstacle ahead";
    }
    return "?";
}

// target: empty for a stop
static Danger findDanger(const std::optional<Pose>& target, const RobotState& state) {
    if (!state.pose) {
        return Danger::NoPose;
    }
    std::vector<Robot> obstacles;
    if (!pami->table.currentLidarObstacles.get(&obstacles, MAX_AGE)) {
        return Danger::NoLidar;
    }
    dropAttackedPami(obstacles, *pami);

    bool isBlocked = target && mustStop(*state.pose, *target, obstacles, STOP_DISTANCE_MM);
    if (isBlocked) {
        closeCycles = std::min(closeCycles + 1, PARKED_CYCLES);
    } else {
        closeCycles = std::max(closeCycles - 1, 0); // not 0 at once: the lidar noise hides an obstacle for a moment
    }
    if (isBlocked && closeCycles == PARKED_CYCLES) {
        isBlocked = isLaneBlocked(*state.pose, *target, obstacles, STOP_DISTANCE_MM);
    }
    return isBlocked ? Danger::ObstacleAhead : Danger::None;
}

static std::optional<Pose> applyEmergencyStop(const std::optional<Pose>& target, const RobotState& state) {
    static Danger lastDanger = Danger::None;
    Danger danger = findDanger(target, state);
    if (danger != lastDanger) {
        ESP_LOGW(TAG, "emergency stop: %s", dangerName(danger));
        lastDanger = danger;
    }
    return danger == Danger::None ? target : std::nullopt;
}

static inline bool isSameMove(const std::optional<Pose>& a, const std::optional<Pose>& b) {
    if (!a || !b) {
        return a.has_value() == b.has_value();
    }
    return isSamePose(*a, *b);
}

// Sends only a changed move. A command the queue dropped is not recorded, so it is sent again next cycle.
static void sendMove(const std::optional<Pose>& target) {
    if (hasSent && isSameMove(target, lastTarget)) {
        return;
    }
    bool isMoveQueued = target ? sendTargetPose(*target) : sendStop();
    if (isMoveQueued) {
        hasSent = true;
        lastTarget = target;
    }
}

static void sendServos(const Goal& goal) {
    for (uint8_t id = 0; id < SERVO_COUNT; id++) {
        if (goal.servos[id] && goal.servos[id] != servos[id] && sendServo(id, *goal.servos[id])) {
            servos[id] = goal.servos[id];
        }
    }
}

static void cycle() {
    std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    updateStart(now);
    Phase phase = updatePhase(now);
    handleRestart();

    RobotState state = readState();
    Goal goal = role->run(phase, state);
    if (goal.attackedPami) {
        pami->attackedPami.set(*goal.attackedPami);
    } else {
        pami->attackedPami.clear();
    }
    std::optional<Pose> target = goal.pose;
    if (goal.pose && !goal.isDirect) {
        target = driveTo(*goal.pose);
    }
    sendMove(applyEmergencyStop(target, state));
    sendServos(goal);
}

static void logicTask(void*) {
    TickType_t lastWake = xTaskGetTickCount();
    while (true) {
        cycle();
        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_MS));
    }
}

bool startLogic(Pami& sharedPami, Role& chosenRole, const PamiConfig& ownConfig) {
    pami = &sharedPami;
    role = &chosenRole;
    config = &ownConfig;
    if (xTaskCreatePinnedToCore(logicTask, "logic", STACK_BYTES, nullptr, PRIORITY, nullptr, CORE) != pdPASS) {
        ESP_LOGE(TAG, "cannot create task");
        return false;
    }
    return true;
}
