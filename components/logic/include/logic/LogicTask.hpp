#pragma once

#include <chrono>

#include "controlLink/ControlLink.hpp"
#include "logic/Role.hpp"
#include "logic/match.hpp"
#include "pami/Pami.hpp"

struct Move {
        bool stop;
        Pose target;
};

constexpr Move STOP = {true, {}};

// The only task that commands the ControlBoard. Must outlive its task, so keep it static.
class LogicTask {
    public:
        // startPose: this PAMI's pose at the start signal, in the table frame
        LogicTask(Pami& pami, ControlLink& link, Role& role, const Pose& startPose)
            : pami(pami), link(link), role(role), startPose(startPose) {}
        bool start();

    private:
        static void taskEntry(void* self);
        void run();
        void cycle();
        void updateStart(std::chrono::steady_clock::time_point now);
        bool sendStartPose();
        Phase updatePhase(std::chrono::steady_clock::time_point now);
        void handleRestart();
        RobotState readState();
        Move applyEmergencyStop(const Move& move, const RobotState& state);
        void send(const Move& move);
        void sendServos(const Goal& goal);

        Pami& pami;
        ControlLink& link;
        Role& role;
        Pose startPose;
        bool started = false;
        std::chrono::steady_clock::time_point startTime;
        Phase lastPhase = Phase::Waiting;
        bool emergencyStop = false;
        bool poseSet = false;
        bool hasSent = false;
        Move lastSent = {};
        std::optional<uint8_t> servos[SERVO_COUNT];
};
