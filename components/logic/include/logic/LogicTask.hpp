#pragma once

#include <chrono>
#include <string>

#include "controlLink/ControlLink.hpp"
#include "logic/Role.hpp"
#include "logic/identity.hpp"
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
        LogicTask(Pami& pami, ControlLink& link, Role& role, const PamiConfig& config)
            : pami(pami), link(link), role(role), config(config) {}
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
        std::string findDanger(const Move& move, const RobotState& state);
        Move applyEmergencyStop(const Move& move, const RobotState& state);
        void send(const Move& move);
        void sendServos(const Goal& goal);

        Pami& pami;
        ControlLink& link;
        Role& role;
        const PamiConfig& config;
        bool started = false;
        bool hasRefusedStart = false;
        std::chrono::steady_clock::time_point startTime;
        Phase lastPhase = Phase::Waiting;
        std::string lastDanger;
        int closeCycles = 0; // up while something is close ahead, down while nothing is
        bool hasSent = false;
        Move lastSent = {};
        std::optional<uint8_t> servos[SERVO_COUNT];
};
