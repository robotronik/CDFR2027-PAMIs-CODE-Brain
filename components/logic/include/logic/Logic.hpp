#pragma once

#include <chrono>

#include "controlLink/ControlLink.hpp"
#include "logic/drive.hpp"
#include "logic/Role.hpp"
#include "logic/match.hpp"
#include "pami/Pami.hpp"

// The only task that commands the ControlBoard. Must outlive its task, so keep it static.
class Logic {
    public:
        Logic(Pami& pami, ControlLink& link, Role& role) : pami(pami), link(link), role(role) {}
        bool start();

    private:
        static void taskEntry(void* self);
        void run();
        void cycle();
        void send(const Move& move);
        void sendServos(const Goal& goal);

        Pami& pami;
        ControlLink& link;
        Role& role;
        bool started = false;
        std::chrono::steady_clock::time_point startTime;
        bool hasSent = false;
        Move lastSent = {};
        std::optional<uint8_t> servos[SERVO_COUNT];
};
