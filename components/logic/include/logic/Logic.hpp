#pragma once

#include <chrono>

#include "control_link/ControlLink.hpp"
#include "logic/identity.hpp"
#include "logic/match.hpp"
#include "pami/Pami.hpp"

struct move_t {
        bool stop;
        pose_t target;
};

// The only task that commands the ControlBoard. Must outlive its task, so keep it static.
class Logic {
    public:
        Logic(Pami& pami, ControlLink& link, const config_t& config) : pami(pami), link(link), config(config) {}
        bool start();

    private:
        static void taskEntry(void* self);
        void run();
        void cycle();
        void send(const move_t& move, uint8_t controlFlags);

        Pami& pami;
        ControlLink& link;
        const config_t& config;
        bool started = false;
        std::chrono::steady_clock::time_point startTime;
        bool hasSent = false;
        move_t lastSent = {};
};
