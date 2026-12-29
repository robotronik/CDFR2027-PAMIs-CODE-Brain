#pragma once

#include <stddef.h>
#include <stdint.h>

#include "pami/Pami.hpp"

// No IDF includes: the host tests and the simulator build this

// Over UDP: the PAMI sends a Report every 100 ms. The mast answers each one at once with a Start or a Table, from the
// port and address the Report was sent to. The PAMI only waits 50 ms, Wi-Fi included: a later answer is dropped.
// The structs are sent as they are: little-endian, like the ESP32-S3 and x86. A Pose is x, y, theta and a Point x, y,
// in floats, mm and rad. aligned(4): with packed alone, GCC warns about the pointers to their arrays.
// Table frame: origin at the center, x across the 2000 mm width, y along the 3000 mm length, blue at positive y.
// Angles are counter-clockwise from x, seen from above.

constexpr uint16_t MAST_PORT = 2027;
constexpr uint8_t MAST_PROTOCOL_VERSION = 1; // goes up with any change to the messages

enum class MessageType : uint8_t {
    Report = 1,
    Start = 2,
    Table = 3,
};

// Not sent without a recent pose from the ControlBoard
struct __attribute__((packed, aligned(4))) ReportMessage {
        uint8_t version;
        MessageType type;
        uint8_t pamiId; // 1 to 4
        // 0: the pose isn't in the table frame yet, the mast must not use it.
        // 1 before the start cord is pulled: it still runs an earlier match, that the next Start ends
        uint8_t hasStarted;
        Pose pose;
};

// The answer to every report during the first 10 s of the match: after a false start, hasStarted is still 1.
// Then, until 100 s, only when hasStarted is 0
struct __attribute__((packed, aligned(4))) StartMessage {
        uint8_t version;
        MessageType type;
        Team team; // 1 blue, 2 yellow
        uint8_t unused;
        uint32_t elapsedMs; // since the start cord was pulled
};

// What a stone takes on the table. A pile is one entry
struct __attribute__((packed, aligned(4))) StoneMessage {
        Pose pose;    // its center, theta along its long side (along any side if it stands)
        float length; // the long side
        float width;
};

constexpr int MAX_MAIN_ROBOTS = 1; // per team
constexpr int MAX_ALLY_PAMIS = 3;  // without the one that asks
constexpr int MAX_STONES = 30;

// Every other answer. Only what the mast knew less than 500 ms ago; what is after each count is ignored.
// An empty table means that nothing is there: without a recent image or our team colour, the mast doesn't answer.
struct __attribute__((packed, aligned(4))) TableMessage {
        uint8_t version;
        MessageType type;
        uint8_t allyMainRobotCount;
        uint8_t allyPamiCount;
        uint8_t opponentCount;
        uint8_t stoneCount;
        uint8_t unused[2];
        Point allyMainRobots[MAX_MAIN_ROBOTS];
        Point allyPamis[MAX_ALLY_PAMIS];
        Point opponents[MAX_MAIN_ROBOTS];
        StoneMessage stones[MAX_STONES];
};

static_assert(sizeof(ReportMessage) == 16);
static_assert(sizeof(StartMessage) == 8);
static_assert(sizeof(TableMessage) == 648);

// False, with message untouched: wrong size, version or type, unknown team
bool decodeStart(const uint8_t* bytes, size_t size, StartMessage* message);
// False, with message untouched: wrong size, version or type, a count too big, a number that isn't finite
bool decodeTable(const uint8_t* bytes, size_t size, TableMessage* message);

// Writes every list the mast fills, with the lengths of the robots from Pami.hpp
void publishTable(const TableMessage& message, TableState& table);
