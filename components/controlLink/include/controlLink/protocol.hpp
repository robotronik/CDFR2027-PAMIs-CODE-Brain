#pragma once

#include <stdint.h>

// Mirrors the ControlBoard's src/brain_comm/protocol.rs (wiki: BrainBoard-SPI-Protocol)

constexpr int FRAME_LEN = 16;
constexpr uint8_t MAGIC = 0xA5;

enum class Status : uint8_t {
    Ack = 0,
    BadMagic = 1,
    BadCrc = 2,
    UnknownOpcode = 3,
    BadArgument = 4,
    QueueFull = 5,
};

// Reply byte 1: bits 0-4 status, bits 5-7 flags
constexpr uint8_t STATUS_MASK = 0x1F;
constexpr uint8_t FLAG_RESTARTED = 0x20;
constexpr uint8_t FLAG_ODOMETRY_NOT_READY = 0x40;
constexpr uint8_t FLAG_BATTERY_LOW = 0x80;

enum class Opcode : uint8_t {
    Nop = 0,
    Stop = 1,
    TargetPose = 2,
    SetServo = 3,
    OtaBegin = 4,
    OtaData = 5,
    OtaEnd = 6,
    OtaConfirm = 7,
    SetPose = 8,
};

constexpr uint8_t SEQ_OTA_DATA = 0x01;
constexpr uint8_t SEQ_OTA_END = 0xE0;
constexpr uint8_t SEQ_OTA_CONFIRM = 0xC0;

// x, y in mm, theta in rad (counter-clockwise). OTOS frame (origin at power-on) until SetPose, then table frame
struct Reply {
        Status status;
        uint8_t flags;
        uint8_t seq;
        float x;
        float y;
        float theta;
};

uint8_t crc8(const uint8_t* bytes, int len);

void encodeNop(uint8_t* frame, uint8_t seq);
void encodeStop(uint8_t* frame, uint8_t seq);
void encodeTargetPose(uint8_t* frame, uint8_t seq, float x, float y, float theta);
void encodeSetServo(uint8_t* frame, uint8_t seq, uint8_t id, uint8_t angleDeg);
// Overwrites the ControlBoard's pose: same layout as TargetPose
void encodeSetPose(uint8_t* frame, uint8_t seq, float x, float y, float theta);

// false on bad magic or bad CRC
bool decodeReply(const uint8_t* frame, Reply* reply);

// Reply from OTA_BEGIN until the Control reboots: bytes 3 to 10 carry position and size instead of a pose.
// Status, flags and seq are in the Reply decodeReply gives for the same frame
struct OtaReply {
        uint32_t position;
        uint32_t size;
};

void encodeOtaBegin(uint8_t* frame, uint8_t seq, uint32_t size);
void encodeOtaData(uint8_t* frame, uint8_t seq, uint32_t offset, const uint8_t* bytes8);
void encodeOtaEnd(uint8_t* frame, uint8_t seq, uint32_t crc);
void encodeOtaConfirm(uint8_t* frame, uint8_t seq, uint32_t crc, uint32_t size);

// false on bad magic, bad CRC, or bytes 11 to 14 not zero (a pose reply)
bool decodeOtaReply(const uint8_t* frame, OtaReply* reply);
