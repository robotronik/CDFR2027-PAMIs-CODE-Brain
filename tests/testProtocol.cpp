#include "controlLink/protocol.hpp"

#include <gtest/gtest.h>

#include <cstring>

static uint32_t u32At(const uint8_t* frame, int index) {
    uint32_t value;
    memcpy(&value, &frame[index], 4);
    return value;
}

// A pose reply as the Control sends it
static void makePoseReply(uint8_t* frame, float x, float y, float theta) {
    memset(frame, 0, FRAME_LEN);
    frame[0] = MAGIC;
    frame[1] = static_cast<uint8_t>(Status::Ack) | FLAG_BATTERY_LOW;
    frame[2] = 7;
    memcpy(&frame[3], &x, 4);
    memcpy(&frame[7], &y, 4);
    memcpy(&frame[11], &theta, 4);
    frame[15] = crc8(frame, 15);
}

// An OTA reply as the Control sends it during a push
static void makeOtaReply(uint8_t* frame, uint32_t position, uint32_t size) {
    memset(frame, 0, FRAME_LEN);
    frame[0] = MAGIC;
    frame[1] = static_cast<uint8_t>(Status::Ack) | FLAG_RESTARTED;
    frame[2] = 9;
    memcpy(&frame[3], &position, 4);
    memcpy(&frame[7], &size, 4);
    frame[15] = crc8(frame, 15);
}

TEST(Crc8, MatchesSmbusCheckValue) {
    const uint8_t catalogue[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    EXPECT_EQ(crc8(catalogue, 9), 0xF4);
}

TEST(DecodeReply, ReadsStatusFlagsSeqAndPose) {
    uint8_t frame[FRAME_LEN];
    makePoseReply(frame, 120.5f, -30.25f, 1.5f);
    Reply reply;
    ASSERT_TRUE(decodeReply(frame, &reply));
    EXPECT_EQ(reply.status, Status::Ack);
    EXPECT_EQ(reply.flags, FLAG_BATTERY_LOW);
    EXPECT_EQ(reply.seq, 7);
    EXPECT_EQ(reply.x, 120.5f);
    EXPECT_EQ(reply.y, -30.25f);
    EXPECT_EQ(reply.theta, 1.5f);
}

TEST(DecodeReply, RejectsBadCrc) {
    uint8_t frame[FRAME_LEN];
    makePoseReply(frame, 120.5f, -30.25f, 1.5f);
    frame[5] ^= 0x01;
    Reply reply;
    EXPECT_FALSE(decodeReply(frame, &reply));
}

TEST(EncodeSetPose, WritesOpcodeAndPose) {
    uint8_t frame[FRAME_LEN];
    encodeSetPose(frame, 3, -1500.0f, 1000.0f, -1.5f);
    float x, y, theta;
    memcpy(&x, &frame[3], 4);
    memcpy(&y, &frame[7], 4);
    memcpy(&theta, &frame[11], 4);
    EXPECT_EQ(frame[0], MAGIC);
    EXPECT_EQ(frame[1], static_cast<uint8_t>(Opcode::SetPose));
    EXPECT_EQ(frame[2], 3);
    EXPECT_EQ(x, -1500.0f);
    EXPECT_EQ(y, 1000.0f);
    EXPECT_EQ(theta, -1.5f);
    EXPECT_EQ(frame[15], crc8(frame, 15));
}

TEST(EncodeOta, Begin) {
    uint8_t frame[FRAME_LEN];
    encodeOtaBegin(frame, 1, 140000);
    EXPECT_EQ(frame[1], static_cast<uint8_t>(Opcode::OtaBegin));
    EXPECT_EQ(frame[2], 1);
    EXPECT_EQ(u32At(frame, 3), 140000u);
    EXPECT_EQ(frame[15], crc8(frame, 15));
}

TEST(EncodeOta, Data) {
    const uint8_t eight[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    uint8_t frame[FRAME_LEN];
    encodeOtaData(frame, SEQ_OTA_DATA, 16, eight);
    EXPECT_EQ(frame[1], static_cast<uint8_t>(Opcode::OtaData));
    EXPECT_EQ(u32At(frame, 3), 16u);
    EXPECT_EQ(memcmp(&frame[7], eight, 8), 0);
    EXPECT_EQ(frame[15], crc8(frame, 15));
}

TEST(EncodeOta, End) {
    uint8_t frame[FRAME_LEN];
    encodeOtaEnd(frame, SEQ_OTA_END, 7);
    EXPECT_EQ(frame[1], static_cast<uint8_t>(Opcode::OtaEnd));
    EXPECT_EQ(frame[2], 0xE0);
    EXPECT_EQ(u32At(frame, 3), 7u);
    EXPECT_EQ(frame[15], crc8(frame, 15));
}

TEST(EncodeOta, Confirm) {
    uint8_t frame[FRAME_LEN];
    encodeOtaConfirm(frame, SEQ_OTA_CONFIRM, 7, 64);
    EXPECT_EQ(frame[1], static_cast<uint8_t>(Opcode::OtaConfirm));
    EXPECT_EQ(frame[2], 0xC0);
    EXPECT_EQ(u32At(frame, 3), 7u);
    EXPECT_EQ(u32At(frame, 7), 64u);
    EXPECT_EQ(frame[15], crc8(frame, 15));
}

TEST(DecodeOtaReply, ReadsPositionAndSize) {
    uint8_t frame[FRAME_LEN];
    makeOtaReply(frame, 136, 140000);
    OtaReply ota;
    ASSERT_TRUE(decodeOtaReply(frame, &ota));
    EXPECT_EQ(ota.position, 136u);
    EXPECT_EQ(ota.size, 140000u);
}

TEST(DecodeOtaReply, RejectsAPoseReply) {
    uint8_t frame[FRAME_LEN];
    makeOtaReply(frame, 136, 140000);
    frame[12] = 1; // OTA replies keep bytes 11..14 at zero
    frame[15] = crc8(frame, 15);
    OtaReply ota;
    EXPECT_FALSE(decodeOtaReply(frame, &ota));
}

TEST(DecodeOtaReply, RejectsBadCrc) {
    uint8_t frame[FRAME_LEN];
    makeOtaReply(frame, 136, 140000);
    frame[5] ^= 0x01;
    OtaReply ota;
    EXPECT_FALSE(decodeOtaReply(frame, &ota));
}
