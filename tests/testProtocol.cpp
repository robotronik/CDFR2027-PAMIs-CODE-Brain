#include "controlLink/protocol.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstring>

using Frame = std::array<uint8_t, FRAME_LEN>;

// These bytes are checked against the ControlBoard's decoder (brain_comm/protocol.rs)
TEST(Encode, EveryRequestIsTheBytesTheControlReads) {
    const uint8_t eight[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    Frame f;
    encodeNop(f.data(), 1);
    EXPECT_EQ(f, (Frame{0xA5, 0x00, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x38}));
    encodeStop(f.data(), 2);
    EXPECT_EQ(f, (Frame{0xA5, 0x01, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x66}));
    encodeTargetPose(f.data(), 3, 1000, -500, 1.5f);
    EXPECT_EQ(f, (Frame{0xA5, 0x02, 3, 0, 0, 0x7A, 0x44, 0, 0, 0xFA, 0xC3, 0, 0, 0xC0, 0x3F, 0xC6}));
    encodeSetPose(f.data(), 4, 1000, -500, 1.5f);
    EXPECT_EQ(f, (Frame{0xA5, 0x08, 4, 0, 0, 0x7A, 0x44, 0, 0, 0xFA, 0xC3, 0, 0, 0xC0, 0x3F, 0xD3}));
    encodeSetServo(f.data(), 5, 2, 135);
    EXPECT_EQ(f, (Frame{0xA5, 0x03, 5, 2, 135, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x04}));
    encodeOtaBegin(f.data(), 1, 140000);
    EXPECT_EQ(f, (Frame{0xA5, 0x04, 1, 0xE0, 0x22, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x5C}));
    encodeOtaData(f.data(), 1, 0x00012340, eight);
    EXPECT_EQ(f, (Frame{0xA5, 0x05, 1, 0x40, 0x23, 0x01, 0, 1, 2, 3, 4, 5, 6, 7, 8, 0xFB}));
    encodeOtaEnd(f.data(), 0xE0, 0xCBF43926);
    EXPECT_EQ(f, (Frame{0xA5, 0x06, 0xE0, 0x26, 0x39, 0xF4, 0xCB, 0, 0, 0, 0, 0, 0, 0, 0, 0x11}));
    encodeOtaConfirm(f.data(), 0xC0, 0xCBF43926, 140000);
    EXPECT_EQ(f, (Frame{0xA5, 0x07, 0xC0, 0x26, 0x39, 0xF4, 0xCB, 0xE0, 0x22, 0x02, 0, 0, 0, 0, 0, 0x4D}));
}

// Made by the ControlBoard's encode_reply: BadArgument with all three flags
const Frame POSE_REPLY = {0xA5, 0xE4, 7, 0, 0, 0xF1, 0x42, 0, 0, 0xF2, 0xC1, 0, 0, 0xC0, 0x3F, 0};
// Made by encode_ota_reply
const Frame OTA_REPLY = {0xA5, 0x20, 9, 0x40, 0x23, 0x01, 0, 0xE0, 0x22, 0x02, 0, 0, 0, 0, 0, 0xB2};

static Frame sealed(Frame f) {
    f[FRAME_LEN - 1] = crc8(f.data(), FRAME_LEN - 1);
    return f;
}

TEST(Crc8, MatchesSmbusCheckValue) {
    const uint8_t catalogue[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    EXPECT_EQ(crc8(catalogue, 9), 0xF4);
}

TEST(DecodeReply, ReadsStatusFlagsSeqAndPose) {
    const Frame f = sealed(POSE_REPLY);
    Reply reply;
    ASSERT_TRUE(decodeReply(f.data(), &reply));
    EXPECT_EQ(reply.status, Status::BadArgument);
    EXPECT_EQ(reply.flags, FLAG_RESTARTED | FLAG_ODOMETRY_NOT_READY | FLAG_BATTERY_LOW);
    EXPECT_EQ(reply.seq, 7);
    EXPECT_EQ(reply.x, 120.5f);
    EXPECT_EQ(reply.y, -30.25f);
    EXPECT_EQ(reply.theta, 1.5f);
}

TEST(DecodeReply, RejectsBadCrc) {
    Frame f = sealed(POSE_REPLY);
    f[5] ^= 0x01;
    Reply reply;
    EXPECT_FALSE(decodeReply(f.data(), &reply));
}

// An unplugged Control: the CRC of zeros is zero, only the magic rejects it
TEST(DecodeReply, RejectsAllZeros) {
    const Frame f = {};
    Reply reply;
    EXPECT_FALSE(decodeReply(f.data(), &reply));
}

TEST(DecodeOtaReply, ReadsPositionAndSize) {
    OtaReply ota;
    ASSERT_TRUE(decodeOtaReply(OTA_REPLY.data(), &ota));
    EXPECT_EQ(ota.position, 0x00012340u);
    EXPECT_EQ(ota.size, 140000u);
}

TEST(DecodeOtaReply, RejectsAPoseReply) {
    const Frame f = sealed(POSE_REPLY);
    OtaReply ota;
    EXPECT_FALSE(decodeOtaReply(f.data(), &ota));
}

TEST(DecodeOtaReply, RejectsBadCrc) {
    Frame f = OTA_REPLY;
    f[5] ^= 0x01;
    OtaReply ota;
    EXPECT_FALSE(decodeOtaReply(f.data(), &ota));
}
