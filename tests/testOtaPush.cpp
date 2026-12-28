#include "controlLink/otaPush.hpp"
#include "controlLink/protocol.hpp"

#include <gtest/gtest.h>

#include <cstring>
#include <vector>

// CRC-32/ISO-HDLC, what the ROM's crc32_le chained from 0 gives
static uint32_t crc32(const uint8_t* bytes, uint32_t len) {
    uint32_t crc = 0xFFFFFFFF;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; bit++) {
            if (crc & 1) {
                crc = (crc >> 1) ^ 0xEDB88320;
            } else {
                crc = crc >> 1;
            }
        }
    }
    return ~crc;
}

constexpr uint32_t SLOT_SIZE = 16384;
constexpr uint32_t FLASH_SECTOR = 4096;
constexpr uint32_t CHUNK_BYTES = 8; // the Control's DATA frame
constexpr int REBOOT_REFUSALS = 20;

static inline uint32_t u32At(const uint8_t* frame, int index) {
    uint32_t value;
    memcpy(&value, &frame[index], 4);
    return value;
}

// Only the selected slot's otadata state matters to the Control rules, so one variable holds it
enum class OtaState {
    New,
    PendingVerify,
    Valid,
};

// The ControlBoard's OTA rules on two in-memory slots, behind the SPI link
struct SimControl : OtaPort {
        const std::vector<uint8_t>& image;
        std::vector<uint8_t> slots[2] = {std::vector<uint8_t>(SLOT_SIZE, 0x00),
                                         std::vector<uint8_t>(SLOT_SIZE, 0xFF)};
        int booted = 0;
        int selected = 0;
        OtaState state = OtaState::Valid;
        bool transfer = false;
        uint32_t position = 0;
        uint32_t size = 0;
        bool resetAfterThis = false;
        int refusals = 0;
        uint8_t pending[FRAME_LEN];
        uint32_t clock = 0;
        int exchanges = 0;
        int boots = 0;

        int corruptTxEvery = 0;
        int corruptRxEvery = 0;
        int corruptFlashAt = -1;
        bool newImageCrashes = false;
        bool oldFirmware = false;
        bool noHandshake = false;
        int dropChunkAt = -1;
        bool loseEndAck = false; // the reply carrying the END Ack
        bool neverBootsAfterEnd = false;
        uint32_t msPerExchange = 1;

        explicit SimControl(const std::vector<uint8_t>& image) : image(image) {
            prepareReply(Status::Ack, 0);
        }

        uint32_t nowMs() override {
            return clock;
        }

        void readImage(uint32_t offset, uint8_t* bytes, int len) override {
            memcpy(bytes, &image[offset], len);
        }

        void corruptEvery(int period, uint8_t* frame) {
            if (period && exchanges % period == 0) {
                frame[exchanges % FRAME_LEN] ^= 1 << (exchanges % 8);
            }
        }

        bool exchange(const uint8_t* tx, uint8_t* rx) override {
            exchanges++;
            if (noHandshake || refusals > 0) {
                clock += 100;
                if (refusals > 0 && --refusals == 0) {
                    boot();
                }
                return false;
            }
            clock += msPerExchange;
            memcpy(rx, pending, FRAME_LEN);
            corruptEvery(corruptRxEvery, rx);
            if (resetAfterThis) {
                if (loseEndAck) {
                    rx[5] ^= 0x01;
                }
                resetAfterThis = false;
                refusals = REBOOT_REFUSALS;
                noHandshake = neverBootsAfterEnd;
                return true;
            }
            uint8_t frame[FRAME_LEN];
            memcpy(frame, tx, FRAME_LEN);
            corruptEvery(corruptTxEvery, frame);
            prepareReply(handle(frame), frame[2]);
            return true;
        }

        // Pose replies carry a zero pose, like a Control whose odometry isn't ready
        void prepareReply(Status status, uint8_t seq) {
            memset(pending, 0, FRAME_LEN);
            pending[0] = MAGIC;
            pending[1] = static_cast<uint8_t>(status);
            pending[2] = seq;
            if (transfer) {
                memcpy(&pending[3], &position, 4);
                memcpy(&pending[7], &size, 4);
            }
            pending[FRAME_LEN - 1] = crc8(pending, FRAME_LEN - 1);
        }

        Status handle(const uint8_t* frame) {
            if (frame[0] != MAGIC) {
                return Status::BadMagic;
            }
            if (crc8(frame, FRAME_LEN - 1) != frame[FRAME_LEN - 1]) {
                return Status::BadCrc;
            }
            if (frame[1] < static_cast<uint8_t>(Opcode::OtaBegin)) {
                transfer = false;
                return Status::Ack;
            }
            if (oldFirmware) {
                return Status::UnknownOpcode;
            }
            switch (static_cast<Opcode>(frame[1])) {
                case Opcode::OtaBegin:
                    return handleBegin(u32At(frame, 3));
                case Opcode::OtaData:
                    return handleData(u32At(frame, 3), &frame[7]);
                case Opcode::OtaEnd:
                    return handleEnd(u32At(frame, 3));
                case Opcode::OtaConfirm:
                    return handleConfirm(u32At(frame, 3), u32At(frame, 7));
                default:
                    return Status::UnknownOpcode;
            }
        }

        Status handleBegin(uint32_t imageSize) {
            if (imageSize == 0 || imageSize % CHUNK_BYTES != 0 || imageSize > SLOT_SIZE) {
                return Status::BadArgument;
            }
            transfer = true;
            position = 0;
            size = imageSize;
            return Status::Ack;
        }

        Status handleData(uint32_t offset, const uint8_t* chunk) {
            std::vector<uint8_t>& slot = slots[1 - booted];
            if (!transfer) {
                return Status::BadArgument;
            }
            if ((int)offset == dropChunkAt) {
                dropChunkAt = -1;
                return Status::Ack;
            }
            if (offset != position) {
                return Status::Ack;
            }
            if (offset % FLASH_SECTOR == 0) {
                memset(&slot[offset], 0xFF, FLASH_SECTOR);
            }
            memcpy(&slot[offset], chunk, CHUNK_BYTES);
            if (corruptFlashAt >= (int)offset && corruptFlashAt < (int)(offset + CHUNK_BYTES)) {
                slot[corruptFlashAt] ^= 0x01;
                corruptFlashAt = -1;
            }
            position += CHUNK_BYTES;
            return Status::Ack;
        }

        Status handleEnd(uint32_t crc) {
            std::vector<uint8_t>& slot = slots[1 - booted];
            if (!transfer || position != size || crc32(slot.data(), size) != crc) {
                return Status::BadArgument;
            }
            selected = 1 - booted;
            state = OtaState::New;
            resetAfterThis = true;
            return Status::Ack;
        }

        Status handleConfirm(uint32_t crc, uint32_t imageSize) {
            if (imageSize > SLOT_SIZE || crc32(slots[booted].data(), imageSize) != crc) {
                return Status::BadArgument;
            }
            if (state != OtaState::PendingVerify && state != OtaState::Valid) {
                return Status::BadArgument;
            }
            state = OtaState::Valid;
            return Status::Ack;
        }

        void boot() {
            boots++;
            booted = selected;
            transfer = false;
            prepareReply(Status::Ack, 0);
            // Trial boot
            if (state == OtaState::New) {
                state = OtaState::PendingVerify;
            } else if (state == OtaState::PendingVerify) {
                // Invalid, then activate the other slot as Valid and reset
                selected = 1 - booted;
                state = OtaState::Valid;
                refusals = REBOOT_REFUSALS;
                return;
            }
            if (newImageCrashes && state == OtaState::PendingVerify) {
                newImageCrashes = false;
                refusals = REBOOT_REFUSALS;
            }
        }
};

static std::vector<uint8_t> makeImage() {
    std::vector<uint8_t> image(1000 * CHUNK_BYTES);
    for (size_t i = 0; i < image.size(); i++) {
        image[i] = (uint8_t)(i * 7 + i / 256);
    }
    image[0] = 0xE9;
    return image;
}

static OtaResult push(SimControl& sim) {
    return pushImage(sim, sim.image.size(), crc32(sim.image.data(), sim.image.size()));
}

static bool bootedImageIs(const SimControl& sim, const std::vector<uint8_t>& image) {
    return memcmp(sim.slots[sim.booted].data(), image.data(), image.size()) == 0;
}

class OtaPush : public ::testing::Test {
    protected:
        std::vector<uint8_t> image = makeImage();
        SimControl sim{image};
};

class OtaPushFails : public OtaPush {};

TEST(SimCrc32, MatchesIsoHdlcCheckValue) {
    const uint8_t catalogue[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    EXPECT_EQ(crc32(catalogue, 9), 0xCBF43926u);
}

TEST_F(OtaPush, Clean) {
    EXPECT_EQ(push(sim), OtaResult::Updated);
    EXPECT_EQ(sim.booted, 1);
    EXPECT_TRUE(bootedImageIs(sim, image));
    EXPECT_EQ(sim.state, OtaState::Valid);
}

TEST_F(OtaPush, SurvivesCorruptedFramesBothWays) {
    sim.corruptTxEvery = 37;
    sim.corruptRxEvery = 41;
    EXPECT_EQ(push(sim), OtaResult::Updated);
    EXPECT_TRUE(bootedImageIs(sim, image));
}

TEST_F(OtaPush, ResendsADroppedChunkRightAway) {
    sim.dropChunkAt = 800;
    EXPECT_EQ(push(sim), OtaResult::Updated);
    EXPECT_TRUE(bootedImageIs(sim, image));
    EXPECT_LT(sim.exchanges, 1100); // not only once END reports the gap
}

TEST_F(OtaPush, ResendsTheLastChunk) {
    sim.dropChunkAt = image.size() - CHUNK_BYTES; // only END's reply reports the gap
    EXPECT_EQ(push(sim), OtaResult::Updated);
    EXPECT_TRUE(bootedImageIs(sim, image));
}

TEST_F(OtaPush, RecoversFromALostEndAck) {
    sim.loseEndAck = true;
    EXPECT_EQ(push(sim), OtaResult::Updated);
    EXPECT_TRUE(bootedImageIs(sim, image));
    EXPECT_EQ(sim.state, OtaState::Valid);
}

// A real 140 KB push takes far longer than the 2 s no-growth timeout
TEST_F(OtaPush, LongPushOutlivesTheDataTimeout) {
    sim.msPerExchange = 5;
    EXPECT_EQ(push(sim), OtaResult::Updated);
    EXPECT_GT(sim.clock, 5000u);
    EXPECT_TRUE(bootedImageIs(sim, image));
}

TEST_F(OtaPush, ReportsARollback) {
    sim.newImageCrashes = true;
    EXPECT_EQ(push(sim), OtaResult::RolledBack);
    EXPECT_EQ(sim.booted, 0);
}

TEST_F(OtaPushFails, WhenTheControlNeverBootsAfterEnd) {
    sim.loseEndAck = true;
    sim.neverBootsAfterEnd = true;
    EXPECT_EQ(push(sim), OtaResult::Failed);
    EXPECT_LE(sim.clock, 12500u);
}

TEST_F(OtaPushFails, OnCrcMismatch) {
    sim.corruptFlashAt = 100;
    EXPECT_EQ(push(sim), OtaResult::Failed);
    EXPECT_EQ(sim.boots, 0);
}

TEST_F(OtaPushFails, OnOldControlFirmware) {
    sim.oldFirmware = true;
    EXPECT_EQ(push(sim), OtaResult::Failed);
    EXPECT_LE(sim.clock, 2500u);
}

TEST_F(OtaPushFails, WithoutHandshake) {
    sim.noHandshake = true;
    EXPECT_EQ(push(sim), OtaResult::Failed);
    EXPECT_LE(sim.clock, 2500u);
}

TEST_F(OtaPushFails, OnABadImageBeforeAnyExchange) {
    EXPECT_EQ(pushImage(sim, 0, 0), OtaResult::Failed);
    EXPECT_EQ(pushImage(sim, 12, 0), OtaResult::Failed);
    image[0] = 0x00;
    EXPECT_EQ(push(sim), OtaResult::Failed);
    EXPECT_EQ(sim.exchanges, 0);
}

TEST(OtaResultName, MatchesTheReportNames) {
    EXPECT_STREQ(otaResultName(OtaResult::Same), "same");
    EXPECT_STREQ(otaResultName(OtaResult::Updated), "updated");
    EXPECT_STREQ(otaResultName(OtaResult::RolledBack), "rolled-back");
    EXPECT_STREQ(otaResultName(OtaResult::Failed), "failed");
}
