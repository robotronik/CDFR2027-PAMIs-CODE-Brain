#include "control_link/ota_push.hpp"
#include "control_link/protocol.hpp"

#include <cstdio>
#include <cstring>
#include <vector>

#define CHECK(cond)                                                     \
    if (!(cond)) {                                                      \
        printf("%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                       \
    }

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
constexpr int REBOOT_REFUSALS = 20;

// Only the selected slot's otadata state matters to the Control rules, so one variable holds it
enum ota_state_t {
    STATE_NEW,
    STATE_PENDING_VERIFY,
    STATE_VALID,
};

// The ControlBoard's OTA rules on two in-memory slots, behind the SPI link
struct SimControl : OtaPort {
        const std::vector<uint8_t>& image;
        std::vector<uint8_t> slots[2] = {std::vector<uint8_t>(SLOT_SIZE, 0x00),
                                         std::vector<uint8_t>(SLOT_SIZE, 0xFF)};
        int booted = 0;
        int selected = 0;
        ota_state_t state = STATE_VALID;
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
            prepareReply(STATUS_ACK, 0);
        }

        uint32_t nowMs() override {
            return clock;
        }

        void readImage(uint32_t offset, uint8_t* bytes, int len) override {
            memcpy(bytes, &image[offset], len);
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
            if (corruptRxEvery && exchanges % corruptRxEvery == 0) {
                rx[exchanges % FRAME_LEN] ^= 1 << (exchanges % 8);
            }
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
            if (corruptTxEvery && exchanges % corruptTxEvery == 0) {
                frame[exchanges % FRAME_LEN] ^= 1 << (exchanges % 8);
            }
            prepareReply(handle(frame), frame[2]);
            return true;
        }

        // Pose replies carry a zero pose, like a Control whose odometry isn't ready
        void prepareReply(uint8_t status, uint8_t seq) {
            memset(pending, 0, FRAME_LEN);
            pending[0] = MAGIC;
            pending[1] = status;
            pending[2] = seq;
            if (transfer) {
                memcpy(&pending[3], &position, 4);
                memcpy(&pending[7], &size, 4);
            }
            pending[FRAME_LEN - 1] = crc8(pending, FRAME_LEN - 1);
        }

        uint8_t handle(const uint8_t* frame) {
            if (frame[0] != MAGIC) {
                return STATUS_BAD_MAGIC;
            }
            if (crc8(frame, FRAME_LEN - 1) != frame[FRAME_LEN - 1]) {
                return STATUS_BAD_CRC;
            }
            if (frame[1] < OP_OTA_BEGIN) {
                transfer = false;
                return STATUS_ACK;
            }
            if (oldFirmware) {
                return STATUS_UNKNOWN_OPCODE;
            }
            uint32_t a;
            uint32_t b;
            memcpy(&a, &frame[3], 4);
            memcpy(&b, &frame[7], 4);
            std::vector<uint8_t>& slot = slots[1 - booted];
            switch (frame[1]) {
            case OP_OTA_BEGIN:
                if (a == 0 || a % 8 != 0 || a > SLOT_SIZE) {
                    return STATUS_BAD_ARGUMENT;
                }
                transfer = true;
                position = 0;
                size = a;
                return STATUS_ACK;
            case OP_OTA_DATA:
                if (!transfer) {
                    return STATUS_BAD_ARGUMENT;
                }
                if ((int)a == dropChunkAt) {
                    dropChunkAt = -1;
                    return STATUS_ACK;
                }
                if (a != position) {
                    return STATUS_ACK;
                }
                if (a % 4096 == 0) {
                    memset(&slot[a], 0xFF, 4096);
                }
                memcpy(&slot[a], &frame[7], 8);
                if (corruptFlashAt >= (int)a && corruptFlashAt < (int)a + 8) {
                    slot[corruptFlashAt] ^= 0x01;
                    corruptFlashAt = -1;
                }
                position += 8;
                return STATUS_ACK;
            case OP_OTA_END:
                if (!transfer || position != size || crc32(slot.data(), size) != a) {
                    return STATUS_BAD_ARGUMENT;
                }
                selected = 1 - booted;
                state = STATE_NEW;
                resetAfterThis = true;
                return STATUS_ACK;
            case OP_OTA_CONFIRM:
                if (b > SLOT_SIZE || crc32(slots[booted].data(), b) != a) {
                    return STATUS_BAD_ARGUMENT;
                }
                if (state != STATE_PENDING_VERIFY && state != STATE_VALID) {
                    return STATUS_BAD_ARGUMENT;
                }
                state = STATE_VALID;
                return STATUS_ACK;
            default:
                return STATUS_UNKNOWN_OPCODE;
            }
        }

        void boot() {
            boots++;
            booted = selected;
            transfer = false;
            prepareReply(STATUS_ACK, 0);
            // Trial boot
            if (state == STATE_NEW) {
                state = STATE_PENDING_VERIFY;
            } else if (state == STATE_PENDING_VERIFY) {
                // Invalid, then activate the other slot as Valid and reset
                selected = 1 - booted;
                state = STATE_VALID;
                refusals = REBOOT_REFUSALS;
                return;
            }
            if (newImageCrashes && state == STATE_PENDING_VERIFY) {
                newImageCrashes = false;
                refusals = REBOOT_REFUSALS;
            }
        }
};

static std::vector<uint8_t> makeImage() {
    std::vector<uint8_t> image(1000 * 8);
    for (size_t i = 0; i < image.size(); i++) {
        image[i] = (uint8_t)(i * 7 + i / 256);
    }
    image[0] = 0xE9;
    return image;
}

static ota_result_t push(SimControl& sim) {
    return pushImage(sim, sim.image.size(), crc32(sim.image.data(), sim.image.size()));
}

static bool bootedImageIs(const SimControl& sim, const std::vector<uint8_t>& image) {
    return memcmp(sim.slots[sim.booted].data(), image.data(), image.size()) == 0;
}

static int testClean() {
    std::vector<uint8_t> image = makeImage();
    SimControl sim(image);
    CHECK(push(sim) == OTA_UPDATED);
    CHECK(sim.booted == 1);
    CHECK(bootedImageIs(sim, image));
    CHECK(sim.state == STATE_VALID);
    return 0;
}

static int testCorruptedBothWays() {
    std::vector<uint8_t> image = makeImage();
    SimControl sim(image);
    sim.corruptTxEvery = 37;
    sim.corruptRxEvery = 41;
    CHECK(push(sim) == OTA_UPDATED);
    CHECK(bootedImageIs(sim, image));
    return 0;
}

static int testResendAfterDrop() {
    std::vector<uint8_t> image = makeImage();
    SimControl sim(image);
    sim.dropChunkAt = 800;
    CHECK(push(sim) == OTA_UPDATED);
    CHECK(bootedImageIs(sim, image));
    CHECK(sim.exchanges < 1100); // resent right away, not after END reports the gap
    return 0;
}

static int testResendLastChunk() {
    std::vector<uint8_t> image = makeImage();
    SimControl sim(image);
    sim.dropChunkAt = image.size() - 8; // only END's reply reports the gap
    CHECK(push(sim) == OTA_UPDATED);
    CHECK(bootedImageIs(sim, image));
    return 0;
}

static int testLostEndAck() {
    std::vector<uint8_t> image = makeImage();
    SimControl sim(image);
    sim.loseEndAck = true;
    CHECK(push(sim) == OTA_UPDATED);
    CHECK(bootedImageIs(sim, image));
    CHECK(sim.state == STATE_VALID);
    return 0;
}

static int testEndTimeout() {
    std::vector<uint8_t> image = makeImage();
    SimControl sim(image);
    sim.loseEndAck = true;
    sim.neverBootsAfterEnd = true;
    CHECK(push(sim) == OTA_FAILED);
    CHECK(sim.clock <= 12500);
    return 0;
}

// A real 140 KB push takes far longer than the 2 s no-growth timeout
static int testLongPush() {
    std::vector<uint8_t> image = makeImage();
    SimControl sim(image);
    sim.msPerExchange = 5;
    CHECK(push(sim) == OTA_UPDATED);
    CHECK(sim.clock > 5000);
    CHECK(bootedImageIs(sim, image));
    return 0;
}

static int testCrcMismatch() {
    std::vector<uint8_t> image = makeImage();
    SimControl sim(image);
    sim.corruptFlashAt = 100;
    CHECK(push(sim) == OTA_FAILED);
    CHECK(sim.boots == 0);
    return 0;
}

static int testRollback() {
    std::vector<uint8_t> image = makeImage();
    SimControl sim(image);
    sim.newImageCrashes = true;
    CHECK(push(sim) == OTA_ROLLED_BACK);
    CHECK(sim.booted == 0);
    return 0;
}

static int testOldFirmware() {
    std::vector<uint8_t> image = makeImage();
    SimControl sim(image);
    sim.oldFirmware = true;
    CHECK(push(sim) == OTA_FAILED);
    CHECK(sim.clock <= 2500);
    return 0;
}

static int testNoHandshake() {
    std::vector<uint8_t> image = makeImage();
    SimControl sim(image);
    sim.noHandshake = true;
    CHECK(push(sim) == OTA_FAILED);
    CHECK(sim.clock <= 2500);
    return 0;
}

static int testRefuseBadImage() {
    std::vector<uint8_t> image = makeImage();
    SimControl sim(image);
    CHECK(pushImage(sim, 0, 0) == OTA_FAILED);
    CHECK(pushImage(sim, 12, 0) == OTA_FAILED);
    image[0] = 0x00;
    CHECK(push(sim) == OTA_FAILED);
    CHECK(sim.exchanges == 0);
    return 0;
}

static int testResultNames() {
    CHECK(strcmp(otaResultName(OTA_SAME), "same") == 0);
    CHECK(strcmp(otaResultName(OTA_UPDATED), "updated") == 0);
    CHECK(strcmp(otaResultName(OTA_ROLLED_BACK), "rolled-back") == 0);
    CHECK(strcmp(otaResultName(OTA_FAILED), "failed") == 0);
    return 0;
}

int main() {
    const uint8_t catalogue[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc32(catalogue, 9) == 0xCBF43926); // CRC-32/ISO-HDLC check value

    int failed = testClean() + testCorruptedBothWays() + testResendAfterDrop() + testResendLastChunk() + testLostEndAck() + testEndTimeout() + testLongPush() + testCrcMismatch() +
                 testRollback() + testOldFirmware() + testNoHandshake() + testRefuseBadImage() +
                 testResultNames();
    if (failed) {
        return 1;
    }
    printf("ok\n");
    return 0;
}
