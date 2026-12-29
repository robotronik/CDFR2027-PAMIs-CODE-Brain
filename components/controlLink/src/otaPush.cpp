#include "controlLink/otaPush.hpp"

#include "controlLink/protocol.hpp"

// No IDF includes and no heap: the host tests build this file against a simulated Control.
// Replies run one exchange behind, so each reply answers the frame sent before; its seq says which one.
// A refused exchange (Control erasing or rebooting) is not an error: only the timeouts end a phase.

constexpr uint32_t BEGIN_TIMEOUT_MS = 2000;
constexpr uint32_t DATA_TIMEOUT_MS = 2000; // without the position growing
// From the first END: the Control may reboot before its Ack is read, and rebooting isn't an error
constexpr uint32_t END_TIMEOUT_MS = 10000;
constexpr uint32_t CONFIRM_TIMEOUT_MS = 10000;
constexpr uint8_t ESP_IMAGE_MAGIC = 0xE9;
constexpr uint32_t CHUNK_BYTES = 8;

enum class SendResult {
    Accepted, // the Control acked END
    Rebooted, // the Control rebooted but its END Ack got lost
    Failed,
};

const char* otaResultName(OtaResult result) {
    switch (result) {
        case OtaResult::Same:
            return "same";
        case OtaResult::Updated:
            return "updated";
        case OtaResult::RolledBack:
            return "rolled-back";
        default:
            return "failed";
    }
}

// Sends BEGIN until the Control says it waits for the first chunk
static bool begin(OtaPort& port, uint32_t size) {
    uint8_t tx[FRAME_LEN];
    uint8_t rx[FRAME_LEN];
    encodeOtaBegin(tx, SEQ_OTA_DATA, size);
    uint32_t start = port.nowMs();
    while (port.nowMs() - start < BEGIN_TIMEOUT_MS) {
        OtaReply ota;
        if (port.exchange(tx, rx) && decodeOtaReply(rx, &ota) && ota.size == size && ota.position == 0) {
            return true;
        }
    }
    return false;
}

struct SendState {
        uint32_t nextOffset = 0;        // offset of the next DATA; END once it reaches size
        uint32_t lastSentOffset = 0;
        uint32_t furthestPosition = 0;
        bool endSent = false;
        uint32_t lastProgressMs = 0;    // the last time the position grew, then the first END
};

static void encodeNext(OtaPort& port, const SendState& state, uint32_t size, uint32_t crc, uint8_t* tx) {
    if (state.nextOffset < size) {
        uint8_t bytes[CHUNK_BYTES];
        port.readImage(state.nextOffset, bytes, CHUNK_BYTES);
        encodeOtaData(tx, SEQ_OTA_DATA, state.nextOffset, bytes);
    } else {
        encodeOtaEnd(tx, SEQ_OTA_END, crc);
    }
}

static void markSent(OtaPort& port, SendState& state, uint32_t size) {
    if (state.nextOffset < size) {
        state.lastSentOffset = state.nextOffset;
    } else if (!state.endSent) {
        state.endSent = true;
        state.lastProgressMs = port.nowMs();
    }
}

// True when the push is over, *result says how
static bool handlePushReply(OtaPort& port, SendState& state, const uint8_t* rx, uint32_t size, SendResult* result) {
    Reply reply;
    OtaReply ota;
    bool readable = decodeReply(rx, &reply);
    bool isOtaReply = decodeOtaReply(rx, &ota) && ota.size == size && ota.position <= size;
    if (!isOtaReply) {
        if (readable && state.endSent) {
            *result = SendResult::Rebooted; // a normal reply after END: the Control is running again
            return true;
        }
        state.nextOffset = state.lastSentOffset + CHUNK_BYTES; // garbled reply, carry on
        return false;
    }

    if (!state.endSent && ota.position > state.furthestPosition) {
        state.furthestPosition = ota.position;
        state.lastProgressMs = port.nowMs();
    }
    if (reply.seq != SEQ_OTA_END) {
        bool inStep = ota.position == state.lastSentOffset;
        state.nextOffset = inStep ? state.lastSentOffset + CHUNK_BYTES : ota.position;
    } else if (ota.position < size) {
        state.nextOffset = ota.position; // END found a missing chunk
    } else if (reply.status == Status::Ack) {
        *result = SendResult::Accepted;
        return true;
    } else if (reply.status == Status::BadArgument) {
        *result = SendResult::Failed; // CRC mismatch
        return true;
    }
    return false;
}

// Sends the image CHUNK_BYTES at a time, resending from wherever the Control says it is, then END
static SendResult sendImage(OtaPort& port, uint32_t size, uint32_t crc) {
    uint8_t tx[FRAME_LEN];
    uint8_t rx[FRAME_LEN];
    SendState state;
    state.lastProgressMs = port.nowMs();
    while (true) {
        uint32_t timeout = state.endSent ? END_TIMEOUT_MS : DATA_TIMEOUT_MS;
        if (port.nowMs() - state.lastProgressMs >= timeout) {
            return SendResult::Failed;
        }

        encodeNext(port, state, size, crc, tx);
        if (!port.exchange(tx, rx)) {
            continue;
        }
        markSent(port, state, size);

        SendResult result = SendResult::Failed;
        if (handlePushReply(port, state, rx, size, &result)) {
            return result;
        }
    }
}

// Waits for the Control to boot and asks if it runs the pushed image
static OtaResult confirm(OtaPort& port, uint32_t size, uint32_t crc, bool endAcked) {
    uint8_t tx[FRAME_LEN];
    uint8_t rx[FRAME_LEN];
    encodeOtaConfirm(tx, SEQ_OTA_CONFIRM, crc, size);
    uint32_t start = port.nowMs();
    while (port.nowMs() - start < CONFIRM_TIMEOUT_MS) {
        Reply reply;
        if (!port.exchange(tx, rx) || !decodeReply(rx, &reply) || reply.seq != SEQ_OTA_CONFIRM) {
            continue;
        }
        if (reply.status == Status::Ack) {
            return OtaResult::Updated;
        }
        if (reply.status == Status::BadArgument) {
            // It runs another image: after an acked END that means the new one was rolled back
            return endAcked ? OtaResult::RolledBack : OtaResult::Failed;
        }
    }
    return OtaResult::Failed;
}

OtaResult pushImage(OtaPort& port, uint32_t size, uint32_t crc) {
    if (size == 0 || size % CHUNK_BYTES != 0) {
        return OtaResult::Failed;
    }
    uint8_t first[CHUNK_BYTES];
    port.readImage(0, first, CHUNK_BYTES);
    if (first[0] != ESP_IMAGE_MAGIC) {
        return OtaResult::Failed;
    }

    if (!begin(port, size)) {
        return OtaResult::Failed;
    }
    SendResult sent = sendImage(port, size, crc);
    if (sent == SendResult::Failed) {
        return OtaResult::Failed;
    }
    return confirm(port, size, crc, sent == SendResult::Accepted);
}
