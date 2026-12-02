#include "control_link/ota_push.hpp"

#include "control_link/protocol.hpp"

// No IDF includes and no heap: the host tests build this file against a simulated Control.
// Replies run one exchange behind, so each reply answers the frame sent before; its seq says which one.
// A refused exchange (Control erasing or rebooting) is not an error: only the timeouts end a phase.

constexpr uint32_t BEGIN_TIMEOUT_MS = 2000;
constexpr uint32_t DATA_TIMEOUT_MS = 2000; // without the position growing
// From the first END: the Control may reboot before its Ack is read, and rebooting isn't an error
constexpr uint32_t END_TIMEOUT_MS = 10000;
constexpr uint32_t CONFIRM_TIMEOUT_MS = 10000;
constexpr uint8_t ESP_IMAGE_MAGIC = 0xE9;

enum send_result_t {
    SEND_ACCEPTED, // the Control acked END
    SEND_REBOOTED, // the Control rebooted but its END Ack got lost
    SEND_FAILED,
};

const char* otaResultName(ota_result_t result) {
    switch (result) {
    case OTA_SAME:
        return "same";
    case OTA_UPDATED:
        return "updated";
    case OTA_ROLLED_BACK:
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
        ota_reply_t ota;
        if (port.exchange(tx, rx) && decodeOtaReply(rx, &ota) && ota.size == size && ota.position == 0) {
            return true;
        }
    }
    return false;
}

// Sends the image 8 bytes at a time, resending from wherever the Control says it is, then END
static send_result_t sendImage(OtaPort& port, uint32_t size, uint32_t crc) {
    uint8_t tx[FRAME_LEN];
    uint8_t rx[FRAME_LEN];
    uint8_t bytes[8];
    uint32_t next = 0;     // offset of the next DATA; END once it reaches size
    uint32_t sent = 0;     // offset of the last DATA sent
    uint32_t furthest = 0; // largest position the Control reported
    bool endSent = false;
    uint32_t since = port.nowMs(); // the last time the position grew, then the first END
    while (true) {
        uint32_t timeout = endSent ? END_TIMEOUT_MS : DATA_TIMEOUT_MS;
        if (port.nowMs() - since >= timeout) {
            return SEND_FAILED;
        }

        if (next < size) {
            port.readImage(next, bytes, 8);
            encodeOtaData(tx, SEQ_OTA_DATA, next, bytes);
        } else {
            encodeOtaEnd(tx, SEQ_OTA_END, crc);
        }
        if (!port.exchange(tx, rx)) {
            continue;
        }
        if (next < size) {
            sent = next;
        } else if (!endSent) {
            endSent = true;
            since = port.nowMs();
        }

        reply_t reply;
        ota_reply_t ota;
        bool readable = decodeReply(rx, &reply);
        bool isOta = decodeOtaReply(rx, &ota) && ota.size == size && ota.position <= size;
        if (!isOta) {
            if (readable && endSent) {
                return SEND_REBOOTED; // a normal reply after END: the Control is running again
            }
            next = sent + 8; // garbled reply, carry on
            continue;
        }

        if (!endSent && ota.position > furthest) {
            furthest = ota.position;
            since = port.nowMs();
        }
        if (reply.seq != SEQ_OTA_END) {
            next = (ota.position == sent) ? sent + 8 : ota.position; // in step, or resend from its position
        } else if (ota.position < size) {
            next = ota.position; // END found a missing chunk
        } else if (reply.status == STATUS_ACK) {
            return SEND_ACCEPTED;
        } else if (reply.status == STATUS_BAD_ARGUMENT) {
            return SEND_FAILED; // CRC mismatch
        }
    }
}

// Waits for the Control to boot and asks if it runs the pushed image
static ota_result_t confirm(OtaPort& port, uint32_t size, uint32_t crc, bool endAcked) {
    uint8_t tx[FRAME_LEN];
    uint8_t rx[FRAME_LEN];
    encodeOtaConfirm(tx, SEQ_OTA_CONFIRM, crc, size);
    uint32_t start = port.nowMs();
    while (port.nowMs() - start < CONFIRM_TIMEOUT_MS) {
        reply_t reply;
        if (!port.exchange(tx, rx) || !decodeReply(rx, &reply) || reply.seq != SEQ_OTA_CONFIRM) {
            continue;
        }
        if (reply.status == STATUS_ACK) {
            return OTA_UPDATED;
        }
        if (reply.status == STATUS_BAD_ARGUMENT) {
            // It runs another image: after an acked END that means the new one was rolled back
            return endAcked ? OTA_ROLLED_BACK : OTA_FAILED;
        }
    }
    return OTA_FAILED;
}

ota_result_t pushImage(OtaPort& port, uint32_t size, uint32_t crc) {
    if (size == 0 || size % 8 != 0) {
        return OTA_FAILED;
    }
    uint8_t first[8];
    port.readImage(0, first, 8);
    if (first[0] != ESP_IMAGE_MAGIC) {
        return OTA_FAILED;
    }

    if (!begin(port, size)) {
        return OTA_FAILED;
    }
    send_result_t sent = sendImage(port, size, crc);
    if (sent == SEND_FAILED) {
        return OTA_FAILED;
    }
    return confirm(port, size, crc, sent == SEND_ACCEPTED);
}
