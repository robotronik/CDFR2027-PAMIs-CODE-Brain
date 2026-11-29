#include "control_link/ota_push.hpp"

#include "control_link/protocol.hpp"

// No IDF includes and no heap: the host tests build this file against a simulated Control

constexpr uint32_t BEGIN_TIMEOUT_MS = 2000;
constexpr uint32_t DATA_TIMEOUT_MS = 2000; // without the position growing, until the first END
// From the first END: the Control may reboot before its Ack is read, and rebooting isn't an error
constexpr uint32_t END_TIMEOUT_MS = 10000;
constexpr uint32_t CONFIRM_TIMEOUT_MS = 10000;
constexpr uint8_t ESP_IMAGE_MAGIC = 0xE9;

enum phase_t {
    PHASE_BEGIN,
    PHASE_DATA,
    PHASE_CONFIRM,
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

ota_result_t pushImage(OtaPort& port, uint32_t size, uint32_t crc) {
    uint8_t bytes[8];
    if (size == 0 || size % 8 != 0) {
        return OTA_FAILED;
    }
    port.readImage(0, bytes, 8);
    if (bytes[0] != ESP_IMAGE_MAGIC) {
        return OTA_FAILED;
    }

    phase_t phase = PHASE_BEGIN;
    uint32_t next = 0; // offset of the next DATA; END once it reaches size
    uint32_t sent = 0; // offset of the last DATA sent
    uint32_t largest = 0;
    bool endSent = false;
    bool accepted = false;
    uint32_t since = port.nowMs(); // phase start, the last growth before END, or the first END
    uint8_t tx[FRAME_LEN];
    uint8_t rx[FRAME_LEN];
    while (true) {
        uint32_t timeout = BEGIN_TIMEOUT_MS;
        if (phase == PHASE_DATA) {
            timeout = endSent ? END_TIMEOUT_MS : DATA_TIMEOUT_MS;
        } else if (phase == PHASE_CONFIRM) {
            timeout = CONFIRM_TIMEOUT_MS;
        }
        if (port.nowMs() - since >= timeout) {
            return OTA_FAILED;
        }

        if (phase == PHASE_BEGIN) {
            encodeOtaBegin(tx, SEQ_OTA_DATA, size);
        } else if (phase == PHASE_CONFIRM) {
            encodeOtaConfirm(tx, SEQ_OTA_CONFIRM, crc, size);
        } else if (next == size) {
            encodeOtaEnd(tx, SEQ_OTA_END, crc);
        } else {
            port.readImage(next, bytes, 8);
            encodeOtaData(tx, SEQ_OTA_DATA, next, bytes);
        }
        // A refused handshake (Control erasing or rebooting) isn't an error, only the timeouts count
        if (!port.exchange(tx, rx)) {
            continue;
        }
        if (phase == PHASE_DATA && next == size) {
            if (!endSent) {
                since = port.nowMs();
            }
            endSent = true;
        } else if (phase == PHASE_DATA) {
            sent = next;
        }

        // The reply answers the previous request, its seq says which one
        reply_t reply;
        ota_reply_t ota;
        bool readable = decodeReply(rx, &reply);
        bool isOta = decodeOtaReply(rx, &ota) && ota.size == size && ota.position <= size;

        if (phase == PHASE_BEGIN) {
            if (isOta && ota.position == 0) {
                phase = PHASE_DATA;
                since = port.nowMs();
            }
        } else if (phase == PHASE_DATA) {
            if (readable && !isOta && endSent) {
                // The END Ack got lost and the Control rebooted, CONFIRM tells what it booted
                phase = PHASE_CONFIRM;
                since = port.nowMs();
            } else if (!isOta) {
                next = sent + 8;
            } else {
                if (!endSent && ota.position > largest) {
                    largest = ota.position;
                    since = port.nowMs();
                }
                if (reply.seq != SEQ_OTA_END) {
                    next = (ota.position == sent) ? sent + 8 : ota.position;
                } else if (ota.position < size) {
                    next = ota.position;
                } else if (reply.status == STATUS_ACK) {
                    accepted = true;
                    phase = PHASE_CONFIRM;
                    since = port.nowMs();
                } else if (reply.status == STATUS_BAD_ARGUMENT) {
                    return OTA_FAILED; // CRC mismatch
                }
            }
        } else if (readable && reply.seq == SEQ_OTA_CONFIRM) {
            if (reply.status == STATUS_ACK) {
                return OTA_UPDATED;
            }
            if (reply.status == STATUS_BAD_ARGUMENT) {
                return accepted ? OTA_ROLLED_BACK : OTA_FAILED;
            }
        }
    }
}
