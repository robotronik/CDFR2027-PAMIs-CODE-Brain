#include "control_link/protocol.hpp"

#include <cstdio>
#include <cstring>

#define CHECK(cond)                                                     \
    if (!(cond)) {                                                      \
        printf("%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                       \
    }

int main() {
    const uint8_t catalogue[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc8(catalogue, 9) == 0xF4); // CRC-8/SMBUS check value

    float x = 120.5f;
    float y = -30.25f;
    float theta = 1.5f;
    uint8_t frame[FRAME_LEN] = {};
    frame[0] = MAGIC;
    frame[1] = STATUS_ACK | FLAG_BATTERY_LOW;
    frame[2] = 7;
    memcpy(&frame[3], &x, 4);
    memcpy(&frame[7], &y, 4);
    memcpy(&frame[11], &theta, 4);
    frame[15] = crc8(frame, 15);

    reply_t reply;
    CHECK(decodeReply(frame, &reply));
    CHECK(reply.status == STATUS_ACK);
    CHECK(reply.flags == FLAG_BATTERY_LOW);
    CHECK(reply.seq == 7);
    CHECK(reply.x == x);
    CHECK(reply.y == y);
    CHECK(reply.theta == theta);

    frame[5] ^= 0x01;
    CHECK(!decodeReply(frame, &reply));

    uint8_t f[FRAME_LEN];
    const uint8_t eight[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    encodeOtaBegin(f, 1, 140000);
    CHECK(f[1] == OP_OTA_BEGIN && f[2] == 1 && f[15] == crc8(f, 15));
    uint32_t v;
    memcpy(&v, &f[3], 4);
    CHECK(v == 140000);
    encodeOtaData(f, SEQ_OTA_DATA, 16, eight);
    CHECK(f[1] == 5 && f[15] == crc8(f, 15) && memcmp(&f[7], eight, 8) == 0);
    memcpy(&v, &f[3], 4);
    CHECK(v == 16);
    encodeOtaEnd(f, SEQ_OTA_END, 7);
    CHECK(f[1] == OP_OTA_END && f[2] == 0xE0 && f[15] == crc8(f, 15));
    memcpy(&v, &f[3], 4);
    CHECK(v == 7);
    encodeOtaConfirm(f, SEQ_OTA_CONFIRM, 7, 64);
    CHECK(f[1] == OP_OTA_CONFIRM && f[2] == 0xC0 && f[15] == crc8(f, 15));
    memcpy(&v, &f[3], 4);
    CHECK(v == 7);
    memcpy(&v, &f[7], 4);
    CHECK(v == 64);

    uint8_t r[FRAME_LEN] = {MAGIC, STATUS_ACK | FLAG_RESTARTED, 9};
    uint32_t position = 136, size = 140000;
    memcpy(&r[3], &position, 4);
    memcpy(&r[7], &size, 4);
    r[15] = crc8(r, 15);
    ota_reply_t o;
    CHECK(decodeOtaReply(r, &o));
    CHECK(o.status == STATUS_ACK && o.flags == FLAG_RESTARTED && o.seq == 9);
    CHECK(o.position == 136 && o.size == 140000);
    r[12] = 1;
    r[15] = crc8(r, 15);
    CHECK(!decodeOtaReply(r, &o));
    r[12] = 0;
    r[15] = crc8(r, 15);
    r[5] ^= 0x01;
    CHECK(!decodeOtaReply(r, &o));

    printf("ok\n");
    return 0;
}
