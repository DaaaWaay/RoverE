#include "protocol.h"
#include <string.h>

uint16_t crc16_ccitt(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x1021;
            else
                crc <<= 1;
        }
    }
    return crc;
}

bool proto_parse_cmd(const uint8_t *buf, uint16_t len, CmdPacket *out) {
    if (len != (uint16_t)sizeof(CmdPacket)) return false;

    // magic
    if (buf[0] != PROTO_MAGIC0 || buf[1] != PROTO_MAGIC1) return false;
    // ver
    if (buf[2] != PROTO_VER) return false;

    uint16_t expected = crc16_ccitt(buf, sizeof(CmdPacket) - 2);
    uint16_t received;
    memcpy(&received, buf + sizeof(CmdPacket) - 2, 2); // little-endian on RP2040
    if (expected != received) return false;

    memcpy(out, buf, sizeof(CmdPacket));
    if ((out->flags & ~3u) || out->left < -1000 || out->left > 1000 || out->right < -1000 || out->right > 1000) return false;
    return true;
}
