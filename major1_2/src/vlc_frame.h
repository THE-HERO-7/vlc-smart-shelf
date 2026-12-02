/*
  Shared VLC frame definition. The SAME file goes in both projects.

  Frame (MSB first, Manchester OOK, bit 0 = chips "01", bit 1 = chips "10"):
    [0xAA][0xAA]  preamble   (16 bits)
    [0x2D]        sync       (8 bits)
    [ID_H][ID_L]  item id    (16 bits)
    [STATUS]      1 = lifted, 0 = returned (8 bits)
    [CRC8]        poly 0x07 over ID_H, ID_L, STATUS (8 bits)
    [0]           stop bit   (1 bit, ends with LED on then off so the last edge exists)
  Total 57 bits = 114 chips = 57 ms at 1 kbps.
  LED ON = chip 1 = comparator output HIGH.
*/
#pragma once
#include <stdint.h>

#define VLC_CHIP_US    500   // 1 chip = 500 us -> 1 kbps data rate
#define VLC_SYNC_BYTE  0x2D
#define VLC_FRAME_BITS 57

static inline uint8_t vlc_crc8(const uint8_t *d, int len) {
    uint8_t crc = 0;
    for (int i = 0; i < len; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

// Fills bits[] with the frame, returns the bit count (VLC_FRAME_BITS).
static inline int vlc_build_bits(uint16_t id, uint8_t status, uint8_t *bits) {
    uint8_t body[3] = { (uint8_t)(id >> 8), (uint8_t)(id & 0xFF), status };
    uint8_t bytes[7] = { 0xAA, 0xAA, VLC_SYNC_BYTE, body[0], body[1], body[2], vlc_crc8(body, 3) };
    int n = 0;
    for (int i = 0; i < 7; i++) {
        for (int b = 7; b >= 0; b--) {
            bits[n++] = (uint8_t)((bytes[i] >> b) & 1);
        }
    }
    bits[n++] = 0; // stop bit
    return n;
}

// Finds the sync byte in a decoded bit stream and checks the CRC.
// Returns 1 and fills id/status on success, 0 otherwise.
static inline int vlc_parse_bits(const uint8_t *bits, int nbits, uint16_t *id, uint8_t *status) {
    for (int i = 0; i + 8 + 32 <= nbits; i++) {
        uint8_t v = 0;
        for (int k = 0; k < 8; k++) v = (uint8_t)((v << 1) | bits[i + k]);
        if (v != VLC_SYNC_BYTE) continue;

        const uint8_t *p = bits + i + 8;
        uint8_t body[3];
        for (int j = 0; j < 3; j++) {
            uint8_t x = 0;
            for (int k = 0; k < 8; k++) x = (uint8_t)((x << 1) | p[j * 8 + k]);
            body[j] = x;
        }
        uint8_t crc = 0;
        for (int k = 0; k < 8; k++) crc = (uint8_t)((crc << 1) | p[24 + k]);

        if (crc != vlc_crc8(body, 3)) return 0;
        if (body[2] > 1) return 0;
        *id = (uint16_t)(((uint16_t)body[0] << 8) | body[1]);
        *status = body[2];
        return 1;
    }
    return 0;
}
