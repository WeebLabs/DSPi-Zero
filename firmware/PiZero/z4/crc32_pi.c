// DSPi's crc32.c, faster: the same CRC-32 and the same call. Every save checks all stored presets and the
// settings log. DSPi's bit by bit version takes longer over that than the output rings hold, which its mute
// covers on the RP2350 and nothing does here (DSPI_PLATFORM_LIVE_FLASH).

#include "crc32.h"

#if BCM_VERSION == 2837

// The Cortex-A53's CRC32 instructions.
uint32_t crc32_update(uint32_t crc, const void *data, size_t len) {
    const uint8_t *p = data;
    crc = ~crc;
    while (len && ((uintptr_t)p & 3u)) {
        __asm__(".arch_extension crc\n\tcrc32b %0, %0, %1" : "+r"(crc) : "r"((uint32_t)*p++));
        len--;
    }
    for (; len >= 16u; len -= 16u, p += 16) {
        const uint32_t *w = (const uint32_t *)(const void *)p;
        __asm__(".arch_extension crc\n\tcrc32w %0, %0, %1\n\tcrc32w %0, %0, %2\n\tcrc32w %0, %0, %3\n\t"
                "crc32w %0, %0, %4" : "+r"(crc) : "r"(w[0]), "r"(w[1]), "r"(w[2]), "r"(w[3]));
    }
    for (; len >= 4u; len -= 4u, p += 4) {
        __asm__(".arch_extension crc\n\tcrc32w %0, %0, %1" : "+r"(crc) : "r"(*(const uint32_t *)(const void *)p));
    }
    while (len--) {
        __asm__(".arch_extension crc\n\tcrc32b %0, %0, %1" : "+r"(crc) : "r"((uint32_t)*p++));
    }
    return ~crc;
}

#else

uint32_t crc32_update(uint32_t crc, const void *data, size_t len) {
    static uint32_t table[256];
    if (table[1] == 0) {
        for (uint32_t i = 0; i < 256u; i++) {
            uint32_t c = i;
            for (int k = 0; k < 8; k++) {
                c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
            }
            table[i] = c;
        }
    }
    const uint8_t *p = data;
    crc = ~crc;
    while (len--) {
        crc = (crc >> 8) ^ table[(crc ^ *p++) & 0xFFu];
    }
    return ~crc;
}

#endif
