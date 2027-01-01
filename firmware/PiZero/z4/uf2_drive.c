#include "uf2_drive.h"

#include <string.h>

#define SECTOR      512u
#define PER_CLUSTER 8u
#define FAT_SECTORS 32u             // 16 bits for each of up to 8192 clusters
#define ROOT_SECTORS 32u            // 512 entries
#define FAT1        1u
#define ROOT        (FAT1 + 2u * FAT_SECTORS)
#define DATA        (ROOT + ROOT_SECTORS)

static void put16(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *p, uint32_t v) {
    put16(p, v);
    put16(p + 2, v >> 16);
}

static uint32_t get32(const uint8_t *p) {
    return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

// A file of at most one cluster, in cluster `n`. Without text, the disk's name.
static void entry(uint8_t *disk, uint32_t n, const char *name, const char *text) {
    uint8_t *e = disk + ROOT * SECTOR + n * 32u;
    uint32_t size = text ? (uint32_t)strlen(text) : 0;
    memcpy(e, name, 11);
    e[11] = text ? 0x01 : 0x08;     // read only, or the volume label
    put16(e + 24, (2027u - 1980u) << 9 | 1u << 5 | 1u);
    if (size == 0) {
        return;
    }
    put16(e + 26, n + 1u);
    put32(e + 28, size);
    memcpy(disk + (DATA + (n - 1u) * PER_CLUSTER) * SECTOR, text, size);
    for (uint32_t f = 0; f < 2u; f++) {
        put16(disk + (FAT1 + f * FAT_SECTORS) * SECTOR + (n + 1u) * 2u, 0xFFFF);
    }
}

void uf2_disk_format(uint8_t *disk, const char *info, const char *failed) {
    memset(disk, 0, (DATA + 2u * PER_CLUSTER) * SECTOR);
    memcpy(disk, "\xEB\x3C\x90" "DSPI    ", 11);
    put16(disk + 11, SECTOR);
    disk[13] = PER_CLUSTER;
    put16(disk + 14, FAT1);
    disk[16] = 2;
    put16(disk + 17, ROOT_SECTORS * SECTOR / 32u);
    put16(disk + 19, UF2_DISK_SECTORS);
    disk[21] = 0xF8;
    put16(disk + 22, FAT_SECTORS);
    put16(disk + 24, 63);
    put16(disk + 26, 255);
    disk[36] = 0x80;
    disk[38] = 0x29;
    put32(disk + 39, UF2_FAMILY);
    memcpy(disk + 43, "DSPI-ZERO  FAT16   ", 19);
    disk[510] = 0x55;
    disk[511] = 0xAA;
    for (uint32_t f = 0; f < 2u; f++) {
        put32(disk + (FAT1 + f * FAT_SECTORS) * SECTOR, 0xFFFFFFF8u);
    }
    entry(disk, 0, "DSPI-ZERO  ", NULL);
    entry(disk, 1, "INFO_UF2TXT", info);
    if (failed) {
        entry(disk, 2, "FAILED  TXT", failed);
    }
}

void uf2_reset(uf2_t *u) {
    u->state = UF2_IDLE;
    u->size = u->crc = u->blocks = u->got = 0;
}

void uf2_sector(uf2_t *u, const uint8_t *s) {
    if (get32(s) != 0x0A324655u || get32(s + 4) != 0x9E5D5157u || get32(s + 508) != 0x0AB16F30u) {
        return;     // the file system's own, or another file's
    }
    uint32_t flags = get32(s + 8), at = get32(s + 12), n = get32(s + 20), blocks = get32(s + 24);
    if (!(flags & 0x2000u) || get32(s + 28) != UF2_FAMILY) {
        if (u->state != UF2_COMPLETE) {
            uf2_reset(u);
            u->state = UF2_OTHER_BOARD;
        }
        return;
    }
    const uint8_t *tag = s + 32 + 256;
    uint32_t size = get32(tag + 4), crc = get32(tag + 8);
    if (!(flags & 0x8000u) || get32(s + 16) != 256u || get32(tag) != (UF2_TAG << 8 | 12u) || size < 4096u ||
        size > UF2_IMAGE_MAX || blocks != (size + 255u) / 256u || n >= blocks || at != UF2_IMAGE_BASE + n * 256u) {
        if (u->state != UF2_COMPLETE) {
            uf2_reset(u);
            u->state = UF2_BAD_FILE;
        }
        return;
    }
    if (u->blocks == 0 || u->size != size || u->crc != crc) {       // a first file, or another one
        uf2_reset(u);
        memset(u->seen, 0, sizeof(u->seen));
        u->state = UF2_RECEIVING;
        u->size = size;
        u->crc = crc;
        u->blocks = blocks;
    }
    if (u->seen[n / 32u] >> (n % 32u) & 1u) {
        return;
    }
    u->seen[n / 32u] |= 1u << (n % 32u);
    memcpy(u->image + n * 256u, s + 32, 256);
    if (++u->got == blocks) {
        u->state = UF2_COMPLETE;
    }
}
