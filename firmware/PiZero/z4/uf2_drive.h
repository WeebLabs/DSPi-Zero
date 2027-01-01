#pragma once

// The firmware update drive without its USB part: a small FAT16 disk in RAM, and the collector that finds a
// UF2 file's blocks among the sectors written to it. tests/uf2_drive_test.py runs both on a Mac.
//
// A UF2 file is 512-byte blocks that each say where their 256 bytes go, so a file is known by its blocks, in
// whatever order they come and wherever the host puts them. tools/make_uf2.py makes the files. Every block
// also carries the image's size and CRC-32 in an extension tag, so that the blocks of two builds never mix.

#include <stdbool.h>
#include <stdint.h>

#define UF2_DISK_SECTORS    64000u          // 31 MB: FAT16 with 4 KB clusters
#define UF2_IMAGE_MAX       (8u * 1024u * 1024u)
#define UF2_IMAGE_BASE      0x8000u
// Our own number: an RP2040's or RP2350's file must not pass for the Pi's, or the other way round.
#define UF2_FAMILY          0x5A32D591u
#define UF2_TAG             0x445350u       // "DSP": u32 image size, u32 CRC-32 (zlib's)

enum {
    UF2_IDLE, UF2_RECEIVING, UF2_COMPLETE,
    UF2_OTHER_BOARD,        // another family's blocks
    UF2_BAD_FILE,           // ours, but not as make_uf2.py writes them
};

typedef struct {
    uint8_t *image;         // UF2_IMAGE_MAX bytes
    uint32_t state;
    uint32_t size, crc;     // of the image being received
    uint32_t blocks, got;
    uint32_t seen[UF2_IMAGE_MAX / 256u / 32u];
} uf2_t;

// An empty disk with INFO_UF2.TXT, and FAILED.TXT if `failed` is given.
void uf2_disk_format(uint8_t *disk, const char *info, const char *failed);
void uf2_reset(uf2_t *u);
void uf2_sector(uf2_t *u, const uint8_t *sector);      // one 512-byte sector the host has written
