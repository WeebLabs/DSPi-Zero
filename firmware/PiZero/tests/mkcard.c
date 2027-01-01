// Makes the SD card image the emulator test boots with: 64 MB, one FAT32 partition, and the files a user's
// card has that card_store.c looks at. Usage: mkcard card.img config.txt  (built by run_qemu_boot.sh with
// FatFs and -DFATFS_TEST_MKFS=1)
//        mkcard -x card.img name out    copies a file out of the image

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ff.h"
#include "diskio.h"

#define BLOCKS (64u * 2048u)
static FILE *img;

DSTATUS disk_initialize(BYTE d) { (void)d; return 0; }
DSTATUS disk_status(BYTE d) { (void)d; return 0; }
DRESULT disk_read(BYTE d, BYTE *b, LBA_t s, UINT n) {
    (void)d;
    return fseek(img, (long)s * 512, SEEK_SET) || fread(b, 512, n, img) != n ? RES_ERROR : RES_OK;
}
DRESULT disk_write(BYTE d, const BYTE *b, LBA_t s, UINT n) {
    (void)d;
    return fseek(img, (long)s * 512, SEEK_SET) || fwrite(b, 512, n, img) != n ? RES_ERROR : RES_OK;
}
DRESULT disk_ioctl(BYTE d, BYTE c, void *b) {
    (void)d;
    if (c == GET_SECTOR_COUNT) *(LBA_t *)b = BLOCKS;
    if (c == GET_BLOCK_SIZE) *(DWORD *)b = 1;
    return RES_OK;
}

static void must(FRESULT r, const char *what) {
    if (r != FR_OK) {
        fprintf(stderr, "mkcard: %s: FatFs error %d\n", what, r);
        exit(1);
    }
}

static FATFS fs;
static FIL f;

static void put(const char *name, const void *data, UINT len) {
    UINT n;
    must(f_open(&f, name, FA_CREATE_ALWAYS | FA_WRITE), name);
    must(f_write(&f, data, len, &n), name);
    must(f_close(&f), name);
}

int main(int argc, char **argv) {
    static BYTE work[65536];
    UINT n;
    if (argc == 5 && !strcmp(argv[1], "-x")) {
        img = fopen(argv[2], "rb+");
        FILE *out = fopen(argv[4], "wb");
        if (!img || !out) return 1;
        must(f_mount(&fs, "", 1), "mount");
        must(f_open(&f, argv[3], FA_READ), argv[3]);
        do {
            must(f_read(&f, work, sizeof(work), &n), "read");
            fwrite(work, 1, n, out);
        } while (n);
        fclose(out);
        return 0;
    }
    if (argc != 3 || !(img = fopen(argv[1], "wb+"))) return 1;
    fseek(img, BLOCKS * 512L - 1, SEEK_SET);
    fputc(0, img);
    MKFS_PARM p = {.fmt = FM_FAT32, .au_size = 512};
    must(f_mkfs("", &p, work, sizeof(work)), "mkfs");
    must(f_mount(&fs, "", 1), "mount");
    FILE *c = fopen(argv[2], "rb");
    if (!c) return 1;
    n = (UINT)fread(work, 1, sizeof(work), c);
    put("config.txt", work, n);
    memset(work, 0x55, sizeof(work));
    put("kernel.img", work, 40000);
    fclose(img);
    return 0;
}
