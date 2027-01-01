#include "card_store.h"

#include <string.h>

#include "board.h"
#include "crc32.h"

#include "ff.h"
#include "diskio.h"

#define FILE_NAME   "dspi-settings.dat"
#define OLD_NAME    "dspi-settings.old"
#define KERNEL      "kernel.img"
#define KERNEL_NEW  "kernel.new"
#define KERNEL_OLD  "kernel.old"
#define BLOCK       512u
#define MAX_BLOCKS  512u                    // pico_shim.c's 256 KB window

static card_store_status_t st = {.magic = CARD_STORE_MAGIC};
static FATFS fs;
static FIL file;
static uint8_t *win;
static uint32_t win_blocks;
static uint32_t lba_of[MAX_BLOCKS];         // where each block of the file is on the card

// ---------------------------------------------------------------------------------------------------
// FatFs's disk

DSTATUS disk_initialize(BYTE drive) {
    (void)drive;
    sd_status_t s;
    sd_status(&s);
    return s.ready ? 0 : STA_NOINIT;
}

DSTATUS disk_status(BYTE drive) {
    return disk_initialize(drive);
}

DRESULT disk_read(BYTE drive, BYTE *buf, LBA_t sector, UINT count) {
    (void)drive;
    return sd_read(sector, buf, count) ? RES_OK : RES_ERROR;
}

DRESULT disk_write(BYTE drive, const BYTE *buf, LBA_t sector, UINT count) {
    (void)drive;
    return sd_write(sector, buf, count) ? RES_OK : RES_ERROR;
}

DRESULT disk_ioctl(BYTE drive, BYTE cmd, void *buf) {
    (void)drive, (void)buf;
    return cmd == CTRL_SYNC ? RES_OK : RES_PARERR;      // sd_write() returns once the card is done
}

// ---------------------------------------------------------------------------------------------------
// The settings file

static bool ok(FRESULT r) {
    if (r != FR_OK) {
        st.fat_result = r;
    }
    return r == FR_OK;
}

// A new file with the window's contents, as an erased flash reads. Its directory entry gets the size only
// once the data is there, so a power cut leaves an empty file, which the next start replaces.
static bool create(void) {
    UINT n = 0;
    uint32_t size = win_blocks * BLOCK;
    if (!ok(f_open(&file, FILE_NAME, FA_CREATE_ALWAYS | FA_READ | FA_WRITE))) {
        return false;
    }
    f_expand(&file, size, 1);       // in one piece if it can be. f_write() finds room otherwise
    bool good = ok(f_write(&file, win, size, &n)) && n == size;
    good = ok(f_sync(&file)) && good;
    if (!good) {
        f_close(&file);
        return false;
    }
    st.created = 1;
    return true;
}

// Where the open file's blocks are, from its cluster chain.
static bool map_blocks(void) {
    static DWORD chain[2u * MAX_BLOCKS + 2u];
    chain[0] = sizeof(chain) / sizeof(chain[0]);
    file.cltbl = chain;
    FRESULT r = f_lseek(&file, CREATE_LINKMAP);
    file.cltbl = NULL;
    if (!ok(r)) {
        return false;
    }
    uint32_t b = 0;
    for (const DWORD *p = &chain[1]; *p && b < win_blocks; p += 2) {
        uint32_t lba = (uint32_t)fs.database + (p[1] - 2u) * fs.csize;
        for (uint32_t i = 0; i < p[0] * fs.csize && b < win_blocks; i++) {
            lba_of[b++] = lba + i;
        }
    }
    return b == win_blocks;
}

static bool open_file(void) {
    FRESULT r = f_open(&file, FILE_NAME, FA_READ | FA_WRITE);
    if (r == FR_OK && f_size(&file) != win_blocks * BLOCK) {
        bool empty = f_size(&file) == 0;
        f_close(&file);
        if (!empty) {       // not one of ours, or from another version: keep it aside
            f_unlink(OLD_NAME);
            if (!ok(f_rename(FILE_NAME, OLD_NAME))) {
                return false;
            }
        }
        r = FR_NO_FILE;
    }
    return r == FR_NO_FILE ? create() : ok(r);
}

void card_store_init(uint8_t *window, uint32_t size) {
    uint32_t t0 = board_micros();
    win = window;
    win_blocks = size / BLOCK;
    if (win_blocks <= MAX_BLOCKS && sd_init() && ok(f_mount(&fs, "", 1)) && open_file()) {
        bool good = map_blocks();
        // Read the blocks as they will be written, which checks the map too. A file that cannot be read
        // whole is left alone: the settings in it may be good.
        for (uint32_t b = 0; good && b < win_blocks;) {
            uint32_t n = 1;
            while (b + n < win_blocks && lba_of[b + n] == lba_of[b] + n) {
                n++;
            }
            good = sd_read(lba_of[b], win + b * BLOCK, n);
            b += n;
        }
        f_close(&file);
        if (good) {
            st.state = CARD_STORE_READY;
        } else {
            memset(win, 0xFF, size);
        }
    }
    st.load_us = board_micros() - t0;
}

// ---------------------------------------------------------------------------------------------------
// The queue, oldest first

#define QUEUE_BLOCKS 512u       // all of DSPi's store. Its largest operation, an erase, changes less

static struct {
    uint32_t block;
    uint8_t data[BLOCK] __attribute__((aligned(4)));
} queue[QUEUE_BLOCKS];
static uint32_t queue_head;
static uint32_t writing;        // this many of the oldest blocks are with the card
static uint32_t save_from_us, retry_from_us;

bool card_store_room(uint32_t size) {
    return st.state == CARD_STORE_NONE || st.queued + size / BLOCK + 1u <= QUEUE_BLOCKS;
}

void card_store_changed(uint32_t offset, uint32_t size) {
    if (st.state == CARD_STORE_NONE || size == 0) {
        return;
    }
    for (uint32_t b = offset / BLOCK; b <= (offset + size - 1u) / BLOCK; b++) {
        uint32_t last = (queue_head + st.queued - 1u) % QUEUE_BLOCKS;
        // Two pages make a block, so the second page joins the first. Never an older entry: the order counts.
        if (st.queued == 0 || queue[last].block != b || st.queued <= writing) {
            if (st.queued == QUEUE_BLOCKS) {
                return;         // card_store_room() was not asked
            }
            if (st.queued++ == 0) {
                save_from_us = board_micros();
            }
            last = (queue_head + st.queued - 1u) % QUEUE_BLOCKS;
            queue[last].block = b;
        }
        memcpy(queue[last].data, win + b * BLOCK, BLOCK);
    }
}

static void queue_step(void) {
    if (st.queued == 0 || (!writing && st.state == CARD_STORE_FAILED && board_micros() - retry_from_us < 1000000u)) {
        return;
    }
    uint32_t t0 = board_micros();
    sd_progress_t p = SD_BUSY;
    if (!writing) {
        // As many as follow each other both in the queue and on the card. They are written first to last.
        uint32_t lba = lba_of[queue[queue_head].block], n = 1;
        while (n < st.queued && n < 64u && queue_head + n < QUEUE_BLOCKS &&
               lba_of[queue[queue_head + n].block] == lba + n) {
            n++;
        }
        writing = sd_write_begin(lba, queue[queue_head].data, n, sizeof(queue[0])) ? n : 0;
        p = writing ? SD_BUSY : SD_FAILED;
    }
    if (writing) {
        p = sd_write_poll();
    }
    uint32_t now = board_micros();
    st.step_max_us = now - t0 > st.step_max_us ? now - t0 : st.step_max_us;
    if (p == SD_BUSY) {
        return;
    }
    uint32_t n = writing;
    writing = 0;
    if (p == SD_FAILED) {
        st.state = CARD_STORE_FAILED;
        st.failures++;
        retry_from_us = now;
        return;
    }
    st.state = CARD_STORE_READY;
    st.blocks_written += n;
    queue_head = (queue_head + n) % QUEUE_BLOCKS;
    st.queued -= n;
    if (st.queued == 0) {
        queue_head = 0;         // the next save finds these entries in the cache
        st.saves++;
        st.save_max_us = now - save_from_us > st.save_max_us ? now - save_from_us : st.save_max_us;
    }
}

bool card_store_sync(void) {
    uint32_t t0 = board_micros(), failures = st.failures;
    while (st.queued && st.failures == failures && board_micros() - t0 < 5000000u) {
        if (st.state == CARD_STORE_FAILED) {
            retry_from_us = board_micros() - 1000000u;      // the last chance: now
        }
        queue_step();
    }
    return st.queued == 0;
}

uint32_t card_store_state(void) {
    return st.state;
}

void card_store_status(card_store_status_t *out) {
    sd_status(&st.sd);
    *out = st;
}

// ---------------------------------------------------------------------------------------------------
// A new kernel

// Above the USB loader (loader_proto.h), below everything the VideoCore holds.
static uint8_t *const staged = (uint8_t *)0x03000000u;
static uint32_t staged_crc;

bool card_install_begin(uint32_t size, uint32_t crc) {
    if (size < 4096u || size > CARD_INSTALL_MAX || st.install == CARD_INSTALL_BUSY) {
        return false;
    }
    st.install = CARD_INSTALL_RECEIVING;
    st.install_size = size;
    st.install_received = 0;
    staged_crc = crc;
    return true;
}

uint8_t *card_install_buffer(uint32_t offset, uint32_t size) {
    if (st.install != CARD_INSTALL_RECEIVING || offset != st.install_received || size > st.install_size - offset) {
        return NULL;
    }
    return staged + offset;
}

void card_install_received(uint32_t size) {
    st.install_received += size;
}

bool card_install_commit(void) {
    if (st.install != CARD_INSTALL_RECEIVING || st.install_received != st.install_size) {
        return false;
    }
    st.install = CARD_INSTALL_BUSY;
    return true;
}

// The line `want` is in config.txt, not commented out.
static bool config_has(const char *text, const char *want) {
    size_t n = strlen(want);
    for (const char *p = text; (p = strstr(p, want)); p += n) {
        if ((p == text || p[-1] == '\n') && (p[n] == '\0' || p[n] == '\r' || p[n] == '\n')) {
            return true;
        }
    }
    return false;
}

// The card boots kernel.img at 0x8000. On the loader-only card, kernel.img is the loader at 32 MB, and DSPi
// in its place would not start.
static bool card_boots_kernel(void) {
    static char text[4096];
    UINT n = 0;
    if (!ok(f_open(&file, "config.txt", FA_READ))) {
        return false;
    }
    bool good = ok(f_read(&file, text, sizeof(text) - 1u, &n));
    f_close(&file);
    text[n] = '\0';
    return good && config_has(text, "kernel=" KERNEL) && config_has(text, "kernel_address=0x8000");
}

static bool write_kernel(void) {
    static uint8_t back[4096] __attribute__((aligned(4)));
    UINT n = 0;
    if (!ok(f_open(&file, KERNEL_NEW, FA_CREATE_ALWAYS | FA_WRITE))) {
        return false;
    }
    bool good = ok(f_write(&file, staged, st.install_size, &n)) && n == st.install_size;
    good = ok(f_close(&file)) && good;
    // Read it back from the card before the old one goes.
    if (!good || !ok(f_open(&file, KERNEL_NEW, FA_READ))) {
        return false;
    }
    uint32_t crc = 0, total = 0;
    do {
        good = ok(f_read(&file, back, sizeof(back), &n));
        crc = crc32_update(crc, back, n);
        total += n;
    } while (good && n == sizeof(back));
    f_close(&file);
    if (!good || total != st.install_size || crc != staged_crc) {
        return false;
    }
    f_unlink(KERNEL_OLD);
    FRESULT r = f_rename(KERNEL, KERNEL_OLD);
    if (r != FR_OK && r != FR_NO_FILE) {
        return ok(r);
    }
    if (!ok(f_rename(KERNEL_NEW, KERNEL))) {
        f_rename(KERNEL_OLD, KERNEL);
        return false;
    }
    return true;
}

void card_store_poll(void) {
    extern const uint32_t _start[];
    queue_step();
    if (st.install != CARD_INSTALL_BUSY || st.queued) {
        return;
    }
    if (crc32_update(0, staged, st.install_size) != staged_crc || *(const uint32_t *)(void *)staged != _start[0]) {
        st.install = CARD_INSTALL_BAD_IMAGE;
    } else if (fs.fs_type == 0 || !card_boots_kernel()) {
        st.install = CARD_INSTALL_BAD_CARD;
    } else {
        st.install = write_kernel() ? CARD_INSTALL_DONE : CARD_INSTALL_WRITE_ERROR;
    }
}
