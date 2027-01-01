#pragma once

// The micro SD card, through the BCM2837's EMMC controller (an SDHCI block), polled, 4 bits at 25 MHz.
// The VideoCore boots from the card through the other controller; sd_init() moves the card's pins over
// and starts the card afresh. Interrupts are left alone.

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t ready;         // 1 once the card answers and can be read
    uint32_t error;         // where the last failure was: SD_ERR_*, 0 if none
    uint32_t status;        // the controller's interrupt word, or the card's status, at that failure
    uint32_t blocks;        // the card's size in 512-byte blocks
    uint32_t clock_hz;      // the card's clock
    uint32_t retries;       // transfers that had to be repeated
    uint32_t init_us;
    uint32_t write_max_us;  // the longest sd_write()
} sd_status_t;

enum { SD_ERR_NONE, SD_ERR_CONTROLLER, SD_ERR_NO_CARD, SD_ERR_INIT, SD_ERR_READ, SD_ERR_WRITE, SD_ERR_RANGE };

bool sd_init(void);
bool sd_read(uint32_t lba, void *buf, uint32_t blocks);
bool sd_write(uint32_t lba, const void *buf, uint32_t blocks);  // true once the card has programmed it

// Up to 128 blocks in the background, each `stride` bytes after the one before: begin, then poll until it is
// not SD_BUSY. A poll moves one block at most and takes some microseconds, whatever the card is doing. The
// data must stay as it is until then, and no other call may come between.
typedef enum { SD_BUSY, SD_DONE, SD_FAILED } sd_progress_t;
bool sd_write_begin(uint32_t lba, const void *buf, uint32_t blocks, uint32_t stride);
sd_progress_t sd_write_poll(void);
void sd_status(sd_status_t *out);
