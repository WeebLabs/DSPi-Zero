#pragma once

// What the Pi keeps on its SD card: DSPi's stored settings, and the kernel the board boots.
//
// DSPi writes its settings log and presets to the top of a Pico 2's flash, which pico_shim.c holds in RAM.
// The file dspi-settings.dat on the boot partition is a byte-for-byte copy of that window. It is read at
// start-up. What DSPi then erases and programs is queued as 512-byte blocks and written to the card in the
// background, one short step per pass of the main loop, so the audio plays on. The blocks are written in
// the order DSPi changed them: a power cut leaves the card as it would leave the flash, a moment earlier.
// The file never changes size or place after it is made, so a save writes nothing else of the file system.

#include <stdbool.h>
#include <stdint.h>

#include "sdcard.h"

enum {
    CARD_STORE_NONE,        // no card, or no usable file system: settings last until the reset
    CARD_STORE_READY,
    CARD_STORE_FAILED,      // the card refuses a block. It is tried again every second
};

enum {      // card_store_status_t.install
    CARD_INSTALL_IDLE, CARD_INSTALL_RECEIVING, CARD_INSTALL_BUSY, CARD_INSTALL_DONE,
    CARD_INSTALL_BAD_IMAGE,     // size, CRC or first instruction
    CARD_INSTALL_BAD_CARD,      // no card, or its config.txt does not start kernel.img at 0x8000
    CARD_INSTALL_WRITE_ERROR,   // kernel.img is still the old one
};

typedef struct {
    uint32_t magic;             // CARD_STORE_MAGIC
    uint32_t state;             // CARD_STORE_*
    uint32_t created;           // 1: this start made the settings file
    uint32_t fat_result;        // FatFs's code for the last thing that failed
    uint32_t saves;             // times the queue went to the card whole
    uint32_t failures;          // writes refused, each after three tries
    uint32_t blocks_written;
    uint32_t save_max_us;       // from a save's first queued block to its last on the card
    uint32_t load_us;           // start-up: card, file system and file
    uint32_t install, install_size, install_received;
    uint32_t queued;            // blocks that wait for the card
    uint32_t step_max_us;       // the longest the main loop was held up for a block
    uint32_t mutes;             // times DSPi has muted its outputs since the start (main_z4.c counts them)
    sd_status_t sd;
} card_store_status_t;
#define CARD_STORE_MAGIC 0x44524143u    // "CARD"

// Fills the window from the card, making the file when there is none. Leaves the window alone without a card.
void card_store_init(uint8_t *window, uint32_t size);
bool card_store_room(uint32_t size);    // the queue can take changes to this many bytes, or there is no card
void card_store_changed(uint32_t offset, uint32_t size);    // these bytes of the window have new contents
bool card_store_sync(void);     // before a restart: waits until the card has everything. False if it refuses
uint32_t card_store_state(void);
void card_store_status(card_store_status_t *out);

// A new kernel.img, received into RAM and then put on the card by card_store_poll() in the main loop.
#define CARD_INSTALL_MAX (8u * 1024u * 1024u)
bool card_install_begin(uint32_t size, uint32_t crc);
uint8_t *card_install_buffer(uint32_t offset, uint32_t size);   // NULL outside the image
void card_install_received(uint32_t size);
bool card_install_commit(void);
void card_store_poll(void);     // every pass of the main loop
