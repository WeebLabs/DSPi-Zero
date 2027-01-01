#pragma once

#include "pico.h"

// RAM-backed stand-in for the Pico 2's 4 MB QSPI flash. Only its top is backed (pico/platform.h).
// Erase sets bytes to 0xFF and program only clears bits, as NOR flash does. z4/card_store.c keeps it on the SD card.
#define FLASH_PAGE_SIZE   256u
#define FLASH_SECTOR_SIZE 4096u
#define FLASH_BLOCK_SIZE  65536u

// Offsets outside the backed window panic.
void flash_range_erase(uint32_t flash_offs, size_t count);
void flash_range_program(uint32_t flash_offs, const uint8_t *data, size_t count);
void pico_shim_flash_init(void);    // fills the window from the SD card, or blank without one
