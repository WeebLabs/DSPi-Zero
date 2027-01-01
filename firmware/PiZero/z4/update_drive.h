#pragma once

// The firmware update drive: what SYS.ENTER_BOOTLOADER restarts into, as an RP2350 does into its ROM's. The
// board shows up as a USB drive called DSPI-ZERO. A UF2 file copied onto it (tools/make_uf2.py) goes to the SD
// card as kernel.img, and the board restarts from it. Ejecting the drive, or a power cycle, leads back to DSPi.

#include <stdbool.h>

void update_drive_arm(void);        // the next start of this firmware is the drive. Call right before the reset
bool update_drive_armed(void);      // early in main(), once: was this start asked to be the drive?
void update_drive_run(const char *version) __attribute__((noreturn));   // with USB powered and the card read
