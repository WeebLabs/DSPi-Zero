#pragma once

#include "hardware/address_mapped.h"

// The RP2350's bus priority register, which main.c sets for its DMA. A RAM stand-in.
typedef struct {
    io_rw_32 priority;
} bus_ctrl_hw_t;

extern bus_ctrl_hw_t pico_shim_bus_ctrl_hw;
#define bus_ctrl_hw (&pico_shim_bus_ctrl_hw)

#define BUSCTRL_BUS_PRIORITY_DMA_R_BITS 0x00000100u
#define BUSCTRL_BUS_PRIORITY_DMA_W_BITS 0x00001000u
