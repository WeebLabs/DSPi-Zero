#pragma once

// DSPi globals that its own headers do not declare.

#include <stdint.h>

#include "usb_feedback_controller.h"

// Defined in usb_audio.c, declared only locally by its users in DSPi.
extern volatile uint64_t total_samples_produced;
extern volatile uint64_t start_time_us;

extern usb_feedback_ctrl_t fb_ctrl;    // main.c

// DSPi's usb_descriptors.c, whose header cannot sit beside uac2's usb_descriptors.h.
extern char usb_descriptor_str_serial[17];
