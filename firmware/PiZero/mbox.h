#pragma once

#include <stdbool.h>
#include <stdint.h>

// VideoCore property mailbox queries. Each is bounded to 100 ms and returns 0 if the
// firmware rejects the tag or the request times out.
uint32_t mbox_clock_rate(uint32_t clock_id);          // the rate the firmware has set
uint32_t mbox_clock_rate_measured(uint32_t clock_id); // the rate the firmware measures now
uint32_t mbox_board_revision(void);
uint32_t mbox_firmware_revision(void);
uint64_t mbox_board_serial(void);    // 0 if unavailable
uint32_t mbox_clock_rate_max(uint32_t clock_id);             // highest rate the firmware allows
uint32_t mbox_set_clock_rate(uint32_t clock_id, uint32_t hz);  // returns the rate actually set, 0 on failure
uint32_t mbox_voltage_uv(uint32_t voltage_id);  // microvolts; id 1 is the core. 0 if unavailable
uint32_t mbox_temperature_mc(void);             // SoC temperature in millidegrees C. 0 if unavailable
uint32_t mbox_clock_rate_min(uint32_t clock_id);             // lowest rate the firmware allows
uint32_t mbox_set_clock_state(uint32_t clock_id, uint32_t on); // returns the new state word, all ones on failure
uint32_t mbox_dma_channels(void);               // mask of DMA channels free for the ARM. 0 if unavailable
int mbox_arm_memory(uint32_t *base, uint32_t *size);
// Returns the firmware's reply state (bit 0 on, bit 1 device missing), or -1 on failure.
int mbox_set_power_state(uint32_t device_id, int on);
int mbox_get_power_state(uint32_t device_id);
// One query without waiting for it, which can take 0.3 ms: begin, then poll once per pass until it is not
// MBOX_BUSY. `value` is the answer's second word. Any call above waits for one that is under way.
typedef enum { MBOX_BUSY, MBOX_DONE, MBOX_FAILED } mbox_progress_t;
bool mbox_query_begin(uint32_t tag, uint32_t id);   // false if the mailbox cannot take it now
mbox_progress_t mbox_query_poll(uint32_t *value);
// After a failed call: {error kind (0 ok, 1 send timeout, 2 reply timeout, 3 firmware error,
// 4 tag not answered), response code word, tag status word, second value word}.
void mbox_last_result(uint32_t out[4]);
