# GPIO assignment on the Pi Zero 2 W: plan

DSPi lets the user move every function to the GPIO they choose. On the Pi, every function sits on a fixed pin today. DSPi stores the pins it is given, but the port ignores them. This plan makes DSPi's pin settings real on the Pi, within what the Pi's hardware allows.

## Where things stand

- **DSPi's pin code runs unchanged.** `vendor_commands.c` handles every pin request: output slots and PDM (0x7C), I2S BCK in both roles (0xC2), the clock-pin mode (0xFE), MCK (0xC6), ADAT out (0xCC), ADAT in (0x6A), the four S/PDIF inputs (0xE4, 0xE9) and the four I2S input pairs (0xF1). It also checks pins for the control surfaces, the UART and I2C control interfaces and the DAC hardware mute. All of them check pins with `is_valid_gpio_pin()` and `is_pin_in_use()`, which follow the RP2350's rules (GPIO 0 to 29, less 23 to 25).
- **The defaults are the RP2350's.** `config.h`, `audio_input.h` and `dac_hw_mute.h` define them without `#ifndef` guards, so S/PDIF out 1 defaults to GPIO 6, MCK to 13, BCK to 14, and so on. A preset saved on an RP2350 board carries those numbers too.
- **The port ignores them.**
  - The SMI composer puts slot n on SD n (GPIO 8 + n), BCK on GPIO 12, LRCLK on GPIO 13 and ADAT on GPIO 16, whatever `output_pins[]` says. `audio_spdif_change_pin()` and `audio_i2s_change_data_pin()` in `pico_shim.c` only record the pin.
  - MCK always uses GPCLK0 on GPIO 4.
  - The I2S input reads data on GPIO 22 to 25, and an external master's clocks on 26 and 27.
  - S/PDIF and ADAT input read GPIO 20.
- **The general GPIO calls do nothing.** `gpio_put()`, `gpio_get()`, `gpio_set_function()` and the pull calls in `pico_shim.c` only update tables in memory. The DAC hardware mute, the control surfaces and the UART and I2C control interfaces therefore never reach a real pin. The mute check in section 30 confirmed DSPi's mute state, not a pin level.

## What the Pi's hardware allows

| Function | Block | Possible pins on the header | Notes |
|---|---|---|---|
| Output slots 1 to 4 (S/PDIF or I2S data) | SMI data lines | GPIO 8 to 23 (SD0 to SD15) | The SMI runs 16 bits wide. Any slot can take any line. |
| I2S BCK and LRCLK out | SMI data lines | GPIO 8 to 23 | DSPi requires LRCLK = BCK + 1, which the SMI can meet anywhere in the range. |
| ADAT out | SMI data line | GPIO 8 to 23 | |
| MCK | GPCLK0 or 1 | GPIO 4, 5 | At boot GPCLK0 and GPCLK1 are stopped. GPCLK2 (GPIO 6) runs at 32.8 kHz from the crystal, the wireless chip's sleep clock, so it is left alone. GPIO 20 and 21 collide with the PCM block. |
| S/PDIF and ADAT in | PCM block's PCM_DIN | GPIO 20 only | The other PCM_DIN pins are not on the header. |
| I2S input data, BCK and LRCLK in | GPIO snapshot (GPLEV0) | Any header GPIOs, if all of them lie within 16 and the data lines within 8 | The decoder reads a 16-bit window of each snapshot and gathers the data lines from one byte of it. |
| DAC mute, control surfaces, general I/O | Plain GPIO | GPIO 2 to 27 | GPIO 0 and 1 are kept for a HAT's ID EEPROM. |
| PWM output slot | PWM block | GPIO 18 and 19, or 12 and 13 | One slot, left and right in either order. Dimmed pins on the block move to the timer meanwhile. |
| Dimmed LEDs and outputs | PWM block, or a timer | GPIO 2 to 27 | GPIO 18 or 12, and 19 or 13, get the block: 20.35 kHz in 2048 steps. Every other pin runs from the timer at 2.34 kHz in 4095 steps. |
| UART control | PL011 (UART0) | GPIO 14 and 15 | They are the only UART pins on the header. The boot log has them until the interface is switched on. |
| I2C displays | BSC1 | GPIO 2 and 3 | They have fixed 1.8 kΩ pull-ups on the board. The I2C control interface is left out for now (section 39 of `PiZero_Z0_bringup.md`). |

Every pin is 3.3 V only.

## The decision this plan needs first

DSPi's rules and defaults are compiled into DSPi's own files, and the preset-restore paths call them directly. The port can catch requests from DSPi Console before DSPi sees them, but it cannot catch a preset restore. There are two ways forward:

1. **Small hooks in DSPi (recommended).** These would go into DSPi upstream, and the port would then move its submodule to that commit:
   - `#ifndef` guards on the default pin macros, so the port can supply the Pi's defaults.
   - A platform hook behind `is_valid_gpio_pin()`, so the Pi can supply its own per-function rules.

   This is a few dozen lines, and the RP2350 build stays unchanged.
2. **No DSPi change.** The port would check every pin request itself, and after each preset load it would rewrite any invalid pin. This is more code in the port, it has gaps (a preset could install a pin the Pi cannot honour until the port catches it), and it duplicates DSPi's conflict rules.

**Decided: option 1, and the hooks are in place.** They are DSPi commit a10ca91 on `release/v1.1.6`, which the submodule now points at. DSPi's new `platform_pins.h` declares them, and every change to DSPi sits behind `DSPI_PLATFORM_PINS`, which only the port defines. The port supplies its defaults in `firmware/PiZero/platform_pins/dspi_platform_pins.h` and its rules in `z4/platform_pins_pi.c`. One rule had to be shared rather than per-pin: a platform build's ADAT input may take S/PDIF input 1's pin, because the Pi has one receiver input. The RP2040 and RP2350 builds were checked to be unchanged in four configurations (RP2040 and RP2350, each with and without `DSPI_LOOPBACK`):

- Every source file's preprocessed output, with whitespace normalised, is the same as before, apart from the build's own describe string.
- With that string held equal, `DSPi.bin` and `DSPi.uf2` are byte-identical, and so are the ELFs once debug info is stripped, as are their symbol tables.
- An RP build that defined `DSPI_PLATFORM_PINS` by mistake would stop with a missing `dspi_platform_pins.h`, rather than build differently.

A second, smaller question concerns DSPi Console. It decides which pins to offer from the platform ID, and the port reports itself as an RP2350. The Console needs either a Pi platform ID or, better, a request the device answers with its own list of pins for each function. That is a change to DSPi and to the Console.

## Progress

Phases 1 to 5 and the bench tool of phase 8 are written and pass their tests off the board. On the board (2026-11-14), `pin_assign_check.py` passed: output slot 1, BCK and LRCLK, ADAT and MCK each moved to their new pin and left the old one, and all nine invalid pins were refused. DSPi itself refuses a BCK move while an I2S output runs and an MCK move while MCK is on (`PIN_CONFIG_OUTPUT_ACTIVE`), as on the RP2350, so the tool moves those first. `smi_check.py`, `spdif_cs_check.py`, `mck_check.py`, `adat_check.py --watch 20` and `spdif_in_check.py --source --watch 20` passed on the default pins.

The composer's cost with the 1 kHz tone at 48 kHz, where about 92% of frames repeat and are not written:

| Layout | Cycles a frame |
|---|---|
| Default pins | 120, 122 |
| Slot 1 on GPIO 17 (a map) | 130, 133 |
| Default pins, ADAT | 172 |
| ADAT on GPIO 19 (a map) | 188 |

The map adds about 135 cycles to each frame that is written, more than the instruction count suggested. With every frame written, as with music, that is about 0.65% of the core at 48 kHz and 1.3% at 96 kHz. The default pins cost what they did before.

- **Phase 1.** The shim's GPIO calls drive a pin only while DSPi holds it as SIO and GPFSEL shows a plain input or output. A pin that the SMI, PCM block or a GPCLK holds is never touched, and GPIO 0 and 1 are never driven.
- **Phase 2.** The rules and defaults are the hooks above.
- **Phase 3.** The composer takes a pin map (`smi_pinmap_t` in `smi_frame.h`) when any output is off its native line. Each word's bits go through 16-entry tables before the stores. The native layout takes the old path, so today's pins cost only the map test, three instructions a written frame. `tests/smi_frame_test.c` checks the C and the assembly against a bit-by-bit move of the reference words, for random line sets with and without ADAT, under QEMU; two deliberately broken copies of the assembly fail it. The SMI holds exactly the pins in use (each slot's, BCK and LRCLK, and ADAT's while enabled) and returns any other to an input. Its cost on the board is below.
- **Phase 4.** MCK moves between GPCLK0 (GPIO 4) and GPCLK1 (GPIO 5) with DSPi's MCK pin.
- **Phase 5.** The I2S input reads DSPi's pair pins, DSPi's BCK pin and, with an external master, DSPi's slave BCK pin, in either clock-pin mode. The window starts at the lowest pin read. The decoder's per-line masks replace `data + k` at no cost, and `tests/i2s_rx_decode_test.c` covers lines in other orders and spread over 8 GPIOs. A set that does not fit falls back to the README's pins.
- **Phase 8.** `tools/pin_assign_check.py` moves output slot 1, BCK and LRCLK, ADAT and MCK to other pins and reads them with the toggle probe, and checks that pins the Pi cannot drive are refused. It plays a tone straight to the Pi and puts every setting back.

## Phases

1. **Real GPIO.** The shim's GPIO calls would drive the pins through GPFSEL, GPSET, GPCLR, GPLEV and the BCM2837's pull sequence (GPPUD, GPPUDCLK0). An ownership table would keep a general GPIO call from touching a pin that the SMI, PCM, GPCLK or the I2S snapshot owns. This unblocks the DAC hardware mute at once, and it gives the control surfaces the buttons and encoders they read. The control surfaces' other parts (IR, displays, the UART and I2C interfaces) are a separate plan.
2. **The Pi's pin rules and defaults.** This adds the table above as a per-function check, applied through the hooks of option 1 or the request filter of option 2. It also adds Pi defaults that match today's fixed pins, so nothing moves for an existing user. When a preset holds a pin the Pi cannot use, that function falls back to its default, as DSPi already does for an RP2040 preset with MCK on 13.
3. **Outputs on any SMI line.** The composer would take a bit position for each slot, for BCK, for LRCLK and for ADAT, in place of today's fixed bits. The SMI's GPFSEL claims would follow the assigned pins, and a released pin would go back to an input. DSPi already applies a slot pin change through a muted, synchronised pipeline reset (`process_pin_changes()`), so the move is live. The composer is hand-written NEON, so the per-pin bits have to cost nothing measurable. I'll measure that against today's composer before and after.
4. **MCK on GPIO 4, 5 or 6.** This picks GPCLK0, 1 or 2 by pin, after checking on the board that the VideoCore leaves GPCLK1 and GPCLK2 alone.
5. **I2S input on any pins within the window.** The decoder would take a bit position for each data line, in place of `data + k`, and the window would be placed from the assigned pins. A set of pins that doesn't fit in 16 consecutive GPIOs is refused. I'll measure the decode cost before and after, as for the composer.
6. **S/PDIF and ADAT input stay on GPIO 20.** Any other pin is refused, and so are S/PDIF inputs 2 to 4, since the Pi has one PCM_DIN. Reading S/PDIF from the GPIO snapshot instead would free the pin, but at 16.5 or 30.9 M snapshots a second it has far less margin than the PCM block's 125 MHz capture. That would be a later study, not part of this plan.
7. **DSPi Console.** This adds the platform ID or the pin-list request from the decision above, so that the Console offers only pins the Pi accepts. Until then the Console shows RP2350 pins, and the Pi refuses the ones it can't use with `PIN_CONFIG_INVALID_PIN`.
8. **Bench tool and docs.** `pin_assign_check.py` would move each function across its valid pins and check that the signal appears there and nowhere else. It would read the pins back with the I2S input's GPLEV0 snapshot, so no wiring is needed. It would also check that invalid pins and conflicts are refused, and that a pin change during playback restarts the outputs once and in phase. The README's pin table becomes the default map.

## What it depends on

Presets and pin assignments are kept on the SD card (section 34 of `PiZero_Z0_bringup.md`), so an assigned pin lasts over a power cycle.

## Risks

- **GPCLK1 and GPCLK2.** If the VideoCore uses them, MCK stays on GPIO 4.
- **Composer and decoder cost.** Both are tuned hand-written code. If per-pin bits cost too much, a fallback is to permute the bits once per SMI word with a lookup table, and measure that instead.
- **GPIO 2 and 3** have fixed pull-ups to 3.3 V, which suit I2C and buttons, but not a pin that must idle low.
