# Bare-metal DSPi platform layer for the Raspberry Pi Zero (BCM2835) and Zero 2 W (BCM2837, 32-bit).
# Standalone build, not part of firmware/CMakeLists.txt. One build directory per board:
#   cmake -S firmware/PiZero -B firmware/PiZero/build -G Ninja && cmake --build firmware/PiZero/build
#   cmake -S firmware/PiZero -B firmware/PiZero/build-zero2 -G Ninja -DPIZERO_BOARD=zero2 && cmake --build ...
cmake_minimum_required(VERSION 3.13)

if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_LIST_DIR}/cmake/arm-none-eabi.cmake)
endif()

project(dspi_pizero C ASM)

# Optimisation is set per target below, so drop CMake's per-build-type -O flags.
set(CMAKE_C_FLAGS_RELEASE "")
set(CMAKE_ASM_FLAGS_RELEASE "")
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# Adafruit broadcom-peripherals, fetched by: python3 tools/get_deps.py broadcom_32bit (inside TinyUSB).
set(BCM_DIR ${CMAKE_CURRENT_LIST_DIR}/../../DSPi/firmware/pico-sdk/lib/tinyusb/hw/mcu/broadcom)
if(NOT EXISTS ${BCM_DIR}/broadcom/vcmailbox.c)
    message(FATAL_ERROR "broadcom-peripherals missing. Run: cd DSPi/firmware/pico-sdk/lib/tinyusb && python3 tools/get_deps.py broadcom_32bit")
endif()

set(PIZERO_BOARD zero CACHE STRING "Target board: zero (BCM2835) or zero2 (BCM2837, AArch32)")
set_property(CACHE PIZERO_BOARD PROPERTY STRINGS zero zero2)
if(PIZERO_BOARD STREQUAL "zero")
    set(CPU_FLAGS -mcpu=arm1176jzf-s -mfpu=vfp -mfloat-abi=hard -marm)
    set(BCM_VERSION 2835)
elseif(PIZERO_BOARD STREQUAL "zero2")
    set(CPU_FLAGS -mcpu=cortex-a53 -mfpu=neon-fp-armv8 -mfloat-abi=hard -marm)
    set(BCM_VERSION 2837)
else()
    message(FATAL_ERROR "PIZERO_BOARD must be zero or zero2, not ${PIZERO_BOARD}")
endif()
message(STATUS "PiZero board: ${PIZERO_BOARD} (BCM${BCM_VERSION})")

# With the MMU off every data access is strongly ordered, where unaligned accesses fault.
set(COMMON_FLAGS ${CPU_FLAGS} -ffreestanding -fno-common -ffunction-sections -fdata-sections -mno-unaligned-access)

# Built at -O0, the way TinyUSB's broadcom_32bit BSP builds and tests it. We use the GPIO helpers,
# the cache helpers TinyUSB's DWC2 glue links against, and the register headers. mbox.c replaces vcmailbox.c.
if(BCM_VERSION EQUAL 2835)
    set(BCM_CACHES ${BCM_DIR}/broadcom/caches.c)
else()
    set(BCM_CACHES ${CMAKE_CURRENT_LIST_DIR}/caches_v7.c)
endif()
add_library(bcm_peripherals STATIC
    ${BCM_DIR}/broadcom/gpio.c
    ${BCM_CACHES}
)
target_include_directories(bcm_peripherals PUBLIC ${BCM_DIR})
target_compile_definitions(bcm_peripherals PUBLIC BCM_VERSION=${BCM_VERSION})
target_compile_options(bcm_peripherals PRIVATE ${COMMON_FLAGS} -O0 -std=c17 -w)

set(PLATFORM_SRC startup.S board.c uart.c mbox.c bootcheck.c)

# Each milestone is its own image. <target>.img is the raw image the GPU firmware loads at 0x8000.
# The latest milestone (SDCARD_TARGET) is also staged as sdcard/kernel.img next to config.txt.
set(SDCARD_TARGET pizero_z2)
# An optional second argument names another linker script (the loader's); both INCLUDE pizero_sections.ld.
function(pizero_image target)
    set(ldscript pizero.ld)
    if(ARGC GREATER 1)
        set(ldscript ${ARGV1})
    endif()
    target_compile_options(${target} PRIVATE ${COMMON_FLAGS} -O2 -g -std=c17 -Wall -Wextra)
    target_include_directories(${target} PRIVATE ${CMAKE_CURRENT_LIST_DIR} ${CMAKE_CURRENT_LIST_DIR}/loader)
    target_link_libraries(${target} PRIVATE bcm_peripherals)
    target_link_options(${target} PRIVATE
        ${CPU_FLAGS}
        -nostartfiles
        --specs=nano.specs
        --specs=nosys.specs
        -L${CMAKE_CURRENT_LIST_DIR}
        -T${CMAKE_CURRENT_LIST_DIR}/${ldscript}
        -Wl,--gc-sections
        -Wl,--no-warn-rwx-segments
        -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${target}.map
    )
    set_target_properties(${target} PROPERTIES SUFFIX ".elf"
        LINK_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/${ldscript};${CMAKE_CURRENT_LIST_DIR}/pizero_sections.ld")
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${target}> ${CMAKE_CURRENT_BINARY_DIR}/${target}.img
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${target}>
        VERBATIM
    )
    if(target STREQUAL SDCARD_TARGET)
        add_custom_command(TARGET ${target} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_CURRENT_BINARY_DIR}/sdcard
            COMMAND ${CMAKE_COMMAND} -E copy ${CMAKE_CURRENT_BINARY_DIR}/${target}.img ${CMAKE_CURRENT_BINARY_DIR}/sdcard/kernel.img
            COMMAND ${CMAKE_COMMAND} -E copy ${CMAKE_CURRENT_LIST_DIR}/boot/config.txt ${CMAKE_CURRENT_BINARY_DIR}/sdcard/config.txt
            VERBATIM
        )
    endif()
endfunction()

# Z0: LED blink and UART heartbeat.
add_executable(pizero_z0 ${PLATFORM_SRC} main_z0.c)
pizero_image(pizero_z0)

# Z1: TinyUSB vendor echo on the DWC2 controller, polled from the main loop.
set(TUSB_DIR ${CMAKE_CURRENT_LIST_DIR}/../../DSPi/firmware/pico-sdk/lib/tinyusb/src)
add_library(tinyusb_z1 STATIC
    ${TUSB_DIR}/tusb.c
    ${TUSB_DIR}/common/tusb_fifo.c
    ${TUSB_DIR}/device/usbd.c
    ${TUSB_DIR}/device/usbd_control.c
    ${TUSB_DIR}/class/vendor/vendor_device.c
    ${TUSB_DIR}/portable/synopsys/dwc2/dcd_dwc2.c
    ${TUSB_DIR}/portable/synopsys/dwc2/dwc2_common.c
)
target_include_directories(tinyusb_z1 PUBLIC ${TUSB_DIR} ${CMAKE_CURRENT_LIST_DIR}/z1)
target_link_libraries(tinyusb_z1 PUBLIC bcm_peripherals)
target_compile_options(tinyusb_z1 PRIVATE ${COMMON_FLAGS} -O2 -g -std=c17 -Wall)

add_executable(pizero_z1 ${PLATFORM_SRC} z1/main_z1.c z1/usb_descriptors.c)
target_link_libraries(pizero_z1 PRIVATE tinyusb_z1)
pizero_image(pizero_z1)

# Z2: DSPi's own UAC1 descriptors (firmware/DSPi/usb_descriptors.c, stereo alts only, product string renamed)
# with a cut-down copy of its class driver. z2/shim stands in for the one Pico SDK header it includes.
set(DSPI_DIR ${CMAKE_CURRENT_LIST_DIR}/../../DSPi/firmware/DSPi)   # the DSPi submodule
add_library(tinyusb_z2 STATIC
    ${TUSB_DIR}/tusb.c
    ${TUSB_DIR}/common/tusb_fifo.c
    ${TUSB_DIR}/device/usbd.c
    ${TUSB_DIR}/device/usbd_control.c
    ${TUSB_DIR}/portable/synopsys/dwc2/dcd_dwc2.c
    ${TUSB_DIR}/portable/synopsys/dwc2/dwc2_common.c
)
target_include_directories(tinyusb_z2 PUBLIC ${TUSB_DIR} ${CMAKE_CURRENT_LIST_DIR}/z2)
target_link_libraries(tinyusb_z2 PUBLIC bcm_peripherals)
target_compile_options(tinyusb_z2 PRIVATE ${COMMON_FLAGS} -O2 -g -std=c17 -Wall)

# The product string becomes "Weeb Labs DSPi Zero". The copy is regenerated whenever the DSPi file changes,
# and configuring fails if the string it replaces is no longer there.
set(DSPI_PRODUCT_FROM "\"Weeb Labs DSPi\",")
set(DSPI_PRODUCT_TO "\"Weeb Labs DSPi Zero\",")
file(READ ${DSPI_DIR}/usb_descriptors.c DSPI_DESC_SRC)
string(FIND "${DSPI_DESC_SRC}" "${DSPI_PRODUCT_FROM}" DSPI_PRODUCT_POS)
if(DSPI_PRODUCT_POS EQUAL -1)
    message(FATAL_ERROR "DSPi product string not found in ${DSPI_DIR}/usb_descriptors.c")
endif()
string(REPLACE "${DSPI_PRODUCT_FROM}" "${DSPI_PRODUCT_TO}" DSPI_DESC_SRC "${DSPI_DESC_SRC}")
file(CONFIGURE OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/z2/usb_descriptors_zero.c CONTENT "${DSPI_DESC_SRC}" @ONLY)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${DSPI_DIR}/usb_descriptors.c)

add_library(dspi_descriptors_z2 STATIC ${CMAKE_CURRENT_BINARY_DIR}/z2/usb_descriptors_zero.c)
target_include_directories(dspi_descriptors_z2 BEFORE PRIVATE ${CMAKE_CURRENT_LIST_DIR}/z2 ${CMAKE_CURRENT_LIST_DIR}/z2/shim)
target_include_directories(dspi_descriptors_z2 PRIVATE ${DSPI_DIR})
target_link_libraries(dspi_descriptors_z2 PUBLIC tinyusb_z2)
target_compile_options(dspi_descriptors_z2 PRIVATE ${COMMON_FLAGS} -O2 -g -std=c17 -Wall)

add_executable(pizero_z2 ${PLATFORM_SRC} z2/main_z2.c z2/uac1_z2.c)
# z2 first, so its tusb_config.h wins over DSPi's Pico one.
target_include_directories(pizero_z2 PRIVATE ${CMAKE_CURRENT_LIST_DIR}/z2 ${DSPI_DIR})
target_link_libraries(pizero_z2 PRIVATE dspi_descriptors_z2 tinyusb_z2)
pizero_image(pizero_z2)

# USB loader: the SD card's kernel.img once it is set up (sdcard-loader/), loaded at 32 MB. It receives
# any image above over USB into 0x8000 and starts it (tools/pizero_load.py).
add_library(tinyusb_loader STATIC
    ${TUSB_DIR}/tusb.c
    ${TUSB_DIR}/common/tusb_fifo.c
    ${TUSB_DIR}/device/usbd.c
    ${TUSB_DIR}/device/usbd_control.c
    ${TUSB_DIR}/class/vendor/vendor_device.c
    ${TUSB_DIR}/portable/synopsys/dwc2/dcd_dwc2.c
    ${TUSB_DIR}/portable/synopsys/dwc2/dwc2_common.c
)
target_include_directories(tinyusb_loader PUBLIC ${TUSB_DIR} ${CMAKE_CURRENT_LIST_DIR}/loader)
target_link_libraries(tinyusb_loader PUBLIC bcm_peripherals)
target_compile_options(tinyusb_loader PRIVATE ${COMMON_FLAGS} -O2 -g -std=c17 -Wall)

add_executable(pizero_loader ${PLATFORM_SRC} loader/main_loader.c loader/usb_descriptors.c)
target_link_libraries(pizero_loader PRIVATE tinyusb_loader)
pizero_image(pizero_loader pizero_loader.ld)
add_custom_command(TARGET pizero_loader POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_CURRENT_BINARY_DIR}/sdcard-loader
    COMMAND ${CMAKE_COMMAND} -E copy ${CMAKE_CURRENT_BINARY_DIR}/pizero_loader.img ${CMAKE_CURRENT_BINARY_DIR}/sdcard-loader/kernel.img
    COMMAND ${CMAKE_COMMAND} -E copy ${CMAKE_CURRENT_LIST_DIR}/boot/config_loader.txt ${CMAKE_CURRENT_BINARY_DIR}/sdcard-loader/config.txt
    VERBATIM
)

# UAC2 at High Speed: TinyUSB's audio class, interrupt-driven, on the patched DWC2 driver in tusb_dwc2/.
# Loaded over USB with tools/pizero_load.py (not staged on the SD card).
set(DWC2_DIR ${TUSB_DIR}/portable/synopsys/dwc2)
add_library(tinyusb_uac2 STATIC
    ${TUSB_DIR}/tusb.c
    ${TUSB_DIR}/common/tusb_fifo.c
    ${TUSB_DIR}/device/usbd.c
    ${TUSB_DIR}/device/usbd_control.c
    ${TUSB_DIR}/class/audio/audio_device.c
    ${CMAKE_CURRENT_LIST_DIR}/tusb_dwc2/dcd_dwc2.c
    ${DWC2_DIR}/dwc2_common.c
)
target_include_directories(tinyusb_uac2 PUBLIC ${CMAKE_CURRENT_LIST_DIR}/uac2 ${TUSB_DIR} ${DWC2_DIR})
target_link_libraries(tinyusb_uac2 PUBLIC bcm_peripherals)
target_compile_options(tinyusb_uac2 PRIVATE ${COMMON_FLAGS} -O2 -g -std=c17 -Wall)

add_executable(pizero_uac2 ${PLATFORM_SRC} irq.c uac2/main_uac2.c uac2/usb_descriptors.c)
# uac2 first, so its tusb_config.h wins over the loader's (pizero_image adds loader/ for loader_proto.h).
target_include_directories(pizero_uac2 BEFORE PRIVATE ${CMAKE_CURRENT_LIST_DIR}/uac2)
target_link_libraries(pizero_uac2 PRIVATE tinyusb_uac2)
pizero_image(pizero_uac2)

# Z4: DSPi's RP2350 float pipeline on the UAC2 front end. DSPi's sources are compiled unchanged, as
# RP2350 (PICO_RP2350=1), against stand-in Pico SDK headers in pico_shim/. Received audio is decoded
# into the pipeline every millisecond, DSPi's own main loop runs it (z4/dspi_main.c), and the outputs
# leave on the SMI. Loaded over USB (not staged on the SD card). Zero 2 W only, see below.
if(PIZERO_BOARD STREQUAL "zero2")
    set(PICO_EXTRAS_DIR ${CMAKE_CURRENT_LIST_DIR}/../../DSPi/firmware/pico-extras/src/rp2_common)
    set(Z4_DSPI_FILES
        audio_pipeline.c
        usb_audio.c
        dsp_pipeline.c
        crossover.c
        loudness.c
        crossfeed.c
        leveller.c
        psybass.c
        subharm.c
        tube.c
        limiter.c
        upmix.c
        siggen.c
        rta.c
        rta_fft.c
        rta_bass.c
        output_latency.c
        core1_worker.c
        audio_input.c
        spdif_input.c
        i2s_input.c
        adat_input.c
        input_servo.c
        notify.c
        bg_job.c
        bulk_params.c
        flash_write.c
        flash_records.c
        preset_store.c
        preset_import.c
        settings_import.c
        settings_log.c
        settings_records.c
        sound_records.c
        wiring_record.c
        save_policy.c
        restart.c
        channel_links.c
        channel_links_apply.c
        spatial.c
        tone.c
        matrix_mix.c
        dsp_pair_runs.c
        pwm_slot_check.c
        status_led.c
        cs_automation.c
        ac3_config.c
        codec_stream.c
        ac3/parse.c
        ac3/bitstream.c
        ac3/bit_allocate.c
        ac3/downmix.c
        ac3/imdct.c
        ac3/crc.c
        ac3/ac3_decoder.c
        dts/parse.c
        dts/bitstream.c
        dts/qmf.c
        dts/dts_decoder.c
        vendor/vc_core.c
        vendor/vc_usb.c
        vendor/vc_bulk.c
        vendor/vc_pins.c
        vendor/vc_page_sys.c
        vendor/vc_page_store.c
        vendor/vc_page_input.c
        vendor/vc_page_output.c
        vendor/vc_page_route.c
        vendor/vc_page_filter.c
        vendor/vc_page_dyn.c
        vendor/vc_page_fx.c
        vendor/vc_page_meas.c
        vendor/vc_page_cs.c
        vendor/vc_page_xport.c
        vendor/vc_page_clock.c
        vendor/vc_page_link.c
        vendor/vc_page_diag.c
        usb_feedback_controller.c
        input_source_names.c
        lg_sound_sync.c
        dac_hw_mute.c
        uart_control.c
        i2c_control.c
        control_surfaces.c
        control_surfaces_display.c
        control_surfaces_ir.c
        control_surfaces_nouns.c
        usb_descriptors.c
    )
    list(TRANSFORM Z4_DSPI_FILES PREPEND ${DSPI_DIR}/ OUTPUT_VARIABLE Z4_DSPI_SRC)

    # main.c comes in through z4/dspi_main.c, which redirects the calls that differ here.
    add_library(dspi_z4 STATIC ${Z4_DSPI_SRC} z4/dspi_main.c)
    # build_info.h (SYS.BUILD_INFO), stamped by DSPi's own script on every build, as DSPi does.
    set(Z4_GENERATED_DIR ${CMAKE_CURRENT_BINARY_DIR}/z4_generated)
    add_custom_target(dspi_z4_build_info
        COMMAND ${CMAKE_COMMAND} -DREPO_DIR=${DSPI_DIR} -DOUT_FILE=${Z4_GENERATED_DIR}/build_info.h
            -P ${DSPI_DIR}/../../scripts/gen_build_info.cmake
        BYPRODUCTS ${Z4_GENERATED_DIR}/build_info.h
        VERBATIM)
    add_dependencies(dspi_z4 dspi_z4_build_info)
    target_include_directories(dspi_z4 PRIVATE ${Z4_GENERATED_DIR})
    # i2s_input.c and adat_input.c include their PIO programs as pioasm builds them, from DSPi's own
    # pico-sdk. Only the program sizes and entry points matter: i2s_input_pi.c and adat_input_pi.c receive
    # in their place.
    include(ExternalProject)
    ExternalProject_Add(z4_pioasm
        SOURCE_DIR ${DSPI_DIR}/../pico-sdk/tools/pioasm
        BINARY_DIR ${CMAKE_CURRENT_BINARY_DIR}/z4_pioasm
        CMAKE_ARGS -DCMAKE_BUILD_TYPE=Release "-DPIOASM_VERSION_STRING=2.1.1"
        BUILD_BYPRODUCTS ${CMAKE_CURRENT_BINARY_DIR}/z4_pioasm/pioasm
        INSTALL_COMMAND "")
    add_custom_command(OUTPUT ${Z4_GENERATED_DIR}/i2s_input.pio.h
        COMMAND ${CMAKE_CURRENT_BINARY_DIR}/z4_pioasm/pioasm -o c-sdk ${DSPI_DIR}/i2s_input.pio
            ${Z4_GENERATED_DIR}/i2s_input.pio.h
        DEPENDS z4_pioasm ${DSPI_DIR}/i2s_input.pio
        VERBATIM)
    add_custom_command(OUTPUT ${Z4_GENERATED_DIR}/adat_input.pio.h
        COMMAND ${CMAKE_CURRENT_BINARY_DIR}/z4_pioasm/pioasm -o c-sdk ${DSPI_DIR}/adat_input.pio
            ${Z4_GENERATED_DIR}/adat_input.pio.h
        DEPENDS z4_pioasm ${DSPI_DIR}/adat_input.pio
        VERBATIM)
    add_custom_target(z4_pio_headers DEPENDS ${Z4_GENERATED_DIR}/i2s_input.pio.h ${Z4_GENERATED_DIR}/adat_input.pio.h)
    add_dependencies(dspi_z4 z4_pio_headers)
    # DSPi's RP2350 receiver block and its DMA interrupt, as its own CMakeLists.txt sets them.
    set_property(SOURCE ${DSPI_DIR}/i2s_input.c APPEND PROPERTY COMPILE_DEFINITIONS
        PICO_SPDIF_RX_PIO=2 PICO_SPDIF_RX_DMA_IRQ=1)
    # adat_input.c reads its ring's write address through dma_hw, which adat_input_pi.c keeps current.
    set_property(SOURCE ${DSPI_DIR}/adat_input.c APPEND PROPERTY COMPILE_DEFINITIONS
        "dma_hw=(adat_input_pi_dma_hw())")
    # uac2 first for its tusb_config.h, then the shim, then DSPi and the real pico-extras output headers.
    target_include_directories(dspi_z4 BEFORE PUBLIC ${CMAKE_CURRENT_LIST_DIR}/uac2 ${CMAKE_CURRENT_LIST_DIR}/pico_shim)
    target_include_directories(dspi_z4 PUBLIC
        ${DSPI_DIR}
        ${PICO_EXTRAS_DIR}/pico_audio_spdif_multi/include
        ${PICO_EXTRAS_DIR}/pico_audio_i2s_multi/include
        ${PICO_EXTRAS_DIR}/pico_audio_pwm_multi/include
        ${DSPI_DIR}/vendor
        ${PICO_EXTRAS_DIR}/pico_spdif_rx
    )
    # This also makes vendor requests report WIRE_PLATFORM_RP2350 (1), so an unpatched DSPi Console
    # connects. Temporary, until the Zero gets its own platform ID.
    target_compile_definitions(dspi_z4 PUBLIC PICO_RP2350=1)
    # DSPi's pin hooks (DSPi's platform_pins.h): the Pi's default pins, and z4/platform_pins_pi.c's rules.
    target_compile_definitions(dspi_z4 PUBLIC DSPI_PLATFORM_PINS=1)
    # DSPi's flash_write.h: saves go to RAM and then to the SD card in the background, with the audio on.
    target_compile_definitions(dspi_z4 PUBLIC DSPI_PLATFORM_LIVE_FLASH=1)
    target_include_directories(dspi_z4 PUBLIC ${CMAKE_CURRENT_LIST_DIR}/platform_pins)
    target_link_libraries(dspi_z4 PUBLIC tinyusb_uac2)
    # DSPi builds hosted (so fabsf, fminf and the like are builtins), with -fcommon and gnu C. Its
    # warnings are silenced since its sources cannot change here.
    target_compile_options(dspi_z4 PRIVATE ${COMMON_FLAGS} -fhosted -O2 -g -std=gnu17 -fcommon -w)
    target_link_libraries(dspi_z4 PUBLIC m)
    # Per-file optimisation as in firmware/DSPi/CMakeLists.txt.
    foreach(f usb_audio.c audio_pipeline.c crossfeed.c spatial.c leveller.c crossover.c
              spdif_input.c i2s_input.c input_servo.c lg_sound_sync.c dac_hw_mute.c siggen.c upmix.c
              adat_input.c loopback.c settings_log.c)
        set_property(SOURCE ${DSPI_DIR}/${f} APPEND PROPERTY COMPILE_OPTIONS -O3)
    endforeach()
    # audio_pipeline.c's loops are one VFP chain a sample, and the in-order A53 waits out each chain.
    # Unrolled, GCC overlaps several samples' chains. The arithmetic is the same (bring-up section 29).
    set_property(SOURCE ${DSPI_DIR}/audio_pipeline.c APPEND PROPERTY COMPILE_OPTIONS -funroll-loops)
    foreach(f dsp_pipeline.c dsp_pair_runs.c subharm.c tube.c rta_bass.c rta_fft.c matrix_mix.c loudness.c psybass.c)
        set_property(SOURCE ${DSPI_DIR}/${f} APPEND PROPERTY COMPILE_OPTIONS -O3 -ffp-contract=off)
    endforeach()
    # The AC-3 and DTS decoders and the stream layer they share, as DSPi builds them.
    foreach(f ${Z4_DSPI_FILES})
        if(f MATCHES "^(ac3|dts)/|^codec_stream.c$")
            set_property(SOURCE ${DSPI_DIR}/${f} APPEND PROPERTY COMPILE_OPTIONS -O2 -ffp-contract=off)
        endif()
    endforeach()
    # usb_audio.c holds the pipeline's globals and usb_sound_card_init(), and also DSPi's UAC1 class
    # driver. Its driver hook is renamed so the image keeps its own vendor driver, its tud_init()
    # becomes a no-op because main_z4.c brings USB up itself. main_z4.c also answers for the
    # received audio and the notifications, from UAC2, and for Core 1, which does not exist here.
    set_property(SOURCE ${DSPI_DIR}/usb_audio.c APPEND PROPERTY COMPILE_DEFINITIONS
        usbd_app_driver_get_cb=dspi_uac1_driver_get_cb
        tud_rhport_init=dspi_z4_tud_rhport_init
        usb_audio_stream_active=dspi_uac1_stream_active
        usb_audio_drain_ring=dspi_uac1_drain_ring
        usb_audio_flush_ring=dspi_uac1_flush_ring
        usb_audio_get_selected_rate=dspi_uac1_selected_rate
        usb_notify_tick=dspi_uac1_notify_tick
        derive_core1_mode=dspi_derive_core1_mode
    )
    # status_led.c blinks a Pico's GPIO 25. main_z4.c puts it on the Pi's LED.
    set_property(SOURCE ${DSPI_DIR}/status_led.c APPEND PROPERTY COMPILE_DEFINITIONS gpio_put=z4_status_led_put)

    # vc_usb.c answers every vendor request on EP0. Its entry point is renamed so main_z4.c's
    # callback can serve the bench requests (0x4F, 0x40) first and pass everything else on.
    set_property(SOURCE ${DSPI_DIR}/vendor/vc_usb.c APPEND PROPERTY COMPILE_DEFINITIONS
        tud_vendor_control_xfer_cb=dspi_vendor_control_xfer_cb
    )

    # usb_descriptors.c is linked only for its serial string buffer and MS OS 2.0 descriptor set, which
    # the vendor commands return. The image enumerates with uac2's descriptors, so DSPi's callbacks are
    # renamed out of the way and dropped by the linker.
    set_property(SOURCE ${DSPI_DIR}/usb_descriptors.c APPEND PROPERTY COMPILE_DEFINITIONS
        tud_descriptor_bos_cb=dspi_tud_descriptor_bos_cb
        tud_descriptor_device_cb=dspi_tud_descriptor_device_cb
        tud_descriptor_configuration_cb=dspi_tud_descriptor_configuration_cb
        tud_descriptor_string_cb=dspi_tud_descriptor_string_cb
    )

    # FatFs from TinyUSB, copied next to our ffconf.h: ff.h would otherwise take the one beside it.
    set(FATFS_BUILD_DIR ${CMAKE_CURRENT_BINARY_DIR}/fatfs)
    foreach(f ff.c ff.h ffunicode.c diskio.h)
        configure_file(${TUSB_DIR}/../lib/fatfs/source/${f} ${FATFS_BUILD_DIR}/${f} COPYONLY)
    endforeach()
    configure_file(${CMAKE_CURRENT_LIST_DIR}/fatfs_conf/ffconf.h ${FATFS_BUILD_DIR}/ffconf.h COPYONLY)
    set(FATFS_SRC ${FATFS_BUILD_DIR}/ff.c ${FATFS_BUILD_DIR}/ffunicode.c)

    set(Z4_SRC ${PLATFORM_SRC} irq.c mem_ops.c pcm_out.c pcm_rx.c i2s_rx_decode.c i2s_rx_decode_a32.S z4/i2s_input_pi.c pll_out.c smi_out.c z4/main_z4.c z4/clk_dump.c z4/z4_prof.c z4/platform_pins_pi.c z4/dspi_standins.c z4/pcm_capture_pi.c z4/spdif_rx_pi.c z4/adat_input_pi.c adat_decode.c adat_decode_a32.S z4/adat_output_pi.c z4/soft_vcxo_pi.c z4/cpu_meter.c z4/card_store.c z4/crc32_pi.c z4/i2c_pi.c z4/uart_ctrl_pi.c z4/pwm_pi.c z4/pwm_fiq_a32.S z4/pwm_audio_pi.c z4/pwm_audio_mod.c z4/uf2_drive.c z4/update_drive.c ${TUSB_DIR}/class/msc/msc_device.c sdcard.c ${FATFS_SRC} spdif_decode.c spdif_decode_a32.S smi_frame_a32.S pico_shim/pico_shim.c uac2/usb_descriptors.c)
    set_property(SOURCE mem_ops.c APPEND PROPERTY COMPILE_OPTIONS -fno-builtin -fno-tree-loop-distribute-patterns)
    set_property(SOURCE i2s_rx_decode.c APPEND PROPERTY COMPILE_DEFINITIONS I2S_RX_A32)   # the assembly scan and frame builder
    set_property(SOURCE adat_decode.c APPEND PROPERTY COMPILE_DEFINITIONS ADAT_DECODE_A32)   # the assembly group reader
    # TinyUSB's mass-storage class for the update drive only, so the audio images' TinyUSB stays as it is.
    set_property(SOURCE ${TUSB_DIR}/class/msc/msc_device.c z4/update_drive.c APPEND PROPERTY COMPILE_DEFINITIONS
        CFG_TUD_MSC=1 CFG_TUD_MSC_EP_BUFSIZE=4096)
    function(z4_image target)
        target_include_directories(${target} BEFORE PRIVATE ${CMAKE_CURRENT_LIST_DIR}/uac2 ${CMAKE_CURRENT_LIST_DIR}/pico_shim ${FATFS_BUILD_DIR})
        target_link_libraries(${target} PRIVATE dspi_z4 tinyusb_uac2)
        target_link_options(${target} PRIVATE -Wl,--wrap=dcd_event_handler)    # USB event accounting, main_z4.c
        target_link_options(${target} PRIVATE -Wl,--wrap=settings_log_service)    # gets a loop pass of its own, main_z4.c
        pizero_image(${target})
    endfunction()
    add_executable(pizero_z4 ${Z4_SRC})
    z4_image(pizero_z4)
    # The same as a file for the update drive.
    find_package(Python3 COMPONENTS Interpreter REQUIRED)
    add_custom_command(TARGET pizero_z4 POST_BUILD
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/tools/make_uf2.py
            ${CMAKE_CURRENT_BINARY_DIR}/pizero_z4.img ${CMAKE_CURRENT_BINARY_DIR}/pizero_z4.uf2
        VERBATIM)

    # The same image with a test inside that drives it under QEMU: tests/run_qemu_boot.sh.
    option(PIZERO_QEMU_TEST "Build pizero_z4_qemu, the image with tests/qemu_boot_test.c inside" OFF)
    if(PIZERO_QEMU_TEST)
        add_executable(pizero_z4_qemu ${Z4_SRC} tests/qemu_boot_test.c)
        z4_image(pizero_z4_qemu)
        foreach(f shim_smi_start tusb_rhport_init pcm_capture_start i2s_input_pi_enable uart_poll
                  tud_audio_n_available tud_audio_n_read sd_write_begin pwm_audio_start board_reboot
                  tud_connect tud_disconnect)
            target_link_options(pizero_z4_qemu PRIVATE -Wl,--wrap=${f})
        endforeach()
    endif()
else()
    # ARM1176 cannot assemble usb_audio.c's RP2350 24-bit unpack (inline sbfx/bfi need ARMv6T2).
    message(STATUS "pizero_z4 is built for PIZERO_BOARD=zero2 only")
endif()
