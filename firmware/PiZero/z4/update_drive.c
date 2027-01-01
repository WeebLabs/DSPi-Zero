#include "update_drive.h"

#include <stdio.h>
#include <string.h>

#include "tusb.h"
#include "class/msc/msc_device.h"
#include "device/usbd_pvt.h"

#include "board.h"
#include "irq.h"
#include "uart.h"
#include "broadcom/caches.h"
#include "loader_proto.h"
#include "card_store.h"
#include "uf2_drive.h"
#include "usb_descriptors.h"
#include "z4.h"

// Free RAM above the kernel that waits for the card (card_store.c), and below everything the VideoCore holds.
static uint8_t *const disk = (uint8_t *)0x04000000u;
static uf2_t uf2 = {.image = (uint8_t *)0x06000000u};
static volatile uint32_t last_us;           // of the host's last read or write
static volatile bool ejected;

void update_drive_arm(void) {
    volatile uint32_t *m = (volatile uint32_t *)UPDATE_DRIVE_ADDR;
    m[0] = UPDATE_DRIVE_MAGIC;
    m[1] = ~UPDATE_DRIVE_MAGIC;
    data_clean((void *)m, 8);
    __asm__ volatile("dsb" ::: "memory");
}

bool update_drive_armed(void) {
    volatile uint32_t *m = (volatile uint32_t *)UPDATE_DRIVE_ADDR;
    bool armed = m[0] == UPDATE_DRIVE_MAGIC && m[1] == ~UPDATE_DRIVE_MAGIC;
    m[0] = m[1] = 0;
    data_clean((void *)m, 8);
    return armed;
}

// ---------------------------------------------------------------------------------------------------
// USB: one mass-storage interface

#define EP_OUT  0x01
#define EP_IN   0x81

static const tusb_desc_device_t device_desc = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = USB_VENDOR_ID,
    .idProduct = UPDATE_DRIVE_PRODUCT_ID,
    .bcdDevice = USB_BCD_DEVICE,
    .iManufacturer = 1,
    .iProduct = 2,
    .iSerialNumber = 3,
    .bNumConfigurations = 1,
};

static const uint8_t config_desc[] = {
    TUD_CONFIG_DESCRIPTOR(1, 1, 0, TUD_CONFIG_DESC_LEN + TUD_MSC_DESC_LEN, 0x80, 100),
    TUD_MSC_DESCRIPTOR(0, 0, EP_OUT, EP_IN, 512),
};

// TinyUSB's own class driver, which main_z4.c's driver table gives out in place of DSPi's vendor interface.
const usbd_class_driver_t update_drive_class = {
    .name = "MSC",
    .init = mscd_init,
    .deinit = mscd_deinit,
    .reset = mscd_reset,
    .open = mscd_open,
    .control_xfer_cb = mscd_control_xfer_cb,
    .xfer_cb = mscd_xfer_cb,
    .sof = NULL,
};

void tud_msc_inquiry_cb(uint8_t lun, uint8_t vendor[8], uint8_t product[16], uint8_t rev[4]) {
    (void)lun;
    memcpy(vendor, "DSPi    ", 8);
    memcpy(product, "Zero update     ", 16);
    memcpy(rev, "1.0 ", 4);
}

bool tud_msc_test_unit_ready_cb(uint8_t lun) {
    if (ejected) {
        tud_msc_set_sense(lun, SCSI_SENSE_NOT_READY, 0x3A, 0x00);       // no medium
    }
    return !ejected;
}

void tud_msc_capacity_cb(uint8_t lun, uint32_t *count, uint16_t *size) {
    (void)lun;
    *count = UF2_DISK_SECTORS;
    *size = 512;
}

bool tud_msc_start_stop_cb(uint8_t lun, uint8_t power, bool start, bool load_eject) {
    (void)lun, (void)power;
    if (load_eject && !start) {
        last_us = board_micros();
        ejected = true;
    }
    return true;
}

// The part of a transfer that lies on the disk. TinyUSB has checked neither.
static uint8_t *part(uint32_t lba, uint32_t offset, uint32_t size) {
    uint64_t from = (uint64_t)lba * 512u + offset;
    last_us = board_micros();
    return from + size <= (uint64_t)UF2_DISK_SECTORS * 512u ? disk + from : NULL;
}

int32_t tud_msc_read10_cb(uint8_t lun, uint32_t lba, uint32_t offset, void *buf, uint32_t size) {
    (void)lun;
    const uint8_t *from = part(lba, offset, size);
    if (!from) {
        return -1;
    }
    memcpy(buf, from, size);
    return (int32_t)size;
}

// TinyUSB hands over its whole buffer at a time, which is a multiple of a sector.
int32_t tud_msc_write10_cb(uint8_t lun, uint32_t lba, uint32_t offset, uint8_t *buf, uint32_t size) {
    (void)lun;
    uint8_t *to = part(lba, offset, size);
    if (!to) {
        return -1;
    }
    memcpy(to, buf, size);
    for (uint32_t i = 0; i + 512u <= size; i += 512u) {
        uf2_sector(&uf2, to + i);
    }
    return (int32_t)size;
}

int32_t tud_msc_scsi_cb(uint8_t lun, const uint8_t cmd[16], void *buf, uint16_t size) {
    (void)cmd, (void)buf, (void)size;
    tud_msc_set_sense(lun, SCSI_SENSE_ILLEGAL_REQUEST, 0x20, 0x00);     // no such command
    return -1;
}

static void usb_irq(void) {
    tud_int_handler(0);
}

static void usb_for(uint32_t us) {
    for (uint32_t t0 = board_micros(); board_micros() - t0 < us;) {
        tud_task();
    }
}

// ---------------------------------------------------------------------------------------------------

// Puts the image on the card. Returns NULL, or why it is not there.
static const char *install(void) {
    if (!card_install_begin(uf2.size, uf2.crc)) {
        return "The file does not hold a DSPi image.";
    }
    memcpy(card_install_buffer(0, uf2.size), uf2.image, uf2.size);
    card_install_received(uf2.size);
    card_install_commit();
    card_store_status_t st;
    do {
        card_store_poll();
        card_store_status(&st);
    } while (st.install == CARD_INSTALL_BUSY);
    switch (st.install) {
    case CARD_INSTALL_DONE:
        return NULL;
    case CARD_INSTALL_BAD_IMAGE:
        return "The file is damaged, or does not hold a DSPi image.";
    case CARD_INSTALL_BAD_CARD:
        return "The SD card cannot be used, or its config.txt does not start kernel.img.";
    default:
        return "The SD card did not take the file. The firmware on it has not changed.";
    }
}

void update_drive_run(const char *version) {
    static char info[512], failed[256];
    snprintf(info, sizeof(info),
             "UF2 Bootloader v1.0\r\nModel: DSPi on Raspberry Pi Zero 2 W\r\nBoard-ID: DSPi-Zero2W\r\n"
             "Firmware: %s\r\n\r\n"
             "To update DSPi, copy the DSPi-Zero2W UF2 file onto this drive. It goes to the SD card as kernel.img,\r\n"
             "the one before it stays as kernel.old, and the board restarts.\r\n"
             "Eject this drive to go back to DSPi with nothing changed.\r\n", version);
    printf("update drive: waiting for a UF2 file\n");
    usb_device_desc_used = &device_desc;
    usb_config_desc_used = config_desc;
    usb_product_used = "DSPi Zero update drive";
    irq_set_handler(IRQ_USB, usb_irq);
    irq_global_enable();
    const char *why = NULL;
    for (bool first = true;; first = false) {
        if (why) {
            snprintf(failed, sizeof(failed), "%s\r\nNothing was changed. Copy another file, or eject this drive to go back to DSPi.\r\n", why);
            printf("update drive: %s\n", why);
        }
        uf2_disk_format(disk, info, why ? failed : NULL);
        uf2_reset(&uf2);
        if (first) {
            tusb_rhport_init_t dev_init = {.role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_HIGH};
            tusb_init(0, &dev_init);
        } else {
            tud_connect();      // with what the disk now says
        }
        // A file is done with once the host has written what belongs to it in the directory as well.
        for (;;) {
            tud_task();
            uart_poll();
            uint32_t quiet = board_micros() - last_us;
            if (uf2.state > UF2_RECEIVING ? quiet > 700000u : ejected && quiet > 300000u) {
                break;
            }
            board_led_write(board_micros() % 1000000u < 500000u);
        }
        usb_for(20000);
        tud_disconnect();       // the drive is gone for the host before the card is written
        usb_for(300000);
        switch (uf2.state) {
        case UF2_COMPLETE:
            printf("update drive: %u bytes, CRC-32 %08x\n", (unsigned)uf2.size, (unsigned)uf2.crc);
            why = install();
            if (!why) {
                printf("update drive: installed, restarting\n");
                board_reboot();
            }
            break;
        case UF2_OTHER_BOARD:
            why = "This file is for another board. The Raspberry Pi Zero 2 W needs the DSPi-Zero2W file.";
            break;
        case UF2_BAD_FILE:
            why = "This UF2 file cannot be read.";
            break;
        default:
            board_reboot();     // ejected
        }
        ejected = false;
    }
}
