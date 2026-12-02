/*------------------------------------------------------------------------------
* light_ota.h : firmware update over Wi-Fi with A/B slots and rollback
*
* Flash (config/light_pt.json): partition table at 0, slot A at 0x2000, slot
* B at 0xF2000 (960 KB each), settings at 0x1FF000 outside both.
*
*   1. POST /api/ota streams a TBYB-flagged image (light_bridge_ota.bin) into
*      the slot we are not running from. Its first sector is erased first and
*      written last, so an interrupted or bad upload leaves no bootable image
*      there and nothing else changes.
*   2. The SHA-256 sent by the client (header X-Image-SHA256) is checked
*      against the received data, and again against flash after writing.
*   3. A "flash update" reboot (rom_reboot FLASH_UPDATE) asks the boot ROM to
*      try the new slot. Because the image is try-before-you-buy, the boot ROM
*      runs it with the watchdog armed; a normal boot never picks an unbought
*      TBYB image.
*   4. The new firmware calls light_ota_confirm() once it is healthy (Wi-Fi
*      joined, main loop running). That calls rom_explicit_buy(). If it never
*      gets there - crash, hang, no Wi-Fi - the watchdog reboots and the boot
*      ROM falls back to the old slot.
*-----------------------------------------------------------------------------*/
#ifndef LIGHT_OTA_H
#define LIGHT_OTA_H
#include <stdint.h>
#include <stdbool.h>

#include "ota_core.h"          /* ota_state_t */

typedef struct {
    ota_state_t state;
    const char *message;       /* human-readable result of the last attempt */
    uint32_t    total, received, written;
    int         running_slot;  /* 0 = A, 1 = B, -1 = not partitioned       */
    int         target_slot;
    bool        buy_pending;   /* booted as a trial, not yet confirmed       */
    bool        partitioned;
    uint32_t    running_version, new_version;
    /* diagnostics */
    uint8_t     boot_type, tbyb_flags;
    int         buy_rc, buy_tries;
} ota_status_t;

/* Call early in main(): reads the boot ROM's boot info and the partition
 * table. */
void light_ota_init(void);
const ota_status_t *light_ota_status(void);

/* lwIP context (from the HTTP stream callbacks). `allow_downgrade` permits
 * an older version, which the boot ROM handles by erasing the other slot. */
const char *light_ota_begin(uint32_t size, const uint8_t sha256[32], bool allow_downgrade);
void        light_ota_data(const uint8_t *d, uint16_t n);
void        light_ota_abort(void);

/* Main loop: writes buffered data to flash and, when the upload is
 * complete, verifies it. Returns true when the image is in place and the
 * caller should reply and then call light_ota_reboot(). `consumed` reopens
 * the TCP window for bytes taken off the buffer (http_stream_consumed under
 * the lwIP lock). Must only run while the FC is disarmed (the caller refuses
 * the upload otherwise). */
bool light_ota_poll(void (*consumed)(uint32_t));
void light_ota_reboot(void);

/* Accept a trial image. Returns true if it was pending and is now bought. */
bool light_ota_confirm(void);

/* Version of this build: MAJOR << 16 | MINOR from the image's IMAGE_DEF. */
uint32_t light_ota_build_version(void);
#endif
