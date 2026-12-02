/*------------------------------------------------------------------------------
* ota_core.h : the firmware-update stream writer, without any hardware
*
* Takes the uploaded image in arbitrary pieces, writes it into a flash slot a
* sector at a time and decides whether it may be booted. The target slot's
* first sector is erased before anything else and written only after the
* SHA-256 of the whole upload has matched, and the image read back from flash
* has matched again. Until then the slot holds nothing bootable, so any
* failure - interrupted upload, bad hash, flash error - leaves the board as it
* was. light_ota.c supplies the flash and SHA-256 hooks on the RP2350; the
* host tests supply a RAM flash.
*-----------------------------------------------------------------------------*/
#ifndef OTA_CORE_H
#define OTA_CORE_H
#include <stdint.h>
#include <stdbool.h>

#define OTA_SECTOR 4096u
#define OTA_RING   16384u          /* larger than lwIP's TCP window (8 x 1460) */

typedef struct {
    bool (*erase)(uint32_t ofs);                       /* one sector */
    bool (*program)(uint32_t ofs, const uint8_t *d);   /* one sector */
    const uint8_t *(*read)(uint32_t ofs);              /* direct read access */
    bool (*sha_begin)(void);
    void (*sha_update)(const uint8_t *d, uint32_t n);
    void (*sha_end)(uint8_t out[32]);
} ota_ops_t;

typedef enum { OTA_IDLE, OTA_RECEIVING, OTA_VERIFYING, OTA_DONE, OTA_FAILED } ota_state_t;

typedef struct {
    const ota_ops_t *ops;
    /* set by ota_core_begin */
    uint32_t slot_base, slot_size, total, running_version;
    uint8_t  want_sha[32];
    bool     allow_downgrade;
    /* producer side (network): received counts bytes put in the ring */
    uint8_t  ring[OTA_RING];
    volatile uint32_t head, tail, received;
    volatile bool aborted, start_pending;
    /* consumer side (main loop) */
    uint8_t  first[OTA_SECTOR], sector[OTA_SECTOR];
    uint32_t fill, index, written;
    bool     sha_open;
    ota_state_t state;
    const char *message;
    uint32_t new_version;
} ota_core_t;

/* Find the IMAGE_DEF VERSION item (major << 16 | minor) in an image's first
 * sector. Returns false if there is no RP2350 block at all; *version is 0 if
 * the image carries no version. */
bool ota_image_version(const uint8_t *img, uint32_t len, uint32_t *version);

/* Network side. begin returns NULL or an error. */
const char *ota_core_begin(ota_core_t *c, const ota_ops_t *ops, uint32_t slot_base, uint32_t slot_size,
                           uint32_t size, const uint8_t sha[32], uint32_t running_version,
                           bool allow_downgrade);
void ota_core_data(ota_core_t *c, const uint8_t *d, uint32_t n);
void ota_core_abort(ota_core_t *c);

/* Main loop. Moves at most one sector per call. `consumed` (may be NULL) is
 * told how many bytes left the ring, so the network can accept more.
 * Returns true once the image is written, verified and bootable. */
bool ota_core_poll(ota_core_t *c, void (*consumed)(uint32_t));
#endif
