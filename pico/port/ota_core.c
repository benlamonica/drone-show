/*------------------------------------------------------------------------------
* ota_core.c : firmware-update stream writer (see ota_core.h)
*-----------------------------------------------------------------------------*/
#include "ota_core.h"
#include <string.h>

#define BLOCK_MARKER_START  0xffffded3u
#define ITEM_VERSION        0x48u        /* PICOBIN_BLOCK_ITEM_1BS_VERSION */
#define ITEM_LAST           0xffu        /* PICOBIN_BLOCK_ITEM_2BS_LAST    */

bool ota_image_version(const uint8_t *img, uint32_t len, uint32_t *version)
{
    *version = 0;
    for (uint32_t i = 0; i + 8 <= len && i < OTA_SECTOR; i += 4) {
        uint32_t w;
        memcpy(&w, img + i, 4);
        if (w != BLOCK_MARKER_START) continue;
        for (uint32_t j = i + 4; j + 4 <= len && j < OTA_SECTOR;) {
            uint32_t h, size;
            memcpy(&h, img + j, 4);
            size = (h & 0x80) ? ((h >> 8) & 0xFFFF) : ((h >> 8) & 0xFF);
            if ((h & 0xFF) == ITEM_LAST || size == 0) break;
            if ((h & 0xFF) == ITEM_VERSION && j + 8 <= len) memcpy(version, img + j + 4, 4);
            j += size * 4;
        }
        return true;
    }
    return false;
}

const char *ota_core_begin(ota_core_t *c, const ota_ops_t *ops, uint32_t slot_base, uint32_t slot_size,
                           uint32_t size, const uint8_t sha[32], uint32_t running_version,
                           bool allow_downgrade)
{
    if (c->state == OTA_RECEIVING || c->state == OTA_VERIFYING) return "update already in progress";
    if (c->state == OTA_DONE) return "update done, rebooting";
    if (size < 1024 || size > slot_size) return "image size wrong for a slot";
    c->ops = ops;
    c->slot_base = slot_base;
    c->slot_size = slot_size;
    c->total = size;
    c->running_version = running_version;
    c->allow_downgrade = allow_downgrade;
    memcpy(c->want_sha, sha, 32);
    c->head = c->tail = c->received = 0;
    c->fill = c->index = c->written = 0;
    c->new_version = 0;
    c->aborted = false;
    c->start_pending = true;
    c->message = "receiving";
    c->state = OTA_RECEIVING;
    return NULL;
}

void ota_core_data(ota_core_t *c, const uint8_t *d, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        uint32_t nx = (c->head + 1) % OTA_RING;
        if (nx == c->tail) { c->aborted = true; return; }   /* cannot happen with flow control */
        c->ring[c->head] = d[i];
        c->head = nx;
    }
    c->received += n;
}

void ota_core_abort(ota_core_t *c) { c->aborted = true; }

static bool fail(ota_core_t *c, const char *why)
{
    uint8_t dummy[32];
    if (c->sha_open) { c->ops->sha_end(dummy); c->sha_open = false; }
    c->state = OTA_FAILED;
    c->message = why;
    return false;
}

static bool sha_of_flash(ota_core_t *c, uint8_t out[32])
{
    if (!c->ops->sha_begin()) return false;
    for (uint32_t i = 0; i < c->total; i += OTA_SECTOR) {
        uint32_t n = c->total - i < OTA_SECTOR ? c->total - i : OTA_SECTOR;
        c->ops->sha_update(c->ops->read(c->slot_base + i), n);
    }
    c->ops->sha_end(out);
    return true;
}

bool ota_core_poll(ota_core_t *c, void (*consumed)(uint32_t))
{
    uint8_t sha[32];

    if (c->state != OTA_RECEIVING) return false;
    if (c->start_pending) {
        c->start_pending = false;
        memset(c->first, 0xFF, sizeof(c->first));
        if (!c->ops->sha_begin()) return fail(c, "SHA-256 engine busy");
        c->sha_open = true;
        /* From here until the very end, the target slot is not bootable. */
        if (!c->ops->erase(c->slot_base)) return fail(c, "flash erase failed");
    }
    if (c->aborted) return fail(c, "upload interrupted: nothing changed");

    uint8_t *buf = c->index == 0 ? c->first : c->sector;
    uint32_t got = 0, want = OTA_SECTOR - c->fill;
    if (want > c->total - c->written - c->fill) want = c->total - c->written - c->fill;
    while (got < want && c->tail != c->head) {
        buf[c->fill + got++] = c->ring[c->tail];
        c->tail = (c->tail + 1) % OTA_RING;
    }
    if (got) {
        c->ops->sha_update(buf + c->fill, got);
        c->fill += got;
        if (consumed) consumed(got);
    }
    if (c->fill == OTA_SECTOR || (c->fill && c->written + c->fill == c->total)) {
        if (c->index > 0) {
            memset(c->sector + c->fill, 0xFF, OTA_SECTOR - c->fill);
            if (!c->ops->erase(c->slot_base + c->index * OTA_SECTOR) ||
                !c->ops->program(c->slot_base + c->index * OTA_SECTOR, c->sector))
                return fail(c, "flash write failed");
        }
        c->written += c->fill;
        c->fill = 0;
        c->index++;
    }
    if (c->written < c->total) return false;

    /* Everything is in: check it before making it bootable. */
    c->state = OTA_VERIFYING;
    c->ops->sha_end(sha);
    c->sha_open = false;
    if (memcmp(sha, c->want_sha, 32)) return fail(c, "SHA-256 mismatch: upload corrupted, nothing changed");
    if (!ota_image_version(c->first, c->total, &c->new_version)) return fail(c, "not an RP2350 image");
    if (c->new_version == c->running_version)
        return fail(c, "same version as running: rebuild (the version comes from the build time)");
    if (c->new_version < c->running_version && !c->allow_downgrade)
        return fail(c, "older version: allow a downgrade to install it");
    if (!c->ops->program(c->slot_base, c->first)) {
        c->ops->erase(c->slot_base);
        return fail(c, "flash write failed");
    }
    if (!sha_of_flash(c, sha) || memcmp(sha, c->want_sha, 32)) {
        c->ops->erase(c->slot_base);
        return fail(c, "verify after write failed: slot erased, nothing changed");
    }
    c->state = OTA_DONE;
    c->message = "verified, rebooting into the new image";
    return true;
}
