/*------------------------------------------------------------------------------
* light_cfg.c : settings in flash (see light_cfg.h)
*
* Offset 0x1FF000, the last sector of the light controller's 2 MB part; it is
* also inside the 4 MB flash of a Pico 2 W, so a bench Pico works the same.
* It lies outside both A/B firmware partitions (config/light_pt.json).
*
* Read through the untranslated XIP window: a partitioned image runs with
* the boot ROM's address translation, which maps only its own slot at
* XIP_BASE, so XIP_BASE + 0x1FF000 would be outside it.
*-----------------------------------------------------------------------------*/
#include "light_cfg.h"
#include "pico/stdlib.h"
#include "pico/flash.h"
#include "hardware/flash.h"
#include <string.h>
#include <stddef.h>

#define CFG_OFFSET  0x1FF000u
#define CFG_MAGIC   0x4C424346u          /* "LBCF" */
#define CFG_VERSION 2

typedef struct {
    uint32_t    magic;
    uint16_t    version, size;
    light_cfg_t cfg;
    uint32_t    crc;
} cfg_blob_t;

static uint32_t crc32(const void *data, size_t n)
{
    const uint8_t *p = data;
    uint32_t c = 0xFFFFFFFFu;
    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & -(c & 1));
    }
    return ~c;
}

uint8_t light_cfg_default_sysid(const uint8_t mac[6])
{
    return (uint8_t)(1 + crc32(mac, 6) % 250);     /* 1..250, 255 is the GCS */
}

bool light_cfg_load(light_cfg_t *cfg, const uint8_t mac[6])
{
    /* The CRC sits right after the stored config, whose size may be from an
     * older version (fields only ever get appended). */
    const cfg_blob_t *b = (const cfg_blob_t *)(XIP_NOCACHE_NOALLOC_NOTRANSLATE_BASE + CFG_OFFSET);
    const uint8_t *base = (const uint8_t *)&b->cfg;
    memset(cfg, 0, sizeof(*cfg));
    cfg->ota_slot = -1;
    if (b->magic == CFG_MAGIC && b->version >= 1 && b->version <= CFG_VERSION &&
        b->size >= offsetof(light_cfg_t, ota_slot) && b->size <= sizeof(light_cfg_t)) {
        uint32_t crc;
        memcpy(&crc, base + ((b->size + 3u) & ~3u), 4);
        if (crc == crc32(base, b->size)) {
            memcpy(cfg, base, b->size);
            if (b->version < 2) cfg->ota_slot = -1;
            if (cfg->sysid >= 1 && cfg->sysid <= 250) return true;
        }
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->ota_slot = -1;
    cfg->sysid = light_cfg_default_sysid(mac);
    cfg->assigned = false;
    lm_default_cal(&cfg->cal);
    return false;
}

static uint8_t page[FLASH_PAGE_SIZE * 2] __attribute__((aligned(4)));

static void do_write(void *arg)
{
    (void)arg;
    flash_range_erase(CFG_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(CFG_OFFSET, page, sizeof(page));
}

bool light_cfg_save(const light_cfg_t *cfg)
{
    cfg_blob_t b;
    _Static_assert(sizeof(cfg_blob_t) <= sizeof(page), "config too big");
    memset(&b, 0, sizeof(b));
    b.magic = CFG_MAGIC;
    b.version = CFG_VERSION;
    b.size = sizeof(light_cfg_t);
    b.cfg = *cfg;
    b.crc = crc32(&b.cfg, sizeof(b.cfg));
    _Static_assert(offsetof(cfg_blob_t, crc) == offsetof(cfg_blob_t, cfg) + ((sizeof(light_cfg_t) + 3u) & ~3u),
                   "crc must follow the config");
    memset(page, 0xFF, sizeof(page));
    memcpy(page, &b, sizeof(b));
    return flash_safe_execute(do_write, NULL, 1000) == PICO_OK;
}
