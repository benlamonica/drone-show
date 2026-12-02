/*------------------------------------------------------------------------------
* light_cfg.c : settings in flash (see light_cfg.h; format in light_cfg_codec.c)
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

#define CFG_OFFSET  0x1FF000u
#define CFG_BYTES   1024u                /* room for the blob; one sector holds it */

bool light_cfg_load(light_cfg_t *cfg, const uint8_t mac[6])
{
    return light_cfg_decode((const uint8_t *)(XIP_NOCACHE_NOALLOC_NOTRANSLATE_BASE + CFG_OFFSET),
                            CFG_BYTES, cfg, mac);
}

static uint8_t page[CFG_BYTES] __attribute__((aligned(4)));

static void do_write(void *arg)
{
    (void)arg;
    flash_range_erase(CFG_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(CFG_OFFSET, page, sizeof(page));
}

bool light_cfg_save(const light_cfg_t *cfg)
{
    if (!light_cfg_encode(cfg, page, sizeof(page))) return false;
    return flash_safe_execute(do_write, NULL, 1000) == PICO_OK;
}
