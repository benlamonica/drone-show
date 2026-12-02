/*------------------------------------------------------------------------------
* light_ota.c : firmware update over Wi-Fi on the RP2350 (see light_ota.h)
*
* The stream writer and its checks are in ota_core.c; this file supplies the
* RP2350 pieces: boot ROM boot info and partition table, flash access with
* interrupts parked (flash_safe_execute), the SHA-256 block, the flash-update
* reboot and the explicit buy.
*-----------------------------------------------------------------------------*/
#include "light_ota.h"
#include "ota_core.h"
#include "pico/stdlib.h"
#include "pico/bootrom.h"
#include "pico/flash.h"
#include "pico/sha256.h"
#include "hardware/flash.h"
#include "hardware/watchdog.h"
#include "boot/picobin.h"
#include "boot/picoboot_constants.h"
#include <string.h>

#ifndef PICO_CRT0_VERSION_MAJOR
#define PICO_CRT0_VERSION_MAJOR 0
#endif
#ifndef PICO_CRT0_VERSION_MINOR
#define PICO_CRT0_VERSION_MINOR 0
#endif

static ota_status_t st;
static ota_core_t   core;
static uint32_t     slot_start[2], slot_size[2];        /* physical flash offsets */

/* --- hooks for the core ------------------------------------------------------- */
typedef struct { uint32_t ofs; const uint8_t *data; } fop_t;

static void do_erase(void *arg)   { flash_range_erase(((fop_t *)arg)->ofs, FLASH_SECTOR_SIZE); }
static void do_program(void *arg) { fop_t *f = arg; flash_range_program(f->ofs, f->data, FLASH_SECTOR_SIZE); }

static bool hw_erase(uint32_t ofs)
{
    fop_t f = { ofs, NULL };
    return flash_safe_execute(do_erase, &f, 1000) == PICO_OK;
}
static bool hw_program(uint32_t ofs, const uint8_t *d)
{
    fop_t f = { ofs, d };
    return flash_safe_execute(do_program, &f, 1000) == PICO_OK;
}
/* Physical address, bypassing the slot translation the boot ROM set up. */
static const uint8_t *hw_read(uint32_t ofs)
{
    return (const uint8_t *)(XIP_NOCACHE_NOALLOC_NOTRANSLATE_BASE + ofs);
}

static pico_sha256_state_t sha;
static bool hw_sha_begin(void) { return pico_sha256_try_start(&sha, SHA256_BIG_ENDIAN, false) == PICO_OK; }
static void hw_sha_update(const uint8_t *d, uint32_t n) { pico_sha256_update_blocking(&sha, d, n); }
static void hw_sha_end(uint8_t out[32])
{
    sha256_result_t r;
    pico_sha256_finish(&sha, &r);
    memcpy(out, r.bytes, 32);
}

static const ota_ops_t HW = { hw_erase, hw_program, hw_read, hw_sha_begin, hw_sha_update, hw_sha_end };

/* --- status ----------------------------------------------------------------------- */
uint32_t light_ota_build_version(void)
{
    return ((uint32_t)PICO_CRT0_VERSION_MAJOR << 16) | (PICO_CRT0_VERSION_MINOR & 0xFFFF);
}

const ota_status_t *light_ota_status(void)
{
    st.state = (int)core.state;
    st.message = core.message ? core.message : "";
    st.total = core.total;
    st.received = core.received;
    st.written = core.written;
    st.new_version = core.new_version;
    return &st;
}

void light_ota_init(void)
{
    static uint8_t work[3264] __attribute__((aligned(4)));
    boot_info_t bi;
    uint32_t buf[8];

    memset(&st, 0, sizeof(st));
    st.running_slot = st.target_slot = -1;
    st.running_version = light_ota_build_version();

    if (rom_get_boot_info(&bi)) {
        st.boot_type = bi.boot_type;
        st.tbyb_flags = bi.tbyb_and_update_info;
        st.buy_pending = (bi.tbyb_and_update_info & BOOT_TBYB_AND_UPDATE_FLAG_BUY_PENDING) != 0;
        if (bi.partition == 0 || bi.partition == 1) st.running_slot = bi.partition;
    }
    if (rom_load_partition_table(work, sizeof(work), false) != BOOTROM_OK) return;
    for (int p = 0; p < 2; p++) {
        int n = rom_get_partition_table_info(buf, 8, PT_INFO_PARTITION_LOCATION_AND_FLAGS |
                                                     PT_INFO_SINGLE_PARTITION | (p << 24));
        if (n < 3 || !(buf[0] & PT_INFO_PARTITION_LOCATION_AND_FLAGS)) return;
        uint32_t f = (buf[1] >> PICOBIN_PARTITION_LOCATION_FIRST_SECTOR_LSB) & 0x1FFF;
        uint32_t l = (buf[1] >> PICOBIN_PARTITION_LOCATION_LAST_SECTOR_LSB) & 0x1FFF;
        slot_start[p] = f * FLASH_SECTOR_SIZE;
        slot_size[p] = (l - f + 1) * FLASH_SECTOR_SIZE;
    }
    st.partitioned = st.running_slot >= 0;
}

/* --- update ------------------------------------------------------------------------- */
const char *light_ota_begin(uint32_t size, const uint8_t sha256[32], bool allow_downgrade)
{
    if (!st.partitioned) return "not set up for Wi-Fi updates: install over SWD once (scripts/flash_light.sh)";
    if (st.buy_pending) return "this firmware is still a trial and not confirmed yet";
    int target = st.running_slot ^ 1;
    const char *err = ota_core_begin(&core, &HW, slot_start[target], slot_size[target], size, sha256,
                                     st.running_version, allow_downgrade);
    if (!err) st.target_slot = target;
    return err;
}

void light_ota_data(const uint8_t *d, uint16_t n) { ota_core_data(&core, d, n); }
void light_ota_abort(void) { ota_core_abort(&core); }
bool light_ota_poll(void (*consumed)(uint32_t)) { return ota_core_poll(&core, consumed); }

void light_ota_reboot(void)
{
    /* Ask the boot ROM to try the slot we just wrote. The image is TBYB, so it
     * runs as a trial under the boot ROM's watchdog until it buys itself. */
    rom_reboot(REBOOT2_FLAG_REBOOT_TYPE_FLASH_UPDATE | REBOOT2_FLAG_NO_RETURN_ON_SUCCESS, 100,
               XIP_BASE + slot_start[st.target_slot], 0);
    while (true) tight_loop_contents();
}

bool light_ota_confirm(void)
{
    static uint8_t work[4096] __attribute__((aligned(4)));
    if (!st.buy_pending) return false;
    st.buy_tries++;
    st.buy_rc = rom_explicit_buy(work, sizeof(work));
    if (st.buy_rc != BOOTROM_OK) return false;
    /* The boot ROM armed the watchdog for the trial; this firmware does not
     * otherwise use it, so make sure it is off once the image is accepted. */
    watchdog_disable();
    st.buy_pending = false;
    return true;
}
