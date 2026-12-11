/*------------------------------------------------------------------------------
* light_cfg.h : light bridge settings kept in the last 4 KB sector of flash
*-----------------------------------------------------------------------------*/
#ifndef LIGHT_CFG_H
#define LIGHT_CFG_H
#include <stdint.h>
#include <stdbool.h>
#include "light_model.h"
#include "wifi_mgr.h"

typedef struct {
    uint8_t     sysid;      /* MAVLink system id of this drone                 */
    bool        assigned;   /* set from the web page; until then the id is only
                               a MAC-derived placeholder and the FC is left alone */
    light_cal_t cal;
    /* Wi-Fi update in flight: the slot we rebooted into to try a new image
     * (0 = A, 1 = B, -1 none) and its version. Read once at the next boot to
     * report whether the update stuck or was rolled back. Added in config
     * version 2; older configs load with "none". */
    int8_t      ota_slot;
    uint32_t    ota_version;
    /* Direction mode (config version 3; zero in older configs means
     * "defaults", see light_bridge.c). */
    uint8_t     dir_rc_ch;       /* RC channel of the switch, 0 = none       */
    uint16_t    dir_rc_thresh;   /* switch on above this, microseconds        */
    float       dir_max_m;       /* full brightness at this distance          */
    float       dir_min_frac;    /* brightness at home                        */
    /* Wi-Fi networks (config version 4), tried in this order before the one
     * built into the firmware. ota_net: the network a Wi-Fi update came over,
     * tried first by the trial image (-1 none, -2 the setup hotspot). */
    uint8_t     wifi_n;
    int8_t      ota_net;
    wifi_net_t  wifi[WM_MAX_NETS];
    /* Wi-Fi link failsafe (config version 5): nonzero turns off the GCS
     * heartbeat the board sends the FC while the link is good. Zero, as in
     * older configs, means on. */
    uint8_t     link_fs_off;
} light_cfg_t;

/* Load, or fill defaults (id derived from the MAC) if the sector is blank or
 * corrupt. Returns true if a saved config was found. */
bool light_cfg_load(light_cfg_t *cfg, const uint8_t mac[6]);
/* Erase and program the sector. Stalls flash for ~50 ms with interrupts off:
 * only call while the FC is disarmed. */
bool light_cfg_save(const light_cfg_t *cfg);
uint8_t light_cfg_default_sysid(const uint8_t mac[6]);

/* The stored format, separate from flash access so it can be tested on the
 * host. Fields are only ever appended: a blob from an older version loads
 * with the new fields zeroed, one from a newer version loads the fields this
 * version knows. */
#define LIGHT_CFG_MAGIC   0x4C424346u          /* "LBCF" */
#define LIGHT_CFG_VERSION 5
bool   light_cfg_decode(const uint8_t *blob, size_t len, light_cfg_t *cfg, const uint8_t mac[6]);
size_t light_cfg_encode(const light_cfg_t *cfg, uint8_t *out, size_t outsz);
uint32_t light_cfg_crc32(const void *data, size_t n);
#endif
