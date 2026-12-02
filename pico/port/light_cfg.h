/*------------------------------------------------------------------------------
* light_cfg.h : light bridge settings kept in the last 4 KB sector of flash
*-----------------------------------------------------------------------------*/
#ifndef LIGHT_CFG_H
#define LIGHT_CFG_H
#include <stdint.h>
#include <stdbool.h>
#include "light_model.h"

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
} light_cfg_t;

/* Load, or fill defaults (id derived from the MAC) if the sector is blank or
 * corrupt. Returns true if a saved config was found. */
bool light_cfg_load(light_cfg_t *cfg, const uint8_t mac[6]);
/* Erase and program the sector. Stalls flash for ~50 ms with interrupts off:
 * only call while the FC is disarmed. */
bool light_cfg_save(const light_cfg_t *cfg);
uint8_t light_cfg_default_sysid(const uint8_t mac[6]);
#endif
