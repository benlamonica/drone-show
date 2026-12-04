/*------------------------------------------------------------------------------
* mav_route.c : routing decisions for the light bridge (see mav_route.h)
*-----------------------------------------------------------------------------*/
#include "mav_route.h"
#include "mav_msginfo.h"
#include "mavlink_min.h"
#include <string.h>

const mav_msginfo_t *mav_msginfo_find(uint32_t msgid)
{
    unsigned lo = 0, hi = mav_msginfo_count;
    while (lo < hi) {
        unsigned mid = (lo + hi) / 2;
        if (mav_msginfo[mid].msgid == msgid) return &mav_msginfo[mid];
        if (mav_msginfo[mid].msgid < msgid) lo = mid + 1; else hi = mid;
    }
    return NULL;
}

static bool is_v2(const uint8_t *f) { return f[0] == MAVLINK_STX_V2; }

uint32_t mavr_msgid(const uint8_t *f) { return mav_frame_msgid(f); }
uint8_t  mavr_payload_len(const uint8_t *f) { return f[1]; }
const uint8_t *mavr_payload(const uint8_t *f) { return f + (is_v2(f) ? 10 : 6); }

uint8_t mavr_u8(const uint8_t *f, unsigned ofs)
{
    return ofs < mavr_payload_len(f) ? mavr_payload(f)[ofs] : 0;
}

uint16_t mavr_frame_len(const uint8_t *f, uint16_t avail)
{
    if (avail < 3) return 0;
    if (f[0] == MAVLINK_STX_V1) return (uint16_t)(6 + f[1] + 2);
    if (f[0] == MAVLINK_STX_V2) return (uint16_t)(10 + f[1] + 2 + ((f[2] & 0x01) ? 13 : 0));
    return 0;
}

static void crc_acc(uint8_t d, uint16_t *crc)
{
    uint8_t t = d ^ (uint8_t)(*crc & 0xFF);
    t ^= (uint8_t)(t << 4);
    *crc = (uint16_t)((*crc >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ ((uint16_t)t >> 4));
}

bool mavr_crc_ok(const uint8_t *f, uint16_t len)
{
    const mav_msginfo_t *mi = mav_msginfo_find(mavr_msgid(f));
    uint16_t hdr = is_v2(f) ? 10 : 6, crc = 0xFFFF, i;
    if (!mi || len < hdr + f[1] + 2u) return false;
    for (i = 1; i < hdr + f[1]; i++) crc_acc(f[i], &crc);
    crc_acc(mi->crc_extra, &crc);
    return f[hdr + f[1]] == (crc & 0xFF) && f[hdr + f[1] + 1] == (crc >> 8);
}

int mavr_target_system(const uint8_t *f)
{
    const mav_msginfo_t *mi = mav_msginfo_find(mavr_msgid(f));
    if (!mi || mi->target_system == MAV_NO_FIELD) return -1;
    return mavr_u8(f, mi->target_system);
}

mavr_action_t mavr_parse_led_control(const uint8_t *f, light_cmd_t *cmd)
{
    /* LED_CONTROL wire layout (all uint8): target_system 0, target_component
     * 1, instance 2, pattern 3, custom_len 4, custom_bytes[24] 5.. */
    uint8_t pattern = mavr_u8(f, 3), n = mavr_u8(f, 4);

    memset(cmd, 0, sizeof(*cmd));
    if (pattern == LED_CONTROL_PATTERN_OFF) {
        cmd->has_w = true;
        return MAVR_LIGHT;
    }
    if (pattern == LED_CONTROL_PATTERN_DEMO || pattern == LED_CONTROL_PATTERN_DIRECTION) {
        cmd->kind = pattern == LED_CONTROL_PATTERN_DEMO ? LCMD_DEMO : LCMD_DIRECTION;
        cmd->mode_on = mavr_u8(f, 5) != 0;
        if (pattern == LED_CONTROL_PATTERN_DEMO) {
            cmd->bright = mavr_u8(f, 6);
            cmd->period_s = mavr_u8(f, 7);
        }
        return MAVR_LIGHT;
    }
    if (pattern != LED_CONTROL_PATTERN_CUSTOM || n < 3) return MAVR_IGNORE;
    cmd->r = mavr_u8(f, 5);
    cmd->g = mavr_u8(f, 6);
    cmd->b = mavr_u8(f, 7);
    if (n >= 4) { cmd->w = mavr_u8(f, 8); cmd->has_w = true; }
    if (n >= 5) cmd->fade_ms = (uint16_t)(mavr_u8(f, 9) * 10u);
    return MAVR_LIGHT;
}

static uint8_t unit_to_8(float v)
{
    if (!(v > 0.0f)) return 0;           /* also NaN */
    if (v >= 1.0f) return 255;
    return (uint8_t)(v * 255.0f + 0.5f);
}

bool mavr_parse_debug_vect_rgb(const uint8_t *f, light_cmd_t *cmd)
{
    /* DEBUG_VECT: time_usec 0, x 8, y 12, z 16, name[10] 20 */
    uint8_t p[30];
    float x, y, z;
    unsigned i;

    if (mavr_msgid(f) != MAVLINK_MSG_DEBUG_VECT) return false;
    for (i = 0; i < sizeof(p); i++) p[i] = mavr_u8(f, i);
    if (strncmp((const char *)p + 20, "rgb", 10) != 0) return false;
    memcpy(&x, p + 8, 4);
    memcpy(&y, p + 12, 4);
    memcpy(&z, p + 16, 4);
    memset(cmd, 0, sizeof(*cmd));
    cmd->r = unit_to_8(x);
    cmd->g = unit_to_8(y);
    cmd->b = unit_to_8(z);
    return true;
}

mavr_action_t mavr_from_ground(const uint8_t *f, uint16_t len, uint8_t our_sysid,
                               uint8_t fc_sysid, light_cmd_t *cmd)
{
    int t = mavr_target_system(f);
    bool for_us = t <= 0 || t == our_sysid || (fc_sysid && t == fc_sysid);

    if (!for_us) return MAVR_DROP;
    if (mavr_msgid(f) == MAVLINK_MSG_LED_CONTROL) {
        if (!mavr_crc_ok(f, len)) return MAVR_DROP;   /* never act on garbage */
        return mavr_parse_led_control(f, cmd);
    }
    return MAVR_FORWARD;
}

/* --- telemetry for the light modes --------------------------------------- */
static uint32_t pl_u32(const uint8_t *f, unsigned ofs)
{
    return (uint32_t)mavr_u8(f, ofs) | (uint32_t)mavr_u8(f, ofs + 1) << 8 |
           (uint32_t)mavr_u8(f, ofs + 2) << 16 | (uint32_t)mavr_u8(f, ofs + 3) << 24;
}
static uint16_t pl_u16(const uint8_t *f, unsigned ofs)
{
    return (uint16_t)(mavr_u8(f, ofs) | mavr_u8(f, ofs + 1) << 8);
}

bool mavr_parse_global_position(const uint8_t *f, int32_t *lat, int32_t *lon, float *vn, float *ve)
{
    /* time_boot_ms 0, lat 4, lon 8, alt 12, relative_alt 16, vx 20, vy 22 (cm/s) */
    if (mavr_msgid(f) != MAVLINK_MSG_GLOBAL_POSITION_INT) return false;
    *lat = (int32_t)pl_u32(f, 4);
    *lon = (int32_t)pl_u32(f, 8);
    *vn = (int16_t)pl_u16(f, 20) / 100.0f;
    *ve = (int16_t)pl_u16(f, 22) / 100.0f;
    return true;
}

bool mavr_parse_home(const uint8_t *f, int32_t *lat, int32_t *lon)
{
    /* latitude 0, longitude 4 */
    if (mavr_msgid(f) != MAVLINK_MSG_HOME_POSITION) return false;
    *lat = (int32_t)pl_u32(f, 0);
    *lon = (int32_t)pl_u32(f, 4);
    return true;
}

uint16_t mavr_rc_channel(const uint8_t *f, int ch)
{
    /* time_boot_ms 0, chan1_raw 4 .. chan18_raw 38 */
    if (mavr_msgid(f) != MAVLINK_MSG_RC_CHANNELS || ch < 1 || ch > 18) return 0;
    uint16_t v = pl_u16(f, 4 + 2 * (ch - 1));
    return v == 0xFFFF ? 0 : v;
}
