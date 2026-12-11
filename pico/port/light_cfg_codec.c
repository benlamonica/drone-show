/*------------------------------------------------------------------------------
* light_cfg_codec.c : the settings sector's format (see light_cfg.h)
*
*   magic u32, version u16, size u16, light_cfg_t (size bytes), pad to 4,
*   CRC-32 of those size bytes
*-----------------------------------------------------------------------------*/
#include "light_cfg.h"
#include <string.h>
#include <stddef.h>

uint32_t light_cfg_crc32(const void *data, size_t n)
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
    return (uint8_t)(1 + light_cfg_crc32(mac, 6) % 250);   /* 1..250, 255 is the GCS */
}

static void defaults(light_cfg_t *cfg, const uint8_t mac[6])
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->ota_slot = -1;
    cfg->ota_net = -1;
    cfg->sysid = light_cfg_default_sysid(mac);
    lm_default_cal(&cfg->cal);
}

bool light_cfg_decode(const uint8_t *blob, size_t len, light_cfg_t *cfg, const uint8_t mac[6])
{
    uint32_t magic, crc;
    uint16_t version, size;
    if (len < 12) { defaults(cfg, mac); return false; }
    memcpy(&magic, blob, 4);
    memcpy(&version, blob + 4, 2);
    memcpy(&size, blob + 6, 2);
    size_t crc_at = 8 + (((size_t)size + 3u) & ~3u);
    if (magic != LIGHT_CFG_MAGIC || version < 1 || size < offsetof(light_cfg_t, ota_slot) ||
        crc_at + 4 > len) { defaults(cfg, mac); return false; }
    memcpy(&crc, blob + crc_at, 4);
    if (crc != light_cfg_crc32(blob + 8, size)) { defaults(cfg, mac); return false; }

    memset(cfg, 0, sizeof(*cfg));
    memcpy(cfg, blob + 8, size < sizeof(*cfg) ? size : sizeof(*cfg));
    if (version < 2) cfg->ota_slot = -1;
    if (version < 4) { cfg->ota_net = -1; cfg->wifi_n = 0; }
    if (version < 5) cfg->link_fs_off = 0;     /* the bytes may be old padding */
    if (cfg->wifi_n > WM_MAX_NETS) cfg->wifi_n = 0;
    for (int i = 0; i < WM_MAX_NETS; i++) {           /* never trust lengths from flash */
        cfg->wifi[i].ssid[WM_SSID_MAX] = 0;
        cfg->wifi[i].pass[WM_PASS_MAX] = 0;
    }
    if (cfg->sysid < 1 || cfg->sysid > 250) { defaults(cfg, mac); return false; }
    return true;
}

size_t light_cfg_encode(const light_cfg_t *cfg, uint8_t *out, size_t outsz)
{
    uint32_t magic = LIGHT_CFG_MAGIC, crc;
    uint16_t version = LIGHT_CFG_VERSION, size = sizeof(*cfg);
    size_t crc_at = 8 + ((sizeof(*cfg) + 3u) & ~3u);
    if (crc_at + 4 > outsz) return 0;
    memset(out, 0xFF, outsz);
    memset(out, 0, crc_at);
    memcpy(out, &magic, 4);
    memcpy(out + 4, &version, 2);
    memcpy(out + 6, &size, 2);
    memcpy(out + 8, cfg, sizeof(*cfg));
    crc = light_cfg_crc32(out + 8, sizeof(*cfg));
    memcpy(out + crc_at, &crc, 4);
    return crc_at + 4;
}
